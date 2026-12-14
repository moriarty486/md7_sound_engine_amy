/*
 * md7_sysex.c — see md7_sysex.h. Every length is checked before a byte is
 * read: the host is untrusted.
 */
#include "md7_sysex.h"

#include <string.h>

static const uint8_t MAGIC[4] = { 0xF0, 0x7D, 0x4D, 0x37 };

/* ── Encodings ────────────────────────────────────────────────────────── */

size_t md7_packed_len(size_t n) { return n + (n + 6) / 7; }

size_t md7_pack(const uint8_t *in, size_t n, uint8_t *out)
{
    size_t o = 0;
    for (size_t i = 0; i < n; i += 7) {
        size_t group = (n - i < 7) ? n - i : 7;
        uint8_t head = 0;
        for (size_t j = 0; j < group; j++) head |= (uint8_t)((in[i + j] >> 7) << j);
        out[o++] = head;
        for (size_t j = 0; j < group; j++) out[o++] = in[i + j] & 0x7F;
    }
    return o;
}

bool md7_unpack(const uint8_t *in, size_t packed, uint8_t *out, size_t out_cap,
                size_t *out_n)
{
    size_t o = 0;
    for (size_t i = 0; i < packed; i += 8) {
        size_t group = (packed - i < 8) ? packed - i - 1 : 7;
        if (group == 0) return false;               /* a lone header byte */
        uint8_t head = in[i];
        if (head & 0x80 || head >> group) return false;
        if (o + group > out_cap) return false;
        for (size_t j = 0; j < group; j++) {
            uint8_t b = in[i + 1 + j];
            if (b & 0x80) return false;
            out[o++] = (uint8_t)(b | (((head >> j) & 1) << 7));
        }
    }
    *out_n = o;
    return true;
}

uint32_t md7_crc32(const uint8_t *data, size_t n)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        crc ^= data[i];
        for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

/* ── Reading and writing payloads ─────────────────────────────────────── */

typedef struct {
    const uint8_t *p;
    size_t n;
    size_t at;
    bool bad;
} reader_t;

static uint32_t get_bits(reader_t *r, int bytes)
{
    if (r->bad || r->n - r->at < (size_t)bytes) { r->bad = true; return 0; }
    uint64_t v = 0;
    for (int i = 0; i < bytes; i++) v |= (uint64_t)(r->p[r->at + i] & 0x7F) << (7 * i);
    r->at += (size_t)bytes;
    if (v > 0xFFFFFFFFu) { r->bad = true; return 0; }
    return (uint32_t)v;
}

static uint8_t get_u7(reader_t *r) { return (uint8_t)get_bits(r, 1); }
static uint16_t get_u14(reader_t *r) { return (uint16_t)get_bits(r, 2); }
static uint32_t get_u35(reader_t *r) { return get_bits(r, 5); }

/* blob: u14 raw length, then the packed bytes. */
static size_t get_blob(reader_t *r, uint8_t *out, size_t cap)
{
    size_t n = get_u14(r);
    size_t packed = md7_packed_len(n);
    if (r->bad || n > cap || r->n - r->at < packed) { r->bad = true; return 0; }
    size_t got = 0;
    if (!md7_unpack(r->p + r->at, packed, out, cap, &got) || got != n) {
        r->bad = true;
        return 0;
    }
    r->at += packed;
    return n;
}

typedef struct {
    uint8_t *p;
    size_t at;
} writer_t;

static void put_u7(writer_t *w, uint8_t v) { w->p[w->at++] = v & 0x7F; }

static void put_bits(writer_t *w, uint32_t v, int bytes)
{
    for (int i = 0; i < bytes; i++) w->p[w->at++] = (uint8_t)((v >> (7 * i)) & 0x7F);
}

static void put_u14(writer_t *w, uint16_t v) { put_bits(w, v, 2); }
static void put_u35(writer_t *w, uint32_t v) { put_bits(w, v, 5); }

static void put_blob(writer_t *w, const uint8_t *data, size_t n)
{
    put_u14(w, (uint16_t)n);
    w->at += md7_pack(data, n, w->p + w->at);
}

static void begin_reply(writer_t *w, uint8_t seq, uint8_t cmd, uint8_t status)
{
    memcpy(w->p, MAGIC, sizeof(MAGIC));
    w->at = sizeof(MAGIC);
    put_u7(w, MD7_SYSEX_PROTO);
    put_u7(w, seq);
    put_u7(w, cmd);
    put_u7(w, status);
}

static size_t end_reply(writer_t *w)
{
    w->p[w->at++] = 0xF7;
    return w->at;
}

/* ── Dispatcher ───────────────────────────────────────────────────────── */

void md7_sysex_session_reset(md7_sysex_session_t *s)
{
    memset(s, 0, sizeof(*s));
}

bool md7_sysex_is_ours(const uint8_t *msg, size_t len)
{
    return msg && len >= MD7_SYSEX_HEADER_LEN + 1 &&
           memcmp(msg, MAGIC, sizeof(MAGIC)) == 0 && msg[len - 1] == 0xF7;
}

/* Spike data the host can check: byte i of the stream is (i * 31) & 0xFF. */
static void source_pattern(uint32_t offset, uint8_t *out, size_t n)
{
    for (size_t i = 0; i < n; i++) out[i] = (uint8_t)((offset + i) * 31u);
}

static size_t handle_request(md7_sysex_session_t *s, const md7_sysex_device_t *dev,
                             uint8_t seq, uint8_t cmd, reader_t *r, uint8_t *reply)
{
    writer_t w = { reply, 0 };
    static uint8_t chunk[MD7_SYSEX_MAX_CHUNK];

    switch (cmd) {
    case MD7_CMD_HELLO: {
        get_u7(r);                 /* host protocol: informational for now */
        get_u14(r);                /* host max message length */
        if (r->bad || r->at != r->n) break;
        begin_reply(&w, seq, MD7_REPLY(cmd), MD7_OK);
        put_u7(&w, MD7_SYSEX_PROTO);
        for (int i = 0; i < 3; i++) put_u7(&w, dev->version_c[i]);
        for (int i = 0; i < 3; i++) put_u7(&w, dev->version_a[i]);
        for (int i = 0; i < 3; i++) put_u7(&w, dev->version_b[i]);
        put_u14(&w, dev->capabilities);
        put_u14(&w, MD7_SYSEX_MAX_MSG);
        put_u14(&w, MD7_SYSEX_MAX_CHUNK);
        return end_reply(&w);
    }
    case MD7_CMD_PING:
        if (r->at != r->n) break;
        begin_reply(&w, seq, MD7_REPLY(cmd), MD7_OK);
        return end_reply(&w);

    case MD7_CMD_SPIKE_SINK: {
        uint8_t flags = get_u7(r);
        uint32_t offset = get_u35(r);
        size_t n = get_blob(r, chunk, sizeof(chunk));
        uint32_t crc = get_u35(r);
        if (r->bad || r->at != r->n) break;
        uint8_t status = MD7_OK;
        if (md7_crc32(chunk, n) != crc) {
            status = MD7_ERR_BAD_CRC;
        } else if (offset != s->sink_next && offset != 0) {
            status = MD7_ERR_OUT_OF_ORDER;
        } else {
            if (flags & MD7_SINK_TO_SD) {
                status = dev->sink_sd
                    ? dev->sink_sd(dev->ctx, offset, chunk, n, (flags & MD7_SINK_LAST) != 0)
                    : MD7_ERR_NOT_SUPPORTED;
            }
            if (status == MD7_OK) s->sink_next = (flags & MD7_SINK_LAST) ? 0 : offset + (uint32_t)n;
        }
        begin_reply(&w, seq, MD7_REPLY(cmd), status);
        if (status == MD7_OK) put_u35(&w, offset);
        return end_reply(&w);
    }
    case MD7_CMD_SPIKE_SOURCE: {
        uint32_t offset = get_u35(r);
        uint16_t n = get_u14(r);
        if (r->bad || r->at != r->n || n > MD7_SYSEX_MAX_CHUNK) break;
        source_pattern(offset, chunk, n);
        begin_reply(&w, seq, MD7_REPLY(cmd), MD7_OK);
        put_u35(&w, offset);
        put_blob(&w, chunk, n);
        put_u35(&w, md7_crc32(chunk, n));
        return end_reply(&w);
    }
    case MD7_CMD_SPIKE_DEBUG: {
        uint16_t offset = get_u14(r);
        uint16_t n = get_u14(r);
        if (r->bad || r->at != r->n || n > MD7_SYSEX_MAX_CHUNK) break;
        if (offset > s->last_bad_len) offset = s->last_bad_len;
        if (n > s->last_bad_len - offset) n = (uint16_t)(s->last_bad_len - offset);
        begin_reply(&w, seq, MD7_REPLY(cmd), MD7_OK);
        put_u14(&w, s->last_bad_len);
        put_blob(&w, s->last_bad + offset, n);
        return end_reply(&w);
    }
    default:
        begin_reply(&w, seq, MD7_REPLY(cmd), MD7_ERR_UNKNOWN_CMD);
        return end_reply(&w);
    }

    begin_reply(&w, seq, MD7_REPLY(cmd), MD7_ERR_BAD_FORMAT);
    return end_reply(&w);
}

size_t md7_sysex_handle(md7_sysex_session_t *s, const md7_sysex_device_t *dev,
                        const uint8_t *msg, size_t len, uint8_t *reply)
{
    if (!md7_sysex_is_ours(msg, len) || len > MD7_SYSEX_MAX_MSG) return 0;
    uint8_t proto = msg[4], seq = msg[5], cmd = msg[6];
    if ((proto | seq | cmd) & 0x80) return 0;
    if (seq == 0 || cmd >= 0x40) return 0;        /* notices and replies */

    if (proto != MD7_SYSEX_PROTO) {
        writer_t w = { reply, 0 };
        begin_reply(&w, seq, MD7_REPLY(cmd), MD7_ERR_BAD_VERSION);
        return end_reply(&w);
    }

    /* The repeat rule: the same seq, command and bytes as the last request
     * answered gets that reply again. */
    uint32_t req_crc = md7_crc32(msg, len);
    if (s->last_seq == seq && s->last_cmd == cmd && s->last_req_crc == req_crc &&
        s->last_reply_len) {
        memcpy(reply, s->last_reply, s->last_reply_len);
        return s->last_reply_len;
    }

    const uint8_t *body = msg + MD7_SYSEX_HEADER_LEN;
    for (size_t i = 0; i < len - MD7_SYSEX_HEADER_LEN - 1; i++) {
        if (body[i] & 0x80) {
            memcpy(s->last_bad, msg, len);
            s->last_bad_len = (uint16_t)len;
            writer_t w = { reply, 0 };
            begin_reply(&w, seq, MD7_REPLY(cmd), MD7_ERR_BAD_FORMAT);
            return end_reply(&w);
        }
    }
    if (dev->forward && cmd > MD7_CMD_PING && cmd < MD7_CMD_CARD_FIRST) {
        s->last_seq = seq;
        s->last_cmd = cmd;
        s->last_req_crc = req_crc;
        s->last_reply_len = 0;              /* filled in when A answers */
        dev->forward(dev->ctx, s, msg + 5, len - 6);    /* from <seq> */
        return 0;
    }
    reader_t r = { body, len - MD7_SYSEX_HEADER_LEN - 1, 0, false };
    size_t n = handle_request(s, dev, seq, cmd, &r, reply);
    if (n > 7 && reply[7] == MD7_ERR_BAD_FORMAT) {
        memcpy(s->last_bad, msg, len);
        s->last_bad_len = (uint16_t)len;
    }

    s->last_seq = seq;
    s->last_cmd = cmd;
    s->last_req_crc = req_crc;
    s->last_reply_len = (uint16_t)n;
    memcpy(s->last_reply, reply, n);
    return n;
}
