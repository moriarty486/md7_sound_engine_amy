/*
 * md7_sysex.c — see md7_sysex.h. Every length is checked before a byte is
 * read: the host is untrusted.
 */
#include "md7_sysex.h"
#include "md7_card.h"
#include "md7_wire.h"
#include "patch_live.h"

#include <string.h>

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

/* ── Replies ──────────────────────────────────────────────────────────── */

static void begin_reply(writer_t *w, uint8_t seq, uint8_t cmd, uint8_t status)
{
    put_header(w, seq, cmd);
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
           memcmp(msg, MD7_SYSEX_MAGIC, sizeof(MD7_SYSEX_MAGIC)) == 0 && msg[len - 1] == 0xF7;
}

static size_t handle_request(const md7_sysex_device_t *dev, uint8_t seq,
                             uint8_t cmd, reader_t *r, uint8_t *reply)
{
    writer_t w = { reply, 0 };

    if (cmd >= MD7_CMD_CARD_FIRST && cmd <= MD7_CMD_CARD_LAST) {
        begin_reply(&w, seq, MD7_REPLY(cmd), MD7_OK);
        uint8_t status = dev->card
            ? md7_card_request(dev->card, dev->host, cmd, r, &w)
            : MD7_ERR_NOT_SUPPORTED;
        if (status != MD7_OK) begin_reply(&w, seq, MD7_REPLY(cmd), status);
        return end_reply(&w);
    }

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

    case MD7_CMD_PATCH_EDIT: {
        if (!dev->live || !dev->play_edit) {
            begin_reply(&w, seq, MD7_REPLY(cmd), MD7_ERR_UNKNOWN_CMD);
            return end_reply(&w);
        }
        uint16_t patch = get_u14(r), total = get_u14(r), offset = get_u14(r);
        if (r->bad) break;
        /* The text is ASCII, so it travels as it is. */
        patch_live_result_t got = patch_live_piece(dev->live, dev->host, patch, total,
                                                   offset, r->p + r->at, r->n - r->at);
        if (got == PATCH_LIVE_BAD) break;
        if (got == PATCH_LIVE_DONE) dev->play_edit(patch, dev->live->text);
        if (got == PATCH_LIVE_DROP) dev->play_edit(patch, NULL);
        begin_reply(&w, seq, MD7_REPLY(cmd),
                    got == PATCH_LIVE_ORDER ? MD7_ERR_OUT_OF_ORDER : MD7_OK);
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
    size_t n = handle_request(dev, seq, cmd, &r, reply);

    s->last_seq = seq;
    s->last_cmd = cmd;
    s->last_req_crc = req_crc;
    s->last_reply_len = (uint16_t)n;
    memcpy(s->last_reply, reply, n);
    return n;
}
