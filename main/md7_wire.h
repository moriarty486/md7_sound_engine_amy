/*
 * md7_wire.h — reading request payloads and writing replies (spec §2, §3).
 * Shared by the dispatcher (md7_sysex.c) and the card commands (md7_card.c).
 *
 * A reader never reads past its n bytes: a short or oversized field sets
 * `bad`, and every later read returns zero. A writer does not check space;
 * its callers bound what they write.
 */
#pragma once

#include <string.h>

#include "md7_sysex.h"

static const uint8_t MD7_SYSEX_MAGIC[4] = { 0xF0, 0x7D, 0x4D, 0x37 };

typedef struct md7_reader {
    const uint8_t *p;
    size_t n;
    size_t at;
    bool bad;
} reader_t;

static inline uint32_t get_bits(reader_t *r, int bytes)
{
    if (r->bad || r->n - r->at < (size_t)bytes) { r->bad = true; return 0; }
    uint64_t v = 0;
    for (int i = 0; i < bytes; i++) v |= (uint64_t)(r->p[r->at + i] & 0x7F) << (7 * i);
    r->at += (size_t)bytes;
    if (v > 0xFFFFFFFFu) { r->bad = true; return 0; }
    return (uint32_t)v;
}

static inline uint8_t get_u7(reader_t *r) { return (uint8_t)get_bits(r, 1); }
static inline uint16_t get_u14(reader_t *r) { return (uint16_t)get_bits(r, 2); }
static inline uint32_t get_u35(reader_t *r) { return get_bits(r, 5); }

/* pack(n): exactly n raw bytes. */
static inline void get_packed(reader_t *r, uint8_t *out, size_t n)
{
    size_t packed = md7_packed_len(n);
    size_t got = 0;
    if (r->bad || r->n - r->at < packed ||
        !md7_unpack(r->p + r->at, packed, out, n, &got) || got != n) {
        r->bad = true;
        return;
    }
    r->at += packed;
}

/* blob: u14 raw length, then the packed bytes. */
static inline size_t get_blob(reader_t *r, uint8_t *out, size_t cap)
{
    size_t n = get_u14(r);
    if (r->bad || n > cap) { r->bad = true; return 0; }
    get_packed(r, out, n);
    return r->bad ? 0 : n;
}

/* str: ASCII 20–7E then 00, at most MD7_STR_MAX characters. */
static inline void get_str(reader_t *r, char out[MD7_STR_MAX + 1])
{
    out[0] = '\0';
    for (size_t i = 0; !r->bad && r->at < r->n && i <= MD7_STR_MAX; i++) {
        uint8_t c = r->p[r->at++];
        if (c == 0) { out[i] = '\0'; return; }
        if (c < 0x20 || c > 0x7E || i == MD7_STR_MAX) break;
        out[i] = (char)c;
    }
    out[0] = '\0';
    r->bad = true;
}

typedef struct md7_writer {
    uint8_t *p;
    size_t at;
} writer_t;

static inline void put_u7(writer_t *w, uint8_t v) { w->p[w->at++] = v & 0x7F; }

static inline void put_bits(writer_t *w, uint32_t v, int bytes)
{
    for (int i = 0; i < bytes; i++) w->p[w->at++] = (uint8_t)((v >> (7 * i)) & 0x7F);
}

static inline void put_u14(writer_t *w, uint16_t v) { put_bits(w, v, 2); }
static inline void put_u35(writer_t *w, uint32_t v) { put_bits(w, v, 5); }

static inline void put_packed(writer_t *w, const uint8_t *data, size_t n)
{
    w->at += md7_pack(data, n, w->p + w->at);
}

static inline void put_blob(writer_t *w, const uint8_t *data, size_t n)
{
    put_u14(w, (uint16_t)n);
    put_packed(w, data, n);
}

/* s must already be ASCII 20–7E and at most MD7_STR_MAX long. */
static inline void put_str(writer_t *w, const char *s)
{
    size_t n = strlen(s);
    memcpy(w->p + w->at, s, n + 1);
    w->at += n + 1;
}

/* F0 7D 4D 37 proto seq cmd */
static inline void put_header(writer_t *w, uint8_t seq, uint8_t cmd)
{
    memcpy(w->p, MD7_SYSEX_MAGIC, sizeof(MD7_SYSEX_MAGIC));
    w->at = sizeof(MD7_SYSEX_MAGIC);
    put_u7(w, MD7_SYSEX_PROTO);
    put_u7(w, seq);
    put_u7(w, cmd);
}
