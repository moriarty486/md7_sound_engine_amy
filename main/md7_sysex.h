/*
 * md7_sysex.h — the MD-7 SysEx protocol (doc/sysex_implementation.md).
 *
 * Framing, value encodings, CRC and the request dispatcher. No ESP-IDF
 * dependencies, so test/host runs it against the spec's byte vectors.
 * What a request does on the device comes in through md7_sysex_device_t.
 *
 * This is the F1 throughput spike: HELLO, PING and two SPIKE_* commands that
 * move chunks the size READ and WRITE_CHUNK will. The card commands of the
 * spec replace SPIKE_* in F2.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MD7_SYSEX_PROTO      0x01
#define MD7_SYSEX_MAX_MSG    512    /* longest message, F0 and F7 included */
#define MD7_SYSEX_MAX_CHUNK  384    /* raw bytes per SPIKE_SINK / SPIKE_SOURCE */
#define MD7_SYSEX_HEADER_LEN 7      /* F0 7D 4D 37 proto seq cmd */

/* Requests; the reply to request c is c + 0x40. */
#define MD7_CMD_HELLO        0x01
#define MD7_CMD_PING         0x02
#define MD7_CMD_SPIKE_SINK   0x2C   /* F1 only: host → device chunk */
#define MD7_CMD_SPIKE_SOURCE 0x2D   /* F1 only: device → host chunk */
#define MD7_CMD_SPIKE_DEBUG  0x2E   /* F1 only: the last bad-format request */
#define MD7_REPLY(cmd)       ((uint8_t)((cmd) + 0x40))
/* 0x20-0x2F are the card commands (spec §6), answered here. The other
 * requests after PING are about Board A's state. */
#define MD7_CMD_CARD_FIRST   0x20

/* SPIKE_SINK flags */
#define MD7_SINK_TO_SD       0x01   /* also write the chunk to the SD card */
#define MD7_SINK_LAST        0x02   /* the last chunk: close and delete the file */

/* Reply status codes (spec §8) */
#define MD7_OK               0x00
#define MD7_ERR_UNKNOWN_CMD  0x01
#define MD7_ERR_BAD_FORMAT   0x02
#define MD7_ERR_BAD_CRC      0x03
#define MD7_ERR_BUSY         0x04
#define MD7_ERR_IO           0x09
#define MD7_ERR_NOT_SUPPORTED 0x0B
#define MD7_ERR_OUT_OF_ORDER 0x0C
#define MD7_ERR_BAD_VERSION  0x0E
#define MD7_ERR_NO_CARD      0x0F

/* ── Encodings (spec §3) ─────────────────────────────────────────────── */

/** Packed size of n raw bytes: n + ceil(n / 7). */
size_t md7_packed_len(size_t n);

/** Packs n bytes into out (md7_packed_len(n) bytes). Returns that length. */
size_t md7_pack(const uint8_t *in, size_t n, uint8_t *out);

/**
 * Unpacks packed bytes into out. Returns false if a byte has bit 7 set, the
 * length is impossible (a lone header byte), or out_cap is too small.
 */
bool md7_unpack(const uint8_t *in, size_t packed, uint8_t *out, size_t out_cap,
                size_t *out_n);

/** CRC-32 as zlib computes it (reflected 0xEDB88320, init and xor 0xFFFFFFFF). */
uint32_t md7_crc32(const uint8_t *data, size_t n);

/* ── Device hooks ─────────────────────────────────────────────────────── */

typedef struct md7_sysex_session md7_sysex_session_t;

typedef struct {
    void *ctx;
    /* Firmware versions; 0x7F 0x7F 0x7F where unknown. */
    uint8_t version_c[3];
    uint8_t version_a[3];
    uint8_t version_b[3];
    uint16_t capabilities;
    /* SPIKE_SINK with MD7_SINK_TO_SD: write n bytes at offset. Returns a
     * status code. NULL = SD not offered (MD7_ERR_NOT_SUPPORTED). */
    uint8_t (*sink_sd)(void *ctx, uint32_t offset, const uint8_t *data,
                       size_t n, bool last);
    /* A request for Board A (spec §1): body is <seq> <cmd> <payload…>, all
     * 7-bit. The reply is sent later, not by md7_sysex_handle().
     * NULL = answered MD7_ERR_UNKNOWN_CMD. */
    void (*forward)(void *ctx, md7_sysex_session_t *s, const uint8_t *body,
                    size_t n);
} md7_sysex_device_t;

/* Per-connection state, for the repeat rule (spec §2): a request repeated
 * with the same seq and bytes gets the same reply, without acting twice. */
struct md7_sysex_session {
    uint8_t last_seq;              /* 0 = none */
    uint8_t last_cmd;
    uint32_t last_req_crc;
    uint16_t last_reply_len;
    uint8_t last_reply[MD7_SYSEX_MAX_MSG];
    uint32_t sink_next;            /* SPIKE_SINK: the next offset expected */
    uint16_t last_bad_len;         /* SPIKE_DEBUG: the last request answered */
    uint8_t last_bad[MD7_SYSEX_MAX_MSG];   /* bad-format, as received */
};

void md7_sysex_session_reset(md7_sysex_session_t *s);

/** True if msg is a complete MD-7 SysEx message (any protocol version). */
bool md7_sysex_is_ours(const uint8_t *msg, size_t len);

/**
 * Handles one complete message (F0 … F7). Writes the reply into reply
 * (MD7_SYSEX_MAX_MSG bytes) and returns its length, or 0 when nothing should
 * be sent now (not ours, a notice, seq 0, or passed to Board A).
 */
size_t md7_sysex_handle(md7_sysex_session_t *s, const md7_sysex_device_t *dev,
                        const uint8_t *msg, size_t len, uint8_t *reply);

#ifdef __cplusplus
}
#endif
