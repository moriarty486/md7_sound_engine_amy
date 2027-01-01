/*
 * md7_sysex.h — the MD-7 SysEx protocol (doc/sysex_implementation.md).
 *
 * Framing, value encodings, CRC and the request dispatcher. No ESP-IDF
 * dependencies, so test/host runs it against the spec's byte vectors.
 * What a request does on the device comes in through md7_sysex_device_t.
 *
 * The SD card commands (§6) are in md7_card.c.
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
#define MD7_SYSEX_MAX_CHUNK  384    /* raw bytes per READ / WRITE_CHUNK */
#define MD7_SYSEX_HEADER_LEN 7      /* F0 7D 4D 37 proto seq cmd */
#define MD7_STR_MAX          63     /* characters in a str */

/* Requests; the reply to request c is c + 0x40. */
#define MD7_CMD_HELLO        0x01
#define MD7_CMD_PING         0x02

/* SD card (§6.1): MD7_CMD_CARD_FIRST..LAST go to md7_card.c. */
#define MD7_CMD_CARD_INFO    0x20
#define MD7_CMD_LIST         0x21
#define MD7_CMD_HASH         0x22
#define MD7_CMD_READ         0x23
#define MD7_CMD_WRITE_BEGIN  0x24
#define MD7_CMD_WRITE_CHUNK  0x25
#define MD7_CMD_WRITE_END    0x26
#define MD7_CMD_WRITE_ABORT  0x27
#define MD7_CMD_DELETE       0x28
#define MD7_CMD_RENAME       0x29
#define MD7_CMD_SYNC_BEGIN   0x2A
#define MD7_CMD_SYNC_END     0x2B
/* Plays an edited patch from memory (§5.1). Commands stop at 0x2F: a reply is
 * c + 0x40, and 0x70 up are notices. */
#define MD7_CMD_PATCH_EDIT   0x2C
#define MD7_CMD_CARD_FIRST   MD7_CMD_CARD_INFO
#define MD7_CMD_CARD_LAST    MD7_CMD_SYNC_END
#define MD7_CMD_SCREEN_SUBSCRIBE 0x18   /* answered by Board A (§7) */
#define MD7_NOTICE_SCREEN_STATE 0x71
#define MD7_NOTICE_SCREEN_TILE  0x72
#define MD7_NOTICE_CARD_CHANGED 0x73
#define MD7_NOTICE_SYNC_STATE   0x74
#define MD7_REPLY(cmd)       ((uint8_t)((cmd) + 0x40))

/* Reply status codes (spec §8) */
#define MD7_OK               0x00
#define MD7_ERR_UNKNOWN_CMD  0x01
#define MD7_ERR_BAD_FORMAT   0x02
#define MD7_ERR_BAD_CRC      0x03
#define MD7_ERR_BUSY         0x04
#define MD7_ERR_NOT_SYNCING  0x05
#define MD7_ERR_INVALID_PATH 0x06
#define MD7_ERR_NOT_FOUND    0x07
#define MD7_ERR_NO_SPACE     0x08
#define MD7_ERR_IO           0x09
#define MD7_ERR_HASH_MISMATCH 0x0A
#define MD7_ERR_NOT_SUPPORTED 0x0B
#define MD7_ERR_OUT_OF_ORDER 0x0C
#define MD7_ERR_CANCELLED    0x0D
#define MD7_ERR_BAD_VERSION  0x0E
#define MD7_ERR_NO_CARD      0x0F

/* HELLO capability bits (§4) */
#define MD7_CAP_CARD_READ    0x01
#define MD7_CAP_CARD_WRITE   0x02
#define MD7_CAP_PARAMS       0x04   /* Board A says whether it has them */
#define MD7_CAP_SCREEN_STATE 0x08   /* likewise */
#define MD7_CAP_SCREEN_TILES 0x10   /* likewise */
#define MD7_CAP_PAGES_2_3    0x20   /* the MIDI and volume pages: Board A says, too */
#define MD7_CAP_PATCH_EDITS  0x40   /* patches.txt is read (doc/patches_file.md) */
#define MD7_CAP_PATCH_LIVE   0x80   /* PATCH_EDIT */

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
    /* The card commands (md7_card.h); NULL = MD7_ERR_NOT_SUPPORTED. */
    struct md7_card *card;
    uint8_t host;                  /* which connection sent the message */
    /* PATCH_EDIT: the text so far, and what plays a whole, checked one (NULL
     * text = no live version). Both NULL = MD7_ERR_UNKNOWN_CMD. */
    struct patch_live *live;
    void (*play_edit)(uint16_t patch, const char *text);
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
