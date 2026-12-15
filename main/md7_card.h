/*
 * md7_card.h — the SD card commands of the MD-7 SysEx protocol
 * (doc/sysex_implementation.md §6).
 *
 * No ESP-IDF dependencies: files go through stdio and dirent under `root`,
 * everything else through md7_card_ops_t, so test/host runs it against a
 * temporary directory. Not thread-safe: one task calls it.
 *
 * Paths and sizes come from the host and are untrusted.
 */
#pragma once

#include <stdio.h>

#include "md7_sysex.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MD7_HOST_TIMEOUT_MS  3000              /* §4: the host is gone */
#define MD7_CARD_RESERVE     (1024u * 1024u)   /* §6.4: left free by writes */

/* Room for a SHA-256 context (mbedtls on the device). */
typedef struct { uint64_t opaque[40]; } md7_sha256_t;

struct md7_reader;                 /* md7_wire.h */
struct md7_writer;

typedef struct {
    void *ctx;
    const char *root;                          /* "/sdcard" */
    bool (*mounted)(void *ctx);
    /* label: whatever the card has; the module drops non-ASCII. */
    bool (*info)(void *ctx, uint32_t *total_kib, uint32_t *free_kib,
                 uint32_t *serial, char label[MD7_STR_MAX + 1]);
    void (*sha_start)(md7_sha256_t *sha);
    void (*sha_update)(md7_sha256_t *sha, const uint8_t *data, size_t n);
    void (*sha_finish)(md7_sha256_t *sha, uint8_t out[32]);
    /* Stop whatever streams from the card. false = busy, sync refused. */
    bool (*sync_begin)(void *ctx);
    /* The sync is over, however it ended: resume and reload. */
    void (*sync_end)(void *ctx);
} md7_card_ops_t;

typedef struct md7_card {
    const md7_card_ops_t *ops;
    uint8_t owner;                 /* syncing host + 1; 0 = none */
    uint8_t cancelled;             /* host + 1 whose sync was cancelled */
    uint32_t owner_heard_ms;

    FILE *wfile;                   /* the one open write, to <wpath>.part */
    char wpath[MD7_STR_MAX + 1];
    uint32_t wsize, wdone;
    uint32_t last_offset, last_crc;    /* the last chunk, for retries */
    bool has_last;
    uint8_t wsha_want[32];
    md7_sha256_t wsha;

    FILE *rfile;                   /* kept open between READs */
    char rpath[MD7_STR_MAX + 1];
    uint32_t rsize, rpos;
    uint32_t read_used_ms;
    bool read_touched;
} md7_card_t;

void md7_card_init(md7_card_t *c, const md7_card_ops_t *ops);

/**
 * Runs one card request (cmd 0x20–0x2B) from `host`: reads its payload from r
 * and, on MD7_OK, appends the reply payload to w (which already holds the
 * header and status). Returns the status.
 */
uint8_t md7_card_request(md7_card_t *c, uint8_t host, uint8_t cmd,
                         struct md7_reader *r, struct md7_writer *w);

/** Call after handling any MD-7 message from `host`. */
void md7_card_heard(md7_card_t *c, uint8_t host, uint32_t now_ms);

/**
 * Call often. Ends the sync of a host quiet for MD7_HOST_TIMEOUT_MS and
 * returns that host, else -1. Also closes an idle read handle.
 */
int md7_card_tick(md7_card_t *c, uint32_t now_ms);

/** The user cancelled on the device (§6.3). Returns the host that was
 *  syncing, else -1. Its card changes answer `cancelled` until it sends
 *  SYNC_BEGIN or SYNC_END. */
int md7_card_cancel(md7_card_t *c);

/* Notices: out holds MD7_SYSEX_MAX_MSG bytes; the length is returned. */
size_t md7_card_changed_notice(const char *path, uint8_t *out);  /* 0x73 */
size_t md7_sync_state_notice(uint8_t state, uint8_t *out);       /* 0x74 */

#ifdef __cplusplus
}
#endif
