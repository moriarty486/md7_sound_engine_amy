/*
 * md7_tunnel.h — SysEx requests about Board A's state (spec §1).
 *
 * Board C passes them to Board A as CMD_HOST_REQ and returns A's
 * CMD_HOST_RSP to the host they came from, or answers NAK busy after
 * MD7_TUNNEL_TIMEOUT_MS. No ESP-IDF dependencies, so test/host runs it.
 * Not thread safe: Board C calls all of it from the MIDI input task.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "md7_sysex.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MD7_TUNNEL_TIMEOUT_MS  200
#define MD7_TUNNEL_PENDING     4     /* requests waiting for Board A at once */
#define MD7_TUNNEL_MAX_BODY    127   /* MD7_HOST_BODY_MAX: one UART frame */
#define MD7_TUNNEL_ASK_MS      2000  /* retry for Board A's version */
#define MD7_TUNNEL_LONG_MAX    504   /* MD7_HOST_LONG_BODY_MAX: a notice in pieces */
#define MD7_TUNNEL_QUIET_MS    3000  /* a host this quiet is gone (spec §4) */
#define MD7_TUNNEL_STOP_MS     1000  /* at most one unasked stop to Board A */
#define MD7_TUNNEL_SRC_BLE     1     /* MIDI_IN_SRC_BLE: gets no notices */
/* CMD_HOST_RSP_PART flags (md7_protocol.h) */
#define MD7_TUNNEL_PART_FIRST  0x01
#define MD7_TUNNEL_PART_LAST   0x02

typedef struct {
    void *ctx;
    /* Sends CMD_HOST_REQ with this data (source + body). False if not sent. */
    bool (*to_a)(void *ctx, const uint8_t *data, size_t n);
    /* Sends one complete SysEx message to a host (MIDI_IN_SRC_*). */
    void (*to_host)(void *ctx, uint8_t source, const uint8_t *msg, size_t len);
} md7_tunnel_io_t;

typedef struct {
    bool used;
    uint8_t source, seq, cmd;
    uint32_t req_crc;
    uint32_t deadline_ms;
    md7_sysex_session_t *session;
} md7_tunnel_pending_t;

typedef struct {
    md7_tunnel_io_t io;
    md7_tunnel_pending_t pending[MD7_TUNNEL_PENDING];
    uint8_t version_a[3];          /* 7F 7F 7F until Board A has answered */
    uint16_t caps_a;               /* HELLO bits Board A vouches for */
    bool asked;
    uint32_t next_ask_ms;
    /* A notice arriving in pieces (CMD_HOST_RSP_PART). */
    uint8_t long_body[MD7_TUNNEL_LONG_MAX];
    size_t long_len;
    bool long_open;                /* a first piece came, the last not yet */
    bool part_known;
    uint8_t part_next;             /* the counter the next piece should carry */
    /* Notices go only to the wired host (USB or Power In) that last asked
     * Board A about that kind of thing. */
    uint8_t notice_host;
    /* The screen mirror: on while screen_host has subscribed and keeps
     * talking; screen notices go nowhere otherwise, and Board A is told. */
    uint8_t screen_host;
    bool screen_on;
    uint32_t heard_ms;             /* screen_host's last MD-7 message */
    bool stop_due;
    uint32_t next_stop_ms;
} md7_tunnel_t;

void md7_tunnel_init(md7_tunnel_t *t, const md7_tunnel_io_t *io);

/**
 * md7_sysex_device_t.forward: pass a request to Board A. body is <seq> <cmd>
 * <payload…>, all 7-bit. A repeat of a request still waiting is dropped.
 * The reply is cached in session for the repeat rule.
 */
void md7_tunnel_forward(md7_tunnel_t *t, uint8_t source,
                        md7_sysex_session_t *session, const uint8_t *body,
                        size_t n, uint32_t now_ms);

/** CMD_HOST_RSP data (source + reply or notice body). Bad ones are ignored. */
void md7_tunnel_from_a(md7_tunnel_t *t, const uint8_t *data, size_t n);

/** CMD_HOST_RSP_PART data (flags + piece). The joined pieces are one notice
 *  body; a lost piece drops that notice. */
void md7_tunnel_part_from_a(md7_tunnel_t *t, const uint8_t *data, size_t n);

/** A host sent an MD-7 message (PING included): it is still there. */
void md7_tunnel_heard(md7_tunnel_t *t, uint8_t source, uint32_t now_ms);

/** Times out requests and asks Board A's version while it is unknown.
 *  Stops Board A's screen stream once its host has gone quiet.
 *  Returns how long until it needs calling again, UINT32_MAX = never. */
uint32_t md7_tunnel_poll(md7_tunnel_t *t, uint32_t now_ms);

#ifdef __cplusplus
}
#endif
