/*
 * midi_clock.h — MIDI clock and transport, in and out
 *
 * Pure logic with no ESP-IDF includes, so test/host/Makefile builds it. The
 * glue (midi_clock_esp.c) holds the lock, calls AMY and sends the bytes.
 *
 * In (mode MC_EXTERNAL): MIDI Clock (F8) from a host drives AMY's sequencer, so
 * the sequencer, the drum looper and every beat pulse follow the host. The
 * clock is checked before it is used: ticks arriving faster than 180 a second
 * on average are dropped, and a clock that stops for MC_LOST_US hands the
 * sequencer back to its own clock at the last tempo.
 *
 * Out (mode MC_SEND): the sequencer's own ticks produce F8, and Board A's play
 * and stop become FA and FC, so a host or a drum machine can follow.
 *
 * Nothing here runs unless the mode is not MC_INTERNAL.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* The same values as MD7_CLOCK_* in md7_protocol.h (midi_clock_esp.c checks). */
typedef enum { MC_INTERNAL = 0, MC_SEND = 1, MC_EXTERNAL = 2 } mc_mode_t;
/* The same values as MD7_CLOCK_STATE_*. */
typedef enum { MC_OFF = 0, MC_WAIT = 1, MC_LOCKED = 2, MC_LOST = 3 } mc_state_t;

/* No F8 for this long: the clock has stopped (a beat at 5 BPM is longer). */
#define MC_LOST_US        500000u
/* Sustained rate cap: 180 ticks a second is 450 BPM, past the 400 the sequencer
 * accepts. A burst of up to MC_BURST ticks is allowed, because a delayed task
 * sees a few ticks at once. */
#define MC_TICK_BANK_US   5555u
#define MC_BURST          24u
#define MC_BPM_MIN        20u
#define MC_BPM_MAX        400u

enum {
    MC_ACT_TICK     = 1 << 0,  /* give AMY one external tick (two of its own) */
    MC_ACT_FORWARD  = 1 << 1,  /* send r.forward to Board A as host input */
    MC_ACT_REWIND   = 1 << 2,  /* next tick is step 0 (Start) */
    MC_ACT_INTERNAL = 1 << 3,  /* AMY back on its own clock, running */
    MC_ACT_TEMPO    = 1 << 4,  /* set AMY's own tempo to r.bpm */
    MC_ACT_STATE    = 1 << 5,  /* tell Board A: r.state, r.bpm */
};

typedef struct {
    uint8_t acts;
    uint8_t forward;     /* FA, FB or FC */
    uint8_t out;         /* a real-time byte to send to the hosts, or 0 */
    uint8_t state;       /* mc_state_t */
    uint16_t bpm;
} mc_res_t;

typedef struct {
    mc_mode_t mode;
    mc_state_t state;
    /* In */
    bool have_last;
    uint32_t last_us;
    uint32_t bank_us;
    uint32_t sum_us;
    uint8_t n, target;
    uint16_t bpm;         /* last tempo reported, 0 = none yet */
    uint16_t cand;        /* a 1 BPM change waits for a second window */
    /* Out */
    bool out_pending;     /* Start waits for a step boundary */
    bool out_running;
    uint8_t align;        /* ticks between boundaries, even, 2..192 */
} mc_t;

void mc_init(mc_t *c);

/* A new mode. Leaving MC_SEND while playing returns the Stop to send. */
mc_res_t mc_set_mode(mc_t *c, uint8_t mode);

/* A real-time byte from a host (F8, FA, FB or FC; others are ignored). */
mc_res_t mc_rt_in(mc_t *c, uint8_t byte, uint32_t now_us);

/* Call at least every 250 ms: notices a clock that stopped. */
mc_res_t mc_poll(mc_t *c, uint32_t now_us);

/* Board A started (MD7_TRANSPORT_START, with its align) or stopped. Returns the
 * byte to send at once (a Stop), or 0. */
uint8_t mc_out_transport(mc_t *c, uint8_t action, uint8_t align);

/* AMY's tick count, from its sequencer hook. Writes up to two bytes to send
 * (Start, then Clock) and returns how many. */
uint8_t mc_out_tick(mc_t *c, uint32_t tick_count, uint8_t out[2]);

#ifdef __cplusplus
}
#endif
