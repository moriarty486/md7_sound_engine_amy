/*
 * midi_clock.c — see midi_clock.h. No ESP-IDF includes: also built by
 * test/host/Makefile.
 */
#include "midi_clock.h"

#include <string.h>

void mc_init(mc_t *c)
{
    memset(c, 0, sizeof(*c));
    c->mode = MC_INTERNAL;
    c->state = MC_OFF;
    c->align = 12;
}

static void restart_window(mc_t *c)
{
    c->have_last = false;
    c->bank_us = MC_BURST * MC_TICK_BANK_US;
    c->sum_us = 0;
    c->n = 0;
    c->target = 6;        /* a first estimate after a quarter of a beat */
    c->cand = 0;
}

static mc_res_t state_res(const mc_t *c, uint8_t acts)
{
    mc_res_t r = { .acts = (uint8_t)(acts | MC_ACT_STATE), .state = c->state,
                   .bpm = c->bpm };
    return r;
}

mc_res_t mc_set_mode(mc_t *c, uint8_t mode)
{
    mc_res_t r = { 0 };
    mc_mode_t m = mode == MC_SEND ? MC_SEND
                : mode == MC_EXTERNAL ? MC_EXTERNAL : MC_INTERNAL;
    if (m == c->mode) return r;

    /* Leaving send mode while playing: end what the hosts were told. */
    if (c->mode == MC_SEND && (c->out_running || c->out_pending)) r.out = 0xFC;
    c->out_running = c->out_pending = false;

    c->mode = m;
    c->bpm = 0;
    restart_window(c);
    c->state = m == MC_EXTERNAL ? MC_WAIT : MC_OFF;
    /* Either way the sequencer is on its own clock until a clock locks. */
    uint8_t out = r.out;
    r = state_res(c, MC_ACT_INTERNAL);
    r.out = out;
    return r;
}

static uint16_t bpm_from_window(const mc_t *c)
{
    /* n ticks of 24 per beat took sum_us: bpm = 60e6 * n / (24 * sum). */
    uint64_t num = 60000000ull * c->n;
    uint64_t den = 24ull * c->sum_us;
    if (den == 0) return 0;
    uint64_t bpm = (num + den / 2) / den;
    return bpm > 0xFFFF ? 0xFFFF : (uint16_t)bpm;
}

mc_res_t mc_rt_in(mc_t *c, uint8_t byte, uint32_t now_us)
{
    mc_res_t r = { 0 };
    if (c->mode != MC_EXTERNAL) return r;     /* dropped, never forwarded */

    if (byte == 0xFA || byte == 0xFB || byte == 0xFC) {
        r.acts = MC_ACT_FORWARD;
        r.forward = byte;
        if (byte == 0xFA) r.acts |= MC_ACT_REWIND;
        return r;
    }
    if (byte != 0xF8) return r;

    uint32_t dt = c->have_last ? now_us - c->last_us : 0;
    c->last_us = now_us;
    if (c->have_last && dt > MC_LOST_US) {
        /* A gap: a new clock, not a tick of the old one. */
        restart_window(c);
        c->last_us = now_us;
        if (c->state == MC_LOCKED) c->state = MC_WAIT;
    }
    if (!c->have_last) {
        c->have_last = true;
        return r;       /* one tick has no interval; lock on the second */
    }

    bool was_locked = c->state == MC_LOCKED;
    c->state = MC_LOCKED;

    /* Rate cap: the bank fills with time and each tick takes MC_TICK_BANK_US. */
    uint32_t cap = MC_BURST * MC_TICK_BANK_US;
    c->bank_us = (dt > cap || c->bank_us + dt > cap) ? cap : c->bank_us + dt;
    if (c->bank_us >= MC_TICK_BANK_US) {
        c->bank_us -= MC_TICK_BANK_US;
        r.acts |= MC_ACT_TICK;
    }

    c->sum_us += dt;
    if (++c->n >= c->target) {
        uint16_t bpm = bpm_from_window(c);
        c->n = 0;
        c->sum_us = 0;
        c->target = 24;
        if (bpm >= MC_BPM_MIN && bpm <= MC_BPM_MAX) {
            int diff = (int)bpm - (int)c->bpm;
            bool far = c->bpm == 0 || diff >= 2 || diff <= -2;
            if (far || (diff != 0 && c->cand == bpm)) {
                c->bpm = bpm;
                c->cand = 0;
                r.acts |= MC_ACT_STATE;
            } else {
                c->cand = diff != 0 ? bpm : 0;
            }
        }
    }
    if (!was_locked) r.acts |= MC_ACT_STATE;
    r.state = c->state;
    r.bpm = c->bpm;
    return r;
}

mc_res_t mc_poll(mc_t *c, uint32_t now_us)
{
    mc_res_t r = { 0 };
    if (c->mode != MC_EXTERNAL || c->state != MC_LOCKED) return r;
    if (now_us - c->last_us <= MC_LOST_US) return r;

    c->state = MC_LOST;
    restart_window(c);
    r = state_res(c, MC_ACT_INTERNAL | (c->bpm ? MC_ACT_TEMPO : 0));
    return r;
}

uint8_t mc_out_transport(mc_t *c, uint8_t action, uint8_t align)
{
    if (c->mode != MC_SEND) return 0;
    if (action == 1) {                        /* MD7_TRANSPORT_START */
        /* Even, so the boundary falls on a tick that sends a Clock. */
        if (align < 2) align = 2;
        if (align > 192) align = 192;
        c->align = (uint8_t)(align & ~1u);
        c->out_pending = true;
        return 0;
    }
    bool was = c->out_pending || c->out_running;
    c->out_pending = c->out_running = false;
    return was ? 0xFC : 0;
}

uint8_t mc_out_tick(mc_t *c, uint32_t tick_count, uint8_t out[2])
{
    uint8_t n = 0;
    if (c->mode != MC_SEND) return 0;
    if (c->out_pending && tick_count % c->align == 0) {
        c->out_pending = false;
        c->out_running = true;
        out[n++] = 0xFA;
    }
    if (c->out_running && (tick_count & 1u) == 0) out[n++] = 0xF8;
    return n;
}
