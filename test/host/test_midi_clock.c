/*
 * Host tests for main/midi_clock.c. Build and run with `make -C test/host`.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "midi_clock.h"

static int failures;
static int checks;

#define CHECK(cond)                                                        \
    do {                                                                   \
        checks++;                                                          \
        if (!(cond)) {                                                     \
            failures++;                                                    \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__,         \
                    __LINE__, #cond);                                      \
        }                                                                  \
    } while (0)

/* Interval of one MIDI clock at `bpm`, in µs. */
static uint32_t tick_us(unsigned bpm) { return 60000000u / (bpm * 24u); }

typedef struct { int ticks, states, last_bpm, last_state; } run_t;

static void note(run_t *run, mc_res_t r)
{
    if (r.acts & MC_ACT_TICK) run->ticks++;
    if (r.acts & MC_ACT_STATE) {
        run->states++;
        run->last_bpm = r.bpm;
        run->last_state = r.state;
    }
}

/* n clocks at `bpm`, starting at *t, with up to +-jitter µs on each. */
static void clocks(mc_t *c, run_t *run, uint32_t *t, int n, unsigned bpm,
                   int jitter)
{
    for (int i = 0; i < n; i++) {
        int j = jitter ? (rand() % (2 * jitter + 1)) - jitter : 0;
        *t += tick_us(bpm);
        note(run, mc_rt_in(c, 0xF8, *t + (uint32_t)j));
    }
}

static void test_internal_ignores_everything(void)
{
    mc_t c;
    mc_init(&c);
    const uint8_t bytes[] = { 0xF8, 0xFA, 0xFB, 0xFC };
    for (unsigned i = 0; i < sizeof(bytes); i++) {
        mc_res_t r = mc_rt_in(&c, bytes[i], 1000 * i);
        CHECK(r.acts == 0);
        CHECK(r.out == 0);
    }
    uint8_t out[2];
    CHECK(mc_out_tick(&c, 0, out) == 0);
    CHECK(mc_out_transport(&c, 1, 48) == 0);
    CHECK(mc_out_tick(&c, 48, out) == 0);
    CHECK(mc_poll(&c, 10000000).acts == 0);
}

static void test_follow_locks_on_second_tick(void)
{
    mc_t c;
    mc_init(&c);
    mc_res_t r = mc_set_mode(&c, MC_EXTERNAL);
    CHECK(r.acts & MC_ACT_INTERNAL);
    CHECK(r.state == MC_WAIT);

    uint32_t t = 1000;
    run_t run = { 0 };
    note(&run, mc_rt_in(&c, 0xF8, t));
    CHECK(run.ticks == 0);                 /* one tick has no interval */
    CHECK(c.state == MC_WAIT);
    clocks(&c, &run, &t, 1, 120, 0);
    CHECK(run.ticks == 1);
    CHECK(c.state == MC_LOCKED);
    CHECK(run.last_state == MC_LOCKED);
}

static void test_tempo_estimate(void)
{
    mc_t c;
    mc_init(&c);
    mc_set_mode(&c, MC_EXTERNAL);
    uint32_t t = 0;
    run_t run = { 0 };
    clocks(&c, &run, &t, 100, 120, 300);   /* 0.3 ms of jitter */
    CHECK(run.last_bpm == 120);
    int before = run.states;
    clocks(&c, &run, &t, 240, 120, 300);
    CHECK(run.states == before);           /* steady: nothing more to say */

    clocks(&c, &run, &t, 100, 90, 300);    /* a real change is reported */
    CHECK(run.last_bpm == 90);
    clocks(&c, &run, &t, 100, 133, 0);
    CHECK(run.last_bpm == 133);
}

static void test_tempo_out_of_range_not_reported(void)
{
    mc_t c;
    mc_init(&c);
    mc_set_mode(&c, MC_EXTERNAL);
    uint32_t t = 0;
    run_t run = { 0 };
    clocks(&c, &run, &t, 60, 120, 0);
    CHECK(run.last_bpm == 120);
    clocks(&c, &run, &t, 200, 10, 0);      /* below 20 BPM */
    CHECK(run.last_bpm == 120);
}

static void test_rate_cap_drops_a_flood(void)
{
    mc_t c;
    mc_init(&c);
    mc_set_mode(&c, MC_EXTERNAL);
    uint32_t t = 0;
    run_t run = { 0 };
    clocks(&c, &run, &t, 50, 120, 0);
    run.ticks = 0;
    /* 10000 clocks, 100 µs apart: one second of 10 kHz. */
    for (int i = 0; i < 10000; i++) {
        t += 100;
        note(&run, mc_rt_in(&c, 0xF8, t));
    }
    CHECK(run.ticks <= 180 + (int)MC_BURST + 2);
    CHECK(run.ticks >= 150);               /* still follows at the cap */
}

static void test_burst_after_a_stall_is_kept(void)
{
    mc_t c;
    mc_init(&c);
    mc_set_mode(&c, MC_EXTERNAL);
    uint32_t t = 0;
    run_t run = { 0 };
    clocks(&c, &run, &t, 50, 120, 0);
    t += 4 * tick_us(120);                 /* the task was away for 4 ticks */
    run.ticks = 0;
    for (int i = 0; i < 4; i++) note(&run, mc_rt_in(&c, 0xF8, t + 10u * i));
    CHECK(run.ticks == 4);
}

static void test_transport_forwarded_only_when_following(void)
{
    mc_t c;
    mc_init(&c);
    mc_set_mode(&c, MC_EXTERNAL);
    mc_res_t r = mc_rt_in(&c, 0xFA, 5);
    CHECK((r.acts & MC_ACT_FORWARD) && r.forward == 0xFA);
    CHECK(r.acts & MC_ACT_REWIND);
    r = mc_rt_in(&c, 0xFB, 6);
    CHECK((r.acts & MC_ACT_FORWARD) && r.forward == 0xFB);
    CHECK(!(r.acts & MC_ACT_REWIND));
    r = mc_rt_in(&c, 0xFC, 7);
    CHECK((r.acts & MC_ACT_FORWARD) && r.forward == 0xFC);
    CHECK(mc_rt_in(&c, 0xFE, 8).acts == 0);   /* anything else: nothing */
    CHECK(mc_rt_in(&c, 0x90, 8).acts == 0);
}

static void test_lost_clock_falls_back(void)
{
    mc_t c;
    mc_init(&c);
    mc_set_mode(&c, MC_EXTERNAL);
    uint32_t t = 0;
    run_t run = { 0 };
    clocks(&c, &run, &t, 100, 100, 0);
    CHECK(run.last_bpm == 100);
    CHECK(mc_poll(&c, t + MC_LOST_US).acts == 0);       /* not yet */
    mc_res_t r = mc_poll(&c, t + MC_LOST_US + 1);
    CHECK(r.acts & MC_ACT_INTERNAL);
    CHECK((r.acts & MC_ACT_TEMPO) && r.bpm == 100);
    CHECK(r.state == MC_LOST);
    CHECK(mc_poll(&c, t + 5 * MC_LOST_US).acts == 0);   /* once */

    /* The clock comes back: waits for a second tick, then locks again. */
    uint32_t t2 = t + 3000000;
    run.ticks = 0;
    note(&run, mc_rt_in(&c, 0xF8, t2));
    CHECK(run.ticks == 0);
    note(&run, mc_rt_in(&c, 0xF8, t2 + tick_us(100)));
    CHECK(run.ticks == 1);
    CHECK(c.state == MC_LOCKED);
}

static void test_gap_without_poll_restarts(void)
{
    mc_t c;
    mc_init(&c);
    mc_set_mode(&c, MC_EXTERNAL);
    uint32_t t = 0;
    run_t run = { 0 };
    clocks(&c, &run, &t, 50, 120, 0);
    t += 2000000;                           /* poll never ran */
    run.ticks = 0;
    note(&run, mc_rt_in(&c, 0xF8, t));
    CHECK(run.ticks == 0);
}

static void test_leaving_external(void)
{
    mc_t c;
    mc_init(&c);
    mc_set_mode(&c, MC_EXTERNAL);
    uint32_t t = 0;
    run_t run = { 0 };
    clocks(&c, &run, &t, 50, 120, 0);
    mc_res_t r = mc_set_mode(&c, MC_INTERNAL);
    CHECK(r.acts & MC_ACT_INTERNAL);
    CHECK(r.state == MC_OFF && r.bpm == 0);
    CHECK(mc_rt_in(&c, 0xF8, t + 1).acts == 0);
    CHECK(mc_set_mode(&c, MC_INTERNAL).acts == 0);   /* no change: no news */
}

static void test_out_start_waits_for_the_boundary(void)
{
    mc_t c;
    mc_init(&c);
    mc_set_mode(&c, MC_SEND);
    uint8_t out[2];
    for (uint32_t t = 0; t < 200; t++) CHECK(mc_out_tick(&c, t, out) == 0);

    CHECK(mc_out_transport(&c, 1, 48) == 0);
    /* Ticks 201..239: nothing; tick 240 is a multiple of 48. */
    for (uint32_t t = 201; t < 240; t++) CHECK(mc_out_tick(&c, t, out) == 0);
    CHECK(mc_out_tick(&c, 240, out) == 2);
    CHECK(out[0] == 0xFA && out[1] == 0xF8);
    CHECK(mc_out_tick(&c, 241, out) == 0);          /* odd: no clock */
    CHECK(mc_out_tick(&c, 242, out) == 1 && out[0] == 0xF8);

    /* One clock per 24 PPQ: 24 per quarter of 48 ticks. */
    int clocks_sent = 0;
    for (uint32_t t = 243; t < 243 + 48; t++) clocks_sent += mc_out_tick(&c, t, out);
    CHECK(clocks_sent == 24);

    CHECK(mc_out_transport(&c, 0, 0) == 0xFC);
    CHECK(mc_out_tick(&c, 300, out) == 0);
    CHECK(mc_out_transport(&c, 0, 0) == 0);          /* already stopped */
}

static void test_out_align_is_clamped_and_even(void)
{
    mc_t c;
    mc_init(&c);
    mc_set_mode(&c, MC_SEND);
    uint8_t out[2];
    mc_out_transport(&c, 1, 0);                      /* hostile: 0 */
    CHECK(c.align == 2);
    CHECK(mc_out_tick(&c, 2, out) == 2);
    mc_out_transport(&c, 0, 0);
    mc_out_transport(&c, 1, 255);
    CHECK(c.align == 192);
    mc_out_transport(&c, 0, 0);
    mc_out_transport(&c, 1, 13);
    CHECK(c.align == 12);
}

static void test_out_stop_before_start_fires(void)
{
    mc_t c;
    mc_init(&c);
    mc_set_mode(&c, MC_SEND);
    mc_out_transport(&c, 1, 48);
    CHECK(mc_out_transport(&c, 0, 0) == 0xFC);   /* hosts never saw Start,
                                                    a Stop is harmless */
    uint8_t out[2];
    CHECK(mc_out_tick(&c, 48, out) == 0);
}

static void test_out_leaving_send_stops(void)
{
    mc_t c;
    mc_init(&c);
    mc_set_mode(&c, MC_SEND);
    uint8_t out[2];
    mc_out_transport(&c, 1, 2);
    mc_out_tick(&c, 2, out);
    mc_res_t r = mc_set_mode(&c, MC_INTERNAL);
    CHECK(r.out == 0xFC);
    CHECK(mc_out_tick(&c, 4, out) == 0);
}

static void test_out_ignored_when_not_sending(void)
{
    mc_t c;
    mc_init(&c);
    mc_set_mode(&c, MC_EXTERNAL);
    uint8_t out[2];
    CHECK(mc_out_transport(&c, 1, 48) == 0);
    CHECK(mc_out_tick(&c, 48, out) == 0);    /* following: never also send */
}

static void test_random_bytes_never_misbehave(void)
{
    mc_t c;
    mc_init(&c);
    srand(7);
    uint32_t t = 0;
    for (int i = 0; i < 200000; i++) {
        t += (uint32_t)(rand() % 40000);
        if (i % 5000 == 0) mc_set_mode(&c, (uint8_t)(rand() % 6));
        mc_res_t r = mc_rt_in(&c, (uint8_t)rand(), t);
        CHECK(r.state <= MC_LOST);
        if (i % 7 == 0) mc_poll(&c, t);
        if (i % 11 == 0) mc_out_transport(&c, (uint8_t)rand(), (uint8_t)rand());
        uint8_t out[2];
        CHECK(mc_out_tick(&c, (uint32_t)rand(), out) <= 2);
        CHECK(c.align >= 2 && c.align <= 192 && (c.align & 1) == 0);
    }
}

int main(void)
{
    test_internal_ignores_everything();
    test_follow_locks_on_second_tick();
    test_tempo_estimate();
    test_tempo_out_of_range_not_reported();
    test_rate_cap_drops_a_flood();
    test_burst_after_a_stall_is_kept();
    test_transport_forwarded_only_when_following();
    test_lost_clock_falls_back();
    test_gap_without_poll_restarts();
    test_leaving_external();
    test_out_start_waits_for_the_boundary();
    test_out_align_is_clamped_and_even();
    test_out_stop_before_start_fires();
    test_out_leaving_send_stops();
    test_out_ignored_when_not_sending();
    test_random_bytes_never_misbehave();

    if (failures) {
        fprintf(stderr, "%d of %d checks failed\n", failures, checks);
        return 1;
    }
    printf("midi_clock: %d checks passed\n", checks);
    return 0;
}
