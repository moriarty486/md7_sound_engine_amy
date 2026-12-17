/*
 * midi_clock_esp.c — see midi_clock_esp.h
 *
 * Time-critical parts, and why they are cheap:
 *  - In: a clock byte goes from the MIDI input task straight into AMY's
 *    sequencer. It does not go over the UART to Board A and back; Board A
 *    sees the result as beat pulses, as it always has. The lock is held for
 *    a few comparisons.
 *  - Out: the sequencer hook only decides what to send and puts it in a
 *    queue; a task writes it to USB/BLE, so a slow host or a busy radio can
 *    never stall the sequencer timer.
 */
#include "midi_clock_esp.h"

#include <stdatomic.h>

#include "amy/amy.h"
#include "amy/sequencer.h"
#include "amy_bridge.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "md7_protocol.h"
#include "midi_clock.h"
#include "midi_out.h"
#include "esp_timer.h"
#include "uart_slave_c.h"

static const char *TAG = "MIDI_CLK";

_Static_assert((int)MC_INTERNAL == MD7_CLOCK_INTERNAL &&
               (int)MC_SEND == MD7_CLOCK_SEND &&
               (int)MC_EXTERNAL == MD7_CLOCK_EXTERNAL, "clock modes");
_Static_assert((int)MC_OFF == MD7_CLOCK_STATE_OFF &&
               (int)MC_WAIT == MD7_CLOCK_STATE_WAIT &&
               (int)MC_LOCKED == MD7_CLOCK_STATE_LOCKED &&
               (int)MC_LOST == MD7_CLOCK_STATE_LOST, "clock states");

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static mc_t s_mc;                        /* guarded by s_mux */
static atomic_bool s_sending;            /* mode == MC_SEND, for the hook */
static atomic_bool s_following;          /* mode == MC_EXTERNAL */
static atomic_bool s_locked;
static QueueHandle_t s_out_q;
static atomic_uint s_out_dropped;

static uint32_t now_us(void) { return (uint32_t)esp_timer_get_time(); }

static void publish(void)    /* call with s_mux held */
{
    atomic_store(&s_sending, s_mc.mode == MC_SEND);
    atomic_store(&s_following, s_mc.mode == MC_EXTERNAL);
    atomic_store(&s_locked, s_mc.mode == MC_EXTERNAL && s_mc.state == MC_LOCKED);
}

static void queue_out(uint8_t byte)
{
    if (!byte || !s_out_q) return;
    if (xQueueSend(s_out_q, &byte, 0) != pdTRUE) atomic_fetch_add(&s_out_dropped, 1);
}

static void out_task(void *arg)
{
    (void)arg;
    uint8_t b;
    uint32_t dropped_seen = 0;
    for (;;) {
        if (xQueueReceive(s_out_q, &b, pdMS_TO_TICKS(1000)) == pdTRUE) {
            midi_out_realtime(b);
        }
        uint32_t d = atomic_load(&s_out_dropped);
        if (d != dropped_seen) {
            ESP_LOGW(TAG, "dropped %u clock byte(s): queue full",
                     (unsigned)(d - dropped_seen));
            dropped_seen = d;
        }
    }
}

esp_err_t midi_clock_init(void)
{
    if (s_out_q) return ESP_OK;
    mc_init(&s_mc);
    s_out_q = xQueueCreate(32, sizeof(uint8_t));
    if (!s_out_q) return ESP_ERR_NO_MEM;
    if (xTaskCreate(out_task, "midi_clk", 3072, NULL, 6, NULL) != pdPASS) {
        vQueueDelete(s_out_q);
        s_out_q = NULL;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

/* What a result asks for, outside the lock. `source` is for forwarding. */
static void act(const mc_res_t *r, uint8_t source)
{
    if (r->out) queue_out(r->out);
    if (r->acts & MC_ACT_FORWARD) {
        /* Before the rewind: Board A must know Start before the first pulse. */
        uart_slave_c_send_midi_in(source, &r->forward, 1);
    }
    if (r->acts & MC_ACT_REWIND) {
        /* The next clock is step 0: AMY adds one to its count before it uses
         * it, so start one behind. */
        amy_global.sequencer_tick_count = UINT32_MAX;
        amy_bridge_beat_rewind();
    }
    if (r->acts & MC_ACT_INTERNAL) sequencer_external_clock_disable();
    if (r->acts & MC_ACT_TEMPO) amy_bridge_set_bpm(r->bpm);
    if (r->acts & MC_ACT_TICK) sequencer_midi_clock_tick();
    if (r->acts & MC_ACT_STATE) {
        uart_slave_c_send_clock_state(r->state, r->bpm);
        ESP_LOGI(TAG, "external clock state %u, %u BPM", (unsigned)r->state,
                 (unsigned)r->bpm);
    }
}

void midi_clock_set_mode(uint8_t mode)
{
    mc_res_t r;
    taskENTER_CRITICAL(&s_mux);
    r = mc_set_mode(&s_mc, mode);
    publish();
    taskEXIT_CRITICAL(&s_mux);
    act(&r, MIDI_IN_SRC_USB);
    /* Board A hears the state only when it changed (mc_set_mode says so). */
}

void midi_clock_transport(uint8_t action, uint8_t align)
{
    uint8_t out;
    taskENTER_CRITICAL(&s_mux);
    out = mc_out_transport(&s_mc, action, align);
    taskEXIT_CRITICAL(&s_mux);
    queue_out(out);
}

bool midi_clock_rt_in(uint8_t source, uint8_t byte)
{
    if (byte != 0xF8 && byte != 0xFA && byte != 0xFB && byte != 0xFC) return false;
    mc_res_t r;
    uint32_t t = now_us();
    taskENTER_CRITICAL(&s_mux);
    r = mc_rt_in(&s_mc, byte, t);
    publish();
    taskEXIT_CRITICAL(&s_mux);
    act(&r, source);
    return true;   /* handled: never forwarded as it was */
}

void midi_clock_poll(void)
{
    if (!atomic_load(&s_following)) return;
    mc_res_t r;
    uint32_t t = now_us();
    taskENTER_CRITICAL(&s_mux);
    r = mc_poll(&s_mc, t);
    publish();
    taskEXIT_CRITICAL(&s_mux);
    if (r.acts) {
        ESP_LOGW(TAG, "external clock lost, own clock at %u BPM", (unsigned)r.bpm);
    }
    act(&r, MIDI_IN_SRC_USB);
}

void midi_clock_on_tick(uint32_t tick_count)
{
    if (!atomic_load(&s_sending)) return;
    uint8_t out[2];
    uint8_t n;
    taskENTER_CRITICAL(&s_mux);
    n = mc_out_tick(&s_mc, tick_count, out);
    taskEXIT_CRITICAL(&s_mux);
    for (uint8_t i = 0; i < n; i++) queue_out(out[i]);
}

bool midi_clock_following(void) { return atomic_load(&s_following); }
bool midi_clock_locked(void)    { return atomic_load(&s_locked); }
