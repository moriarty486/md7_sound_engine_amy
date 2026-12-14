/*
 * midi_in.c — see midi_in.h.
 *
 * One task does all the work, so the USB and Bluetooth tasks only copy or
 * signal and return. USB input is left in TinyUSB's FIFO until the task
 * reads it, which also gives the host flow control; BLE has none, so its
 * packets are copied into the queue and dropped when the queue is full.
 */
#include "midi_in.h"

#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "ble_midi.h"
#include "fw_version.h"
#include "md7_protocol.h"
#include "md7_sysex.h"
#include "midi_in_parse.h"
#include "sd_card_bridge.h"
#include "midi_out.h"
#include "uart_slave_c.h"
#include "usb_midi_dev.h"

static const char *TAG = "MIDI_IN";

/* The longest BLE write: local MTU 185 (ble_midi_init) less 3 bytes of ATT
 * header. Longer packets are dropped. */
#define BLE_PKT_MAX   182
#define QUEUE_DEPTH   8
#define USB_READ_CHUNK 64

typedef struct {
    uint8_t source;   /* MIDI_IN_SRC_*; a USB item only wakes the task */
    uint8_t len;
    uint8_t bytes[BLE_PKT_MAX];
} midi_in_item_t;

static QueueHandle_t s_queue;
static _Atomic uint32_t s_dropped;

/* Device ID for SysEx addressed to this unit: MIDI channel - 1 (0..15), the
 * usual convention. Device Inquiry to 7F (everyone) is answered as well. */
static uint8_t device_id(void)
{
    midi_out_status_t st;
    midi_out_get_status(&st);
    return (uint8_t)((st.channel >= 1 && st.channel <= 16) ? st.channel - 1 : 0);
}

static void reply(uint8_t source, const uint8_t *msg, size_t len)
{
    if (source == MIDI_IN_SRC_USB) usb_midi_dev_write_bytes(msg, len);
    else                           ble_midi_send_bytes(msg, len);
}

/* ── MD-7 SysEx protocol (md7_sysex.h) ──────────────────────────────── */

/* F1 spike: SPIKE_SINK with MD7_SINK_TO_SD writes here, then deletes it. */
#define SPIKE_FILE "/sdcard/SPIKE.TMP"
static FILE *s_spike_file;

static uint8_t spike_sink_sd(void *ctx, uint32_t offset, const uint8_t *data,
                             size_t n, bool last)
{
    (void)ctx;
    if (!sd_card_is_mounted()) return MD7_ERR_NO_CARD;
    if (offset == 0) {
        if (s_spike_file) fclose(s_spike_file);
        s_spike_file = fopen(SPIKE_FILE, "wb");
    }
    if (!s_spike_file) return MD7_ERR_IO;
    bool ok = fwrite(data, 1, n, s_spike_file) == n;
    if (last || !ok) {
        fclose(s_spike_file);
        s_spike_file = NULL;
        remove(SPIKE_FILE);
    }
    return ok ? MD7_OK : MD7_ERR_IO;
}

static md7_sysex_session_t s_sysex_session[2];   /* per MIDI_IN_SRC_* */

static void handle_md7_sysex(uint8_t source, const uint8_t *msg, size_t len)
{
    static uint8_t reply_buf[MD7_SYSEX_MAX_MSG];
    const md7_sysex_device_t dev = {
        .version_c = { FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH },
        .version_a = { 0x7F, 0x7F, 0x7F },   /* the tunnel to A comes in F3 */
        .version_b = { 0x7F, 0x7F, 0x7F },
        .capabilities = 0,                   /* F1: no spec commands yet */
        .sink_sd = spike_sink_sd,
    };
    size_t n = md7_sysex_handle(&s_sysex_session[source ? 1 : 0], &dev, msg,
                                len, reply_buf);
    if (!n) return;
    if (source == MIDI_IN_SRC_USB) {
        if (!usb_midi_dev_write_all(reply_buf, n, 500)) {
            ESP_LOGW(TAG, "SysEx reply of %u bytes not sent", (unsigned)n);
        }
    } else {
        ble_midi_send_bytes(reply_buf, n);
    }
}

static void handle(uint8_t source, const midi_msg_t *m)
{
    if (m->kind == MIDI_MSG_SYSEX) {
        if (md7_sysex_is_ours(m->bytes, m->len)) {
            handle_md7_sysex(source, m->bytes, m->len);
            return;
        }
        uint8_t id = device_id();
        if (midi_is_device_inquiry(m->bytes, m->len, id)) {
            uint8_t out[MIDI_IDENTITY_REPLY_LEN];
            size_t n = midi_identity_reply(id, FW_VERSION_MAJOR,
                                           FW_VERSION_MINOR,
                                           FW_VERSION_PATCH, out);
            reply(source, out, n);
            ESP_LOGI(TAG, "Device Inquiry from %s answered",
                     source == MIDI_IN_SRC_USB ? "USB" : "BLE");
        }
        return;   /* other SysEx: nothing on Board C uses it yet */
    }
    if (m->len == 1 && m->bytes[0] == 0xFE) return;   /* Active Sensing */
    uart_slave_c_send_midi_in(source, m->bytes, m->len);
}

static void feed(midi_parser_t *p, uint8_t source, const uint8_t *bytes,
                 size_t len)
{
    for (size_t i = 0; i < len; i++) {
        midi_msg_t m;
        if (midi_parser_feed(p, bytes[i], &m)) handle(source, &m);
    }
}

static void midi_in_task(void *arg)
{
    (void)arg;
    /* One parser per transport: running status and SysEx are per stream. */
    static midi_parser_t usb_parser, ble_parser;
    static midi_in_item_t item;
    midi_parser_reset(&usb_parser);
    midi_parser_reset(&ble_parser);
    uint32_t dropped_seen = 0;

    for (;;) {
        if (xQueueReceive(s_queue, &item, portMAX_DELAY) != pdTRUE) continue;

        if (item.source == MIDI_IN_SRC_BLE && item.len) {
            uint8_t raw[BLE_PKT_MAX];
            size_t n = ble_midi_unpack(item.bytes, item.len, raw, sizeof(raw));
            feed(&ble_parser, MIDI_IN_SRC_BLE, raw, n);
        }
        /* Drain USB on every wake: a USB wake-up dropped from a full queue
         * is then never lost, since the queue was not empty. */
        uint8_t buf[USB_READ_CHUNK];
        size_t n;
        while ((n = usb_midi_dev_read(buf, sizeof(buf))) > 0) {
            feed(&usb_parser, MIDI_IN_SRC_USB, buf, n);
        }

        uint32_t dropped = atomic_load(&s_dropped);
        if (dropped != dropped_seen) {
            ESP_LOGW(TAG, "dropped %u BLE packet(s): queue full or too long",
                     (unsigned)(dropped - dropped_seen));
            dropped_seen = dropped;
        }
    }
}

esp_err_t midi_in_init(void)
{
    if (s_queue) return ESP_OK;
    s_queue = xQueueCreate(QUEUE_DEPTH, sizeof(midi_in_item_t));
    if (!s_queue) return ESP_ERR_NO_MEM;
    /* 6144: SD writes for the SysEx spike (FATFS) on top of the frame
     * buffer uart_slave_send_framed_response() puts on the stack. */
    if (xTaskCreate(midi_in_task, "midi_in", 6144, NULL, 5, NULL) != pdPASS) {
        vQueueDelete(s_queue);
        s_queue = NULL;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void midi_in_notify_usb(void)
{
    if (!s_queue) return;
    static const midi_in_item_t wake = { .source = MIDI_IN_SRC_USB, .len = 0 };
    xQueueSend(s_queue, &wake, 0);   /* full: the task is awake anyway */
}

void midi_in_ble_packet(const uint8_t *pkt, size_t len)
{
    if (!s_queue || !pkt || len == 0) return;
    if (len > BLE_PKT_MAX) {
        atomic_fetch_add(&s_dropped, 1);
        return;
    }
    midi_in_item_t item = { .source = MIDI_IN_SRC_BLE, .len = (uint8_t)len };
    memcpy(item.bytes, pkt, len);
    if (xQueueSend(s_queue, &item, 0) != pdTRUE) {
        atomic_fetch_add(&s_dropped, 1);
    }
}
