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
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "ble_midi.h"
#include "fw_version.h"
#include "md7_card_esp.h"
#include "md7_protocol.h"
#include "md7_sysex.h"
#include "midi_in_parse.h"
#include "midi_out.h"
#include "uart_slave_c.h"
#include "usb_midi_dev.h"

static const char *TAG = "MIDI_IN";

/* The longest BLE write: local MTU 185 (ble_midi_init) less 3 bytes of ATT
 * header. Longer packets are dropped. */
#define BLE_PKT_MAX   182
#define QUEUE_DEPTH   8
#define USB_READ_CHUNK 64

/* Queue items that are not MIDI input. */
#define ITEM_CARD_CHANGED 0x80   /* bytes: the path */
#define ITEM_SYNC_CANCEL  0x81

typedef struct {
    uint8_t source;   /* MIDI_IN_SRC_* or ITEM_*; a USB item only wakes the task */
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

static md7_sysex_session_t s_sysex_session[2];   /* per MIDI_IN_SRC_* */
static md7_card_t s_card;
static bool s_editor[2];   /* said HELLO since boot: wants card notices */

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void send_sysex(uint8_t source, const uint8_t *msg, size_t n)
{
    if (source == MIDI_IN_SRC_USB) {
        if (!usb_midi_dev_write_all(msg, n, 500)) {
            ESP_LOGW(TAG, "SysEx message of %u bytes not sent", (unsigned)n);
        }
    } else {
        ble_midi_send_bytes(msg, n);
    }
}

static void handle_md7_sysex(uint8_t source, const uint8_t *msg, size_t len)
{
    static uint8_t reply_buf[MD7_SYSEX_MAX_MSG];
    uint8_t host = source ? 1 : 0;
    const md7_sysex_device_t dev = {
        .version_c = { FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH },
        .version_a = { 0x7F, 0x7F, 0x7F },   /* the tunnel to A comes in F3 */
        .version_b = { 0x7F, 0x7F, 0x7F },
        .capabilities = MD7_CAP_CARD_READ | MD7_CAP_CARD_WRITE,
        .card = &s_card,
        .host = host,
    };
    size_t n = md7_sysex_handle(&s_sysex_session[host], &dev, msg, len, reply_buf);
    if (n && msg[6] == MD7_CMD_HELLO) s_editor[host] = true;
    /* After the work: a long HASH or reload must not count as silence. */
    md7_card_heard(&s_card, host, now_ms());
    if (n) send_sysex(source, reply_buf, n);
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
    md7_card_init(&s_card, &md7_card_esp_ops);

    for (;;) {
        /* Wake without input too, to notice a syncing host that has gone. */
        if (xQueueReceive(s_queue, &item, pdMS_TO_TICKS(250)) != pdTRUE) {
            item.source = MIDI_IN_SRC_USB;
            item.len = 0;
        }

        static uint8_t notice[MD7_SYSEX_MAX_MSG];
        if (item.source == ITEM_CARD_CHANGED) {
            size_t n = md7_card_changed_notice((const char *)item.bytes, notice);
            for (uint8_t src = 0; src < 2; src++) {
                if (s_editor[src]) send_sysex(src, notice, n);
            }
        } else if (item.source == ITEM_SYNC_CANCEL) {
            int host = md7_card_cancel(&s_card);
            if (host >= 0) {
                send_sysex((uint8_t)host, notice, md7_sync_state_notice(2, notice));
            }
        }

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

        /* Only after the input is drained: its PINGs may be queued. */
        int gone = md7_card_tick(&s_card, now_ms());
        if (gone >= 0) {
            md7_sysex_session_reset(&s_sysex_session[gone]);
            ESP_LOGW(TAG, "sync ended: the host went quiet");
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
    /* 8192: the SysEx card commands (FatFs, and load_info.json's JSON parse
     * at the end of a sync) on top of the frame buffer
     * uart_slave_send_framed_response() puts on the stack. */
    if (xTaskCreate(midi_in_task, "midi_in", 8192, NULL, 5, NULL) != pdPASS) {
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

void midi_in_card_changed(const char *path)
{
    if (!s_queue || !path) return;
    midi_in_item_t item = { .source = ITEM_CARD_CHANGED };
    strlcpy((char *)item.bytes, path, sizeof(item.bytes));
    xQueueSend(s_queue, &item, 0);   /* full: the editor misses one notice */
}

void midi_in_sync_cancel(void)
{
    if (!s_queue) return;
    static const midi_in_item_t item = { .source = ITEM_SYNC_CANCEL };
    xQueueSend(s_queue, &item, pdMS_TO_TICKS(100));
}
