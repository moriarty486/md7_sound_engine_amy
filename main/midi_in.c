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

#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/message_buffer.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "ble_midi.h"
#include "fw_version.h"
#include "md7_card_esp.h"
#include "md7_protocol.h"
#include "md7_relay.h"
#include "md7_sysex.h"
#include "md7_tunnel.h"
#include "midi_clock_esp.h"
#include "midi_in_parse.h"
#include "midi_out.h"
#include "patch_edits.h"
#include "patch_live.h"
#include "uart_slave_c.h"
#include "usb_midi_dev.h"

static const char *TAG = "MIDI_IN";

/* The longest BLE write: local MTU 185 (ble_midi_init) less 3 bytes of ATT
 * header. Longer packets are dropped. */
#define BLE_PKT_MAX   182
#define QUEUE_DEPTH   8
#define USB_READ_CHUNK 64

/* Queue items that are not MIDI input, alongside the MIDI_IN_SRC_* ones. */
#define ITEM_HOST_RSP     0x80   /* bytes: CMD_HOST_RSP from Board A */
#define ITEM_SYNC_CANCEL  0x81
#define ITEM_CARD_CHANGED 0x82   /* bytes: the path */
#define ITEM_HOST_PART    0x83   /* bytes: CMD_HOST_RSP_PART from Board A */
#define ITEM_RELAY        0x84   /* only wakes the task: see s_relay */

/* Screen pieces take a queue slot only while this many are free, so a burst
 * of them never pushes out a reply or a host's notes. */
#define PART_FREE_SLOTS   3
/* A screen notice that takes this long to leave means the host is slow to
 * read: send no screen notices for SCREEN_BACKOFF_MS. */
#define SCREEN_SLOW_MS    50
#define SCREEN_BACKOFF_MS 1000

_Static_assert(MD7_TUNNEL_MAX_BODY == MD7_HOST_BODY_MAX, "tunnel body size");
_Static_assert(MD7_HOST_BODY_MAX < BLE_PKT_MAX, "CMD_HOST_RSP fits an item");
_Static_assert(MD7_TUNNEL_LONG_MAX == MD7_HOST_LONG_BODY_MAX, "long body size");
_Static_assert(MD7_TUNNEL_PART_FIRST == MD7_HOST_PART_FIRST &&
               MD7_TUNNEL_PART_LAST == MD7_HOST_PART_LAST, "piece flags");
_Static_assert(MD7_TUNNEL_SRC_BLE == MIDI_IN_SRC_BLE, "BLE source");
_Static_assert(MD7_RELAY_MSG_MAX == MD7_SYSEX_MAX_MSG, "relayed message size");
_Static_assert(MD7_CMD_SCREEN_SUBSCRIBE == MD7_HOST_SCREEN_SUBSCRIBE &&
               MD7_NOTICE_SCREEN_STATE == MD7_HOST_SCREEN_STATE &&
               MD7_NOTICE_SCREEN_TILE == MD7_HOST_SCREEN_TILE, "screen commands");
_Static_assert(MD7_CAP_SCREEN_STATE == MD7_HOST_CAP_SCREEN_STATE &&
               MD7_CAP_SCREEN_TILES == MD7_HOST_CAP_SCREEN_TILES, "screen caps");

typedef struct {
    uint8_t source;   /* MIDI_IN_SRC_* or ITEM_*; a USB item only wakes the task */
    uint8_t len;
    uint8_t bytes[BLE_PKT_MAX];
} midi_in_item_t;

static QueueHandle_t s_queue;
static _Atomic uint32_t s_dropped;

/* Pieces from the Power In host. They have their own buffer because a burst
 * of them would fill s_queue and push out Board A's replies: it holds the
 * four messages an editor may have in flight, with room to spare. */
#define RELAY_BUFFER 4096
static EXT_RAM_BSS_ATTR uint8_t s_relay_store[RELAY_BUFFER];
static StaticMessageBuffer_t s_relay_struct;
static MessageBufferHandle_t s_relay;
static atomic_bool s_relay_woken;      /* an ITEM_RELAY is on its way */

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

static md7_sysex_session_t s_sysex_session[MIDI_IN_SRC_COUNT];
static md7_card_t s_card;
static EXT_RAM_BSS_ATTR patch_live_t s_live;   /* all zero = none under way */
static bool s_editor[MIDI_IN_SRC_COUNT];   /* said HELLO since boot: wants card notices */

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static md7_tunnel_t s_tunnel;                    /* requests for Board A */

/* A whole message to the Power In host, through Board A. Runs on this task
 * only, so messages never mix. */
static bool send_relay(const uint8_t *msg, size_t len)
{
    static uint8_t counter;
    static md7_relay_pace_t pace;
    uint8_t data[MD7_RELAY_DATA_MAX];
    size_t off = 0, n;
    while ((n = md7_relay_split(msg, len, &off, &counter, data)) > 0) {
        uint32_t us;
        while ((us = md7_relay_wait_us(&pace, esp_timer_get_time())) > 0) {
            vTaskDelay(pdMS_TO_TICKS((us + 999) / 1000));
        }
        if (uart_slave_c_send_relay(data, (uint8_t)n) != ESP_OK) return false;
        md7_relay_sent(&pace, esp_timer_get_time(), n);
    }
    return true;
}

static bool send_wired(uint8_t source, const uint8_t *msg, size_t len)
{
    return source == MIDI_IN_SRC_POWER_IN ? send_relay(msg, len)
                                          : usb_midi_dev_write_all(msg, len, 500);
}

static void send_sysex(void *ctx, uint8_t source, const uint8_t *msg,
                       size_t len)
{
    (void)ctx;
    static uint32_t screen_quiet_until;
    bool screen = len > MD7_SYSEX_HEADER_LEN &&
                  (msg[6] == MD7_NOTICE_SCREEN_STATE || msg[6] == MD7_NOTICE_SCREEN_TILE);
    if (screen) {
        /* The mirror is the first thing to give way on a slow host. */
        uint32_t start = now_ms();
        if ((int32_t)(screen_quiet_until - start) > 0) return;
        bool sent = send_wired(source, msg, len);
        if (!sent || now_ms() - start > SCREEN_SLOW_MS) {
            screen_quiet_until = now_ms() + SCREEN_BACKOFF_MS;
        }
        return;
    }
    if (source == MIDI_IN_SRC_BLE) {
        ble_midi_send_bytes(msg, len);
    } else if (!send_wired(source, msg, len)) {
        ESP_LOGW(TAG, "SysEx message of %u bytes not sent", (unsigned)len);
    }
}

static bool send_to_a(void *ctx, const uint8_t *data, size_t n)
{
    (void)ctx;
    return uart_slave_c_send_host_req(data, (uint8_t)n) == ESP_OK;
}

/* md7_sysex_device_t.forward; ctx is the source. */
static void forward_to_a(void *ctx, md7_sysex_session_t *s,
                         const uint8_t *body, size_t n)
{
    md7_tunnel_forward(&s_tunnel, (uint8_t)(uintptr_t)ctx, s, body, n,
                       now_ms());
}

void md7_host_sync(bool active)
{
    uart_slave_c_send_host_sync(active ? MD7_SYNC_ACTIVE : MD7_SYNC_ENDED);
}

/* A key on Board A cancelled the sync: end it, tell the host (SYNC_STATE 2).
 * Runs on this task. */
void md7_host_sync_cancelled(void)
{
    static uint8_t notice[MD7_SYSEX_MAX_MSG];
    int host = md7_card_cancel(&s_card);
    if (host >= 0) {
        send_sysex(NULL, (uint8_t)host, notice, md7_sync_state_notice(2, notice));
    }
}

static void handle_md7_sysex(uint8_t source, const uint8_t *msg, size_t len)
{
    static uint8_t reply_buf[MD7_SYSEX_MAX_MSG];
    const md7_sysex_device_t dev = {
        .ctx = (void *)(uintptr_t)source,
        .version_c = { FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH },
        .version_a = { s_tunnel.version_a[0], s_tunnel.version_a[1],
                       s_tunnel.version_a[2] },
        .version_b = { 0x7F, 0x7F, 0x7F },
        .capabilities = MD7_CAP_CARD_READ | MD7_CAP_CARD_WRITE | MD7_CAP_PATCH_EDITS |
                        MD7_CAP_PATCH_LIVE |
                        (s_tunnel.caps_a & (MD7_CAP_PARAMS | MD7_CAP_SCREEN_STATE |
                                            MD7_CAP_SCREEN_TILES | MD7_CAP_PAGES_2_3)),
        .card = &s_card,
        .live = &s_live,
        .play_edit = patch_edits_play,
        .host = source,
        .forward = forward_to_a,
    };
    md7_tunnel_heard(&s_tunnel, source, now_ms());
    size_t n = md7_sysex_handle(&s_sysex_session[source], &dev, msg, len, reply_buf);
    if (n && msg[6] == MD7_CMD_HELLO) s_editor[source] = true;
    /* After the work: a long HASH or reload must not count as silence. */
    md7_card_heard(&s_card, source, now_ms());
    if (n) send_sysex(NULL, source, reply_buf, n);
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
    /* Clock, Start, Continue, Stop: the sequencer's, not Board A's. Handled
     * here when this unit follows a host, and dropped here when it does not
     * (they used to cross the UART only to be dropped there, 48 or more a
     * second from a host that sends clock). */
    if (m->len == 1 && midi_clock_rt_in(source, m->bytes[0])) return;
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

static void drain_relay(void)
{
    static EXT_RAM_BSS_ATTR md7_relay_join_t join;
    static EXT_RAM_BSS_ATTR midi_parser_t parser;   /* all zero = reset */
    uint8_t data[MD7_RELAY_DATA_MAX];
    uint32_t bad = join.bad;
    size_t n;
    atomic_store(&s_relay_woken, false);     /* before looking, not after */
    while ((n = xMessageBufferReceive(s_relay, data, sizeof(data), 0)) > 0) {
        if (md7_relay_is_short(data, n)) {
            feed(&parser, MIDI_IN_SRC_POWER_IN, data, n);
            continue;
        }
        size_t len = md7_relay_join(&join, data, n);
        if (len && md7_sysex_is_ours(join.msg, len)) {
            handle_md7_sysex(MIDI_IN_SRC_POWER_IN, join.msg, len);
        }
    }
    if (join.bad != bad) {
        ESP_LOGW(TAG, "Power In: %u bad piece(s) so far", (unsigned)join.bad);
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
    TickType_t wait = pdMS_TO_TICKS(250);

    for (;;) {
        /* Wake without input too, to notice a syncing host that has gone
         * and Board A requests that timed out. */
        if (xQueueReceive(s_queue, &item, wait) != pdTRUE) {
            item.source = MIDI_IN_SRC_USB;
            item.len = 0;
        }

        if (item.source == ITEM_CARD_CHANGED) {
            static uint8_t notice[MD7_SYSEX_MAX_MSG];
            size_t n = md7_card_changed_notice((const char *)item.bytes, notice);
            for (uint8_t src = 0; src < MIDI_IN_SRC_COUNT; src++) {
                if (s_editor[src]) send_sysex(NULL, src, notice, n);
            }
        }

        if (item.source == ITEM_HOST_RSP && item.len) {
            md7_tunnel_from_a(&s_tunnel, item.bytes, item.len);
        } else if (item.source == ITEM_HOST_PART && item.len) {
            md7_tunnel_part_from_a(&s_tunnel, item.bytes, item.len);
        } else if (item.source == ITEM_SYNC_CANCEL && item.len) {
            md7_host_sync_cancelled();
        } else if (item.source == MIDI_IN_SRC_BLE && item.len) {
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

        drain_relay();       /* on every wake, for the same reason */

        midi_clock_poll();   /* a clock that stopped hands back to our own */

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

        uint32_t ms = md7_tunnel_poll(&s_tunnel, now_ms());
        wait = pdMS_TO_TICKS(ms < 250 ? ms : 250) + 1;
    }
}

esp_err_t midi_in_init(void)
{
    if (s_queue) return ESP_OK;
    static const md7_tunnel_io_t tunnel_io = {
        .to_a = send_to_a,
        .to_host = send_sysex,
    };
    md7_tunnel_init(&s_tunnel, &tunnel_io);
    s_queue = xQueueCreate(QUEUE_DEPTH, sizeof(midi_in_item_t));
    if (!s_queue) return ESP_ERR_NO_MEM;
    s_relay = xMessageBufferCreateStatic(sizeof(s_relay_store) - 1, s_relay_store,
                                         &s_relay_struct);
    /* 12288: the SysEx card commands (FatFs, and load_info.json's JSON parse
     * at the end of a sync) on top of the frame buffer
     * uart_slave_send_framed_response() puts on the stack. Card writes alone
     * have used 7032. */
    if (xTaskCreate(midi_in_task, "midi_in", 12288, NULL, 5, NULL) != pdPASS) {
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

void midi_in_host_rsp(const uint8_t *data, size_t len)
{
    if (!s_queue || !data || len == 0 || len > 1 + MD7_HOST_BODY_MAX) return;
    midi_in_item_t item = { .source = ITEM_HOST_RSP, .len = (uint8_t)len };
    memcpy(item.bytes, data, len);
    xQueueSend(s_queue, &item, 0);   /* full: the host gets NAK busy */
}

void midi_in_host_part(const uint8_t *data, size_t len)
{
    if (!s_queue || !data || len == 0 || len > 1 + MD7_HOST_BODY_MAX) return;
    /* Dropped when the queue is busy: the piece counter tells the tunnel,
     * which drops the notice, and the host asks for the screen again. */
    if (uxQueueSpacesAvailable(s_queue) < PART_FREE_SLOTS) return;
    midi_in_item_t item = { .source = ITEM_HOST_PART, .len = (uint8_t)len };
    memcpy(item.bytes, data, len);
    xQueueSend(s_queue, &item, 0);
}

void midi_in_relay_part(const uint8_t *data, size_t len)
{
    if (!s_queue || !data || len == 0 || len > MD7_RELAY_DATA_MAX) return;
    /* Full: the counter shows the gap, that message is dropped, and the host
     * resends it. */
    xMessageBufferSend(s_relay, data, len, 0);
    if (atomic_exchange(&s_relay_woken, true)) return;
    static const midi_in_item_t wake = { .source = ITEM_RELAY, .len = 0 };
    xQueueSend(s_queue, &wake, 0);   /* full: the task is awake anyway */
}

void midi_in_sync_cancel(void)
{
    if (!s_queue) return;
    static const midi_in_item_t item = { .source = ITEM_SYNC_CANCEL, .len = 1 };
    xQueueSend(s_queue, &item, 0);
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

