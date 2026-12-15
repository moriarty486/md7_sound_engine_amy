/*
 * usb_midi_dev.c — USB MIDI (class compliant) + HID mouse, one composite device
 *
 * Why composite: the MIDI/USB page sends note on/off and CC out as MIDI, and
 * maps M0/M1 onto mouse wheel / pointer motion so the knobs act as a scroll
 * wheel or trackpad for a PC. Both have to exist on the same cable, so the
 * configuration descriptor carries an Audio/MIDI function and a HID function.
 *
 * The OTG peripheral is shared with usb_audio_host (host mode) — only one of
 * the two may be installed, which is why the role is chosen at boot.
 */
#include "usb_midi_dev.h"
#include "midi_in.h"

#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "class/hid/hid_device.h"
#include "hid_mouse_desc.h"
#include "class/midi/midi_device.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "tinyusb.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/stream_buffer.h"
#include "device/usbd_pvt.h"
#include "tinyusb_default_config.h"

static const char *TAG = "USB_MIDI_DEV";

static atomic_bool s_installed;
static atomic_bool s_mounted;

/* Received MIDI bytes, moved out of TinyUSB's FIFO by its own task.
 *
 * TinyUSB clears an OUT endpoint's busy flag before its MIDI driver copies
 * the finished packet out of the endpoint buffer (usbd.c, XFER_COMPLETE).
 * Reading the FIFO from another task re-arms the endpoint, and on the other
 * core that can land in that gap: the next packet overwrites the buffer and
 * a few event packets are lost. Seen as 3 to 5 missing packets in about one
 * 460-byte SysEx in 2000 (F1). So only TinyUSB's task reads its FIFO. */
#define RX_STREAM_SIZE 4096
static StreamBufferHandle_t s_rx;
static atomic_bool s_rx_stalled;   /* left bytes in TinyUSB's FIFO */

/* Runs in TinyUSB's task. Moves what fits; the rest waits in TinyUSB's FIFO,
 * which NAKs the host until there is room. */
static void rx_drain(void *arg)
{
    (void)arg;
    if (!s_rx) return;
    uint8_t buf[64];
    for (;;) {
        size_t room = xStreamBufferSpacesAvailable(s_rx);
        if (room < sizeof(buf)) {
            atomic_store(&s_rx_stalled, tud_midi_available() > 0);
            break;
        }
        uint32_t n = tud_midi_stream_read(buf, sizeof(buf));
        if (n == 0) {
            /* Empty, or tud_midi_stream_read() consumed a reserved packet
             * and stopped: go on while there is more. */
            if (!tud_midi_available()) break;
            continue;
        }
        xStreamBufferSend(s_rx, buf, n, 0);
    }
}

/* ── Descriptors ───────────────────────────────── */
enum {
    ITF_NUM_MIDI = 0,
    ITF_NUM_MIDI_STREAMING,
    ITF_NUM_HID,
    ITF_NUM_TOTAL,
};

#define EPNUM_MIDI_OUT 0x01
#define EPNUM_MIDI_IN  0x81
#define EPNUM_HID_IN   0x82

#define MIDI_EP_SIZE   64
#define HID_EP_SIZE    8
#define HID_INTERVAL   5    /* ms */

static const uint8_t s_config_desc[] = {
    /* bmAttributes 0x80 = bus powered, 250 x 2 mA requested. */
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0,
                          TUD_CONFIG_DESC_LEN + TUD_MIDI_DESC_LEN +
                              TUD_HID_DESC_LEN,
                          0x80, 250),
    TUD_MIDI_DESCRIPTOR(ITF_NUM_MIDI, 0, EPNUM_MIDI_OUT, EPNUM_MIDI_IN,
                        MIDI_EP_SIZE),
    TUD_HID_DESCRIPTOR(ITF_NUM_HID, 0, false, sizeof(hid_mouse_report_desc),
                       EPNUM_HID_IN, HID_EP_SIZE, HID_INTERVAL),
};

static const tusb_desc_device_t s_device_desc = {
    .bLength = sizeof(s_device_desc),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    /* Multi-interface function: the class lives on the interfaces, so the
     * device itself reports the IAD convention. */
    .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = 0x303A,
    .idProduct = 0x4D37,   /* "M7" */
    .bcdDevice = 0x0100,
    .iManufacturer = 0x01,
    .iProduct = 0x02,
    .iSerialNumber = 0x03,
    .bNumConfigurations = 0x01,
};

/* "MD7-" + the factory base MAC in hex, filled in by usb_midi_dev_start()
 * so two units on one host get different serials (hosts and DAWs tell
 * same-named ports apart by it). */
static char s_serial[sizeof("MD7-") + 12];

static const char *s_string_desc[] = {
    (char[]){ 0x09, 0x04 },   /* 0: language = English (US) */
    "MD-7",                   /* 1: manufacturer */
    "MD-7 MIDI + HID",        /* 2: product */
    s_serial,                 /* 3: serial */
};

static void fill_serial(void)
{
    uint8_t mac[6];
    if (esp_efuse_mac_get_default(mac) != ESP_OK) {
        strcpy(s_serial, "MD7-0001");   /* the old fixed serial */
        return;
    }
    snprintf(s_serial, sizeof(s_serial), "MD7-%02X%02X%02X%02X%02X%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

/* ── TinyUSB HID callbacks ─────────────────────── */
uint8_t const *tud_hid_descriptor_report_cb(uint8_t instance)
{
    (void)instance;
    return hid_mouse_report_desc;
}

uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t report_id,
                               hid_report_type_t report_type, uint8_t *buffer,
                               uint16_t reqlen)
{
    (void)instance; (void)report_id; (void)report_type;
    (void)buffer; (void)reqlen;
    return 0;
}

void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id,
                           hid_report_type_t report_type,
                           uint8_t const *buffer, uint16_t bufsize)
{
    (void)instance; (void)report_id; (void)report_type;
    (void)buffer; (void)bufsize;
}

/* ── Device events ─────────────────────────────── */
static void device_event_cb(tinyusb_event_t *event, void *arg)
{
    (void)arg;
    switch (event->id) {
    case TINYUSB_EVENT_ATTACHED:
        atomic_store(&s_mounted, true);
        ESP_LOGI(TAG, "USB host configured the device");
        break;
    case TINYUSB_EVENT_DETACHED:
        atomic_store(&s_mounted, false);
        ESP_LOGI(TAG, "USB host released the device");
        break;
    default:
        break;
    }
}

/* ── API ───────────────────────────────────────── */
esp_err_t usb_midi_dev_start(void)
{
    if (atomic_load(&s_installed)) return ESP_OK;

    fill_serial();

    tinyusb_config_t cfg = TINYUSB_DEFAULT_CONFIG(device_event_cb);
    cfg.descriptor.device = &s_device_desc;
    cfg.descriptor.string = s_string_desc;
    cfg.descriptor.string_count =
        (int)(sizeof(s_string_desc) / sizeof(s_string_desc[0]));
    cfg.descriptor.full_speed_config = s_config_desc;

    if (!s_rx) s_rx = xStreamBufferCreate(RX_STREAM_SIZE, 1);
    if (!s_rx) return ESP_ERR_NO_MEM;

    esp_err_t err = tinyusb_driver_install(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "tinyusb install failed: %s", esp_err_to_name(err));
        return err;
    }
    atomic_store(&s_installed, true);
    ESP_LOGI(TAG, "USB MIDI + HID device up (VID 0x303A PID 0x4D37)");
    return ESP_OK;
}

esp_err_t usb_midi_dev_stop(void)
{
    if (!atomic_load(&s_installed)) return ESP_OK;
    esp_err_t err = tinyusb_driver_uninstall();
    if (err == ESP_OK) {
        atomic_store(&s_installed, false);
        atomic_store(&s_mounted, false);
    }
    return err;
}

bool usb_midi_dev_is_installed(void) { return atomic_load(&s_installed); }
bool usb_midi_dev_is_mounted(void)   { return atomic_load(&s_mounted); }

void usb_midi_dev_write(const uint8_t *packets, size_t len)
{
    if (!atomic_load(&s_installed) || !tud_midi_mounted()) return;
    /* Whole 4-byte event packets. (tud_midi_stream_write() takes raw MIDI
     * bytes, so it sent each packet's CIN byte as a stray byte of its own.)
     * Stop at the first packet the FIFO cannot take. */
    for (size_t off = 0; off + 4 <= len; off += 4) {
        if (!tud_midi_packet_write(packets + off)) break;
    }
}

void usb_midi_dev_write_bytes(const uint8_t *msg, size_t len)
{
    if (!atomic_load(&s_installed) || !tud_midi_mounted() || !msg) return;
    tud_midi_stream_write(0, msg, (uint32_t)len);
}

bool usb_midi_dev_write_all(const uint8_t *msg, size_t len, uint32_t timeout_ms)
{
    if (!atomic_load(&s_installed) || !tud_midi_mounted() || !msg) return false;
    /* The TX FIFO holds 16 event packets; wait for the host to take them.
     * TinyUSB keeps its place inside a SysEx between calls. */
    TickType_t start = xTaskGetTickCount();
    size_t off = 0;
    while (off < len) {
        off += tud_midi_stream_write(0, msg + off, (uint32_t)(len - off));
        if (off == len) break;
        if (!tud_midi_mounted() ||
            (xTaskGetTickCount() - start) > pdMS_TO_TICKS(timeout_ms)) {
            return false;
        }
        vTaskDelay(1);
    }
    return true;
}

size_t usb_midi_dev_read(uint8_t *buf, size_t cap)
{
    if (!atomic_load(&s_installed) || !tud_midi_mounted() || !buf || !cap) {
        return 0;
    }
    size_t n = xStreamBufferReceive(s_rx, buf, cap, 0);
    if (atomic_load(&s_rx_stalled) &&
        xStreamBufferSpacesAvailable(s_rx) >= RX_STREAM_SIZE / 2) {
        atomic_store(&s_rx_stalled, false);
        usbd_defer_func(rx_drain, NULL, false);
    }
    return n;
}

/* TinyUSB calls this (from its own task) when the host has sent MIDI. */
void tud_midi_rx_cb(uint8_t itf)
{
    (void)itf;
    rx_drain(NULL);
    midi_in_notify_usb();
}

bool usb_midi_dev_hid_report(uint8_t buttons, int8_t x, int8_t y,
                             int8_t wheel, int8_t pan)
{
    if (!atomic_load(&s_installed) || !tud_hid_ready()) return false;
    uint8_t report[5] = { buttons, (uint8_t)x, (uint8_t)y,
                          (uint8_t)wheel, (uint8_t)pan };
    return tud_hid_report(0, report, sizeof(report));
}
