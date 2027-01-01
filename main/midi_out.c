/*
 * midi_out.c — MIDI / HID output fan-out and its persisted configuration
 *
 * Notes and CC go out over every enabled transport; the note path in the sound
 * engine calls the two note functions, which also mirror a CC so a host sees
 * note activity as a continuous controller as well (MIDI_OUT_CC_MIRROR).
 *
 * The USB half needs the OTG, which the USB-audio host also owns; the role is
 * therefore chosen at boot and changing it reboots the board. That is the same
 * approach usb_audio_host_set_enabled() already takes for the USB role.
 */
#include "midi_out.h"

#include <stdatomic.h>
#include <string.h>

#include "ble_midi.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/usb_serial_jtag_ll.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "uart_slave_c.h"
#include "usb_audio_host.h"
#include "usb_midi_dev.h"
#include "usb_update_mode.h"

static const char *TAG = "MIDI_OUT";

#define NVS_NS      "md7_midi"
#define KEY_BLE     "ble"
#define KEY_USB     "usb"
#define KEY_CH      "ch"

static atomic_bool s_ble_on;
static atomic_bool s_usb_on;
static atomic_bool s_ready;        /* set once midi_out_init() loaded the role */
static atomic_uint s_channel;      /* 1..16, 0 = unset */
static atomic_uint s_notes_sent;

/* Only one transport at a time: USB owns the OTG, so it wins if a stale
 * configuration ever asks for both. */
static void resolve_exclusive(uint8_t *ble, uint8_t *usb)
{
    if (*ble && *usb) {
        ESP_LOGW(TAG, "both transports requested — keeping USB, dropping BLE");
        *ble = 0;
    }
}

static uint8_t nvs_get_u8_or(nvs_handle_t h, const char *key, uint8_t fallback)
{
    uint8_t v = fallback;
    if (nvs_get_u8(h, key, &v) != ESP_OK) v = fallback;
    return v;
}

bool midi_out_usb_requested(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
    uint8_t usb = nvs_get_u8_or(h, KEY_USB, 0);
    nvs_close(h);
    return usb != 0;
}

static uint8_t load_channel(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return 1;
    uint8_t ch = nvs_get_u8_or(h, KEY_CH, 1);
    nvs_close(h);
    return (ch >= 1 && ch <= 16) ? ch : 1;
}

bool midi_out_usb_role_clear(void)
{
    bool was = atomic_load(&s_ready)
        ? atomic_exchange(&s_usb_on, false)
        : midi_out_usb_requested();
    if (!was) return false;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, KEY_USB, 0);
        nvs_commit(h);
        nvs_close(h);
    }
    ESP_LOGW(TAG, "USB-MIDI device role cleared for the USB-audio host");
    return true;
}

esp_err_t midi_out_init(void)
{
    nvs_handle_t h;
    uint8_t ble = 0, usb = 0;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        ble = nvs_get_u8_or(h, KEY_BLE, 0);
        usb = nvs_get_u8_or(h, KEY_USB, 0);
        nvs_close(h);
    }
    resolve_exclusive(&ble, &usb);
    atomic_store(&s_ble_on, ble != 0);
    atomic_store(&s_usb_on, usb != 0);
    atomic_store(&s_channel, load_channel());

    esp_err_t err = ble_midi_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "BLE MIDI unavailable: %s", esp_err_to_name(err));
    } else {
        ble_midi_set_enabled(atomic_load(&s_ble_on));
        ble_hid_set_enabled(atomic_load(&s_ble_on));
    }

    if (atomic_load(&s_usb_on) && !usb_update_mode_active()) {
        err = usb_midi_dev_start();
        if (err != ESP_OK) ESP_LOGW(TAG, "USB MIDI device failed");
    }

    atomic_store(&s_ready, true);
    ESP_LOGI(TAG, "ready: ble=%d usb=%d ch=%u",
             atomic_load(&s_ble_on), atomic_load(&s_usb_on),
             atomic_load(&s_channel));
    return ESP_OK;
}

esp_err_t midi_out_set_enabled(bool ble, bool usb)
{
    uint8_t ble_b = ble ? 1 : 0, usb_b = usb ? 1 : 0;
    resolve_exclusive(&ble_b, &usb_b);
    ble = ble_b != 0;
    usb = usb_b != 0;
    bool usb_was = atomic_load(&s_usb_on);

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u8(h, KEY_BLE, ble ? 1 : 0);
    if (err == ESP_OK) err = nvs_set_u8(h, KEY_USB, usb ? 1 : 0);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) return err;

    atomic_store(&s_ble_on, ble);

    if (usb == usb_was) {
        /* Same USB role: the BLE transports can be re-aimed live. */
        ble_midi_set_enabled(ble);
        ble_hid_set_enabled(ble);
        return ESP_OK;
    }

    /* Leaving or entering device mode re-initialises the OTG: the audio host
     * must not claim it as a host on the next boot, then the board restarts
     * into the new role. */
    ESP_LOGW(TAG, "USB role change (usb=%d) saved; rebooting", (int)usb);
    usb_audio_host_set_enabled(false);   /* persists; reboots if it was on */
    if (!usb) {
        /* The internal USB PHY mux is in the RTC domain and survives
         * esp_restart(): give the PHY back to USB-Serial-JTAG so the Data
         * port's console returns when the device role is off. */
        usb_serial_jtag_ll_phy_enable_external(false);
        usb_serial_jtag_ll_phy_enable_pad(true);
    }
    vTaskDelay(pdMS_TO_TICKS(120));
    esp_restart();
    return ESP_OK;
}

esp_err_t midi_out_set_channel(uint8_t channel)
{
    if (channel < 1) channel = 1;
    if (channel > 16) channel = 16;
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u8(h, KEY_CH, channel);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err == ESP_OK) atomic_store(&s_channel, channel);
    return err;
}

void midi_out_get_status(midi_out_status_t *status)
{
    if (!status) return;
    memset(status, 0, sizeof(*status));
    if (!atomic_load(&s_ready)) {
        /* uart_slave_c_init() can answer a status poll before midi_out_init()
         * has loaded the role.  Report the persisted role rather than the
         * zero-initialised flags, or Board A adopts usb=0 and saves it. */
        uint8_t ble = 0, usb = 0, ch = 1;
        nvs_handle_t h;
        if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
            ble = nvs_get_u8_or(h, KEY_BLE, 0);
            usb = nvs_get_u8_or(h, KEY_USB, 0);
            ch = nvs_get_u8_or(h, KEY_CH, 1);
            nvs_close(h);
        }
        resolve_exclusive(&ble, &usb);
        status->ble_enabled = ble != 0;
        status->usb_enabled = usb != 0;
        status->channel = (uint8_t)((ch >= 1 && ch <= 16) ? ch : 1);
        return;
    }
    status->ble_enabled = atomic_load(&s_ble_on);
    status->usb_enabled = atomic_load(&s_usb_on);
    status->ble_advertising = ble_midi_is_advertising();
    status->ble_connected = ble_midi_is_connected();
    status->usb_installed = usb_midi_dev_is_installed();
    status->usb_mounted = usb_midi_dev_is_mounted();
    status->channel = (uint8_t)atomic_load(&s_channel);
    status->notes_sent = (uint16_t)atomic_load(&s_notes_sent);
    ble_midi_get_diag(&status->ble_stage, &status->ble_error);
}

/* ── MIDI fan-out ──────────────────────────────── */
static void send_message(const uint8_t *msg, size_t len)
{
    if (atomic_load(&s_ble_on)) ble_midi_send(msg, len);
    if (atomic_load(&s_usb_on)) {
        /* USB-MIDI wants 4-byte event packets: CIN, then the message. */
        uint8_t pkt[4] = { 0, 0, 0, 0 };
        uint8_t status = msg[0] & 0xF0;
        pkt[0] = (uint8_t)(status >> 4);   /* cable 0 + code index number */
        memcpy(&pkt[1], msg, len);
        usb_midi_dev_write(pkt, sizeof(pkt));
    }
    /* Power In has no setting: Board A drops it when no computer is there. */
    if (msg[0] < 0xF0) uart_slave_c_send_relay(msg, (uint8_t)len);
}

void midi_out_note_on(uint8_t note, uint8_t velocity)
{
    uint8_t ch = (uint8_t)(atomic_load(&s_channel) - 1);
    uint8_t msg[3] = { (uint8_t)(0x90 | ch), note, velocity };
    send_message(msg, sizeof(msg));
    /* Mirror the note activity as a CC so a host can react to it too. */
    uint8_t cc[3] = { (uint8_t)(0xB0 | ch), MIDI_OUT_CC_MIRROR, velocity };
    send_message(cc, sizeof(cc));
    atomic_fetch_add(&s_notes_sent, 1);
}

void midi_out_note_off(uint8_t note, uint8_t velocity)
{
    uint8_t ch = (uint8_t)(atomic_load(&s_channel) - 1);
    uint8_t msg[3] = { (uint8_t)(0x80 | ch), note, velocity };
    send_message(msg, sizeof(msg));
    uint8_t cc[3] = { (uint8_t)(0xB0 | ch), MIDI_OUT_CC_MIRROR, 0 };
    send_message(cc, sizeof(cc));
}

void midi_out_cc(uint8_t cc, uint8_t value)
{
    uint8_t msg[3] = { (uint8_t)(0xB0 | (atomic_load(&s_channel) - 1)), cc,
                       value };
    send_message(msg, sizeof(msg));
}

void midi_out_program_change(uint8_t program)
{
    uint8_t msg[2] = { (uint8_t)(0xC0 | (atomic_load(&s_channel) - 1)), program };
    send_message(msg, sizeof(msg));
}

void midi_out_pitch_bend(uint8_t lsb, uint8_t msb)
{
    uint8_t msg[3] = { (uint8_t)(0xE0 | (atomic_load(&s_channel) - 1)), lsb, msb };
    send_message(msg, sizeof(msg));
}

void midi_out_all_notes_off(void)
{
    /* CC 123 = All Notes Off, on the configured channel. */
    midi_out_cc(123, 0);
}

void midi_out_realtime(uint8_t byte)
{
    if (byte < 0xF8) return;
    send_message(&byte, 1);   /* USB code index 0xF: a single byte */
}

/* ── HID fan-out ───────────────────────────────── */
bool midi_out_hid_available(void)
{
    return usb_midi_dev_is_mounted() ||
           (ble_midi_is_connected() && ble_midi_is_enabled());
}

void midi_out_hid_scroll(int8_t dx, int8_t dy)
{
    if (usb_midi_dev_is_mounted()) usb_midi_dev_hid_report(0, 0, 0, dy, dx);
    if (ble_midi_is_enabled()) ble_hid_send_report(0, 0, 0, dy, dx);
}

void midi_out_hid_move(int8_t dx, int8_t dy)
{
    if (usb_midi_dev_is_mounted()) usb_midi_dev_hid_report(0, dx, dy, 0, 0);
    if (ble_midi_is_enabled()) ble_hid_send_report(0, dx, dy, 0, 0);
}

void midi_out_hid_buttons(uint8_t mask)
{
    if (usb_midi_dev_is_mounted()) usb_midi_dev_hid_report(mask, 0, 0, 0, 0);
    if (ble_midi_is_enabled()) ble_hid_send_report(mask, 0, 0, 0, 0);
}
