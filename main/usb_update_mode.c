/* usb_update_mode.c — see usb_update_mode.h. */
#include "usb_update_mode.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/usb_serial_jtag_ll.h"
#include "nvs.h"

static const char *TAG = "USB_UPD";

#define NVS_NS   "md7_update"
#define NVS_KEY  "console"

/* -1 = not read yet (usb_update_mode_init() has not run) */
static int8_t s_active = -1;

static bool nvs_read(void)
{
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, NVS_KEY, &v);
        nvs_close(h);
    }
    return v != 0;
}

static bool nvs_write(bool on)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open: %s", esp_err_to_name(err));
        return false;
    }
    err = nvs_set_u8(h, NVS_KEY, on ? 1 : 0);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "save failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

void usb_update_mode_init(void)
{
    bool on = nvs_read();
    if (on && esp_reset_reason() == ESP_RST_POWERON) {
        /* A power cycle is a fresh start: the saved USB role comes back. */
        if (nvs_write(false)) {
            ESP_LOGW(TAG, "update mode cleared by power-on");
            on = false;
        }
    }
    s_active = on ? 1 : 0;
}

bool usb_update_mode_active(void)
{
    if (s_active < 0) return nvs_read();   /* before init */
    return s_active != 0;
}

void usb_update_mode_set(bool enabled)
{
    if (nvs_read() == enabled) {
        s_active = enabled ? 1 : 0;
        return;
    }
    if (!nvs_write(enabled)) return;
    s_active = enabled ? 1 : 0;
    ESP_LOGW(TAG, "console mode %s; restarting USB role",
             enabled ? "ON (Data port = serial console)" : "OFF");
    if (enabled) {
        /* The internal USB PHY mux lives in the RTC domain and survives
         * esp_restart().  Hand the PHY back to USB-Serial-JTAG before the
         * reset, or the console cannot enumerate on the next boot (the same
         * restore usb_audio_host_set_enabled(false) does). */
        usb_serial_jtag_ll_phy_enable_external(false);
        usb_serial_jtag_ll_phy_enable_pad(true);
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_restart();
}
