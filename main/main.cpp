/*
 * main.cpp — MD-7 Synthesizer Board C (Pure ESP-IDF)
 * AMY synth engine + ES8388 codec + UART slave
 */

#include "config.h"
#include "comm/uart_slave_c.h"
#include "amy_bridge.h"
#include "pin_config_c.h"
#include "sd_card_bridge.h"
#include "es8388_driver.h"
#include "bt_antenna_test.h"
#include "usb_audio_host.h"

#include <stdio.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "nvs_flash.h"

/* amy_update_handle is needed by AMY's multithreaded I2S renderer to
 * notify app_main() when audio blocks are ready. In Arduino this is set
 * automatically; in pure ESP-IDF we must set it explicitly. */
extern TaskHandle_t amy_update_handle;

static const char *TAG = "MAIN";

/* ─── Prepare codec power with the Class-D amplifiers held off ─────── */
static void audio_power_prepare(void) {
    gpio_set_direction(PIN_AMP_EN, GPIO_MODE_OUTPUT);
    gpio_set_direction(PIN_AVDD_EN, GPIO_MODE_OUTPUT);
    gpio_set_direction(PIN_HP_DET, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIN_HP_DET, GPIO_PULLUP_ONLY);
    gpio_set_level(PIN_AMP_EN, 0);
    gpio_set_level(PIN_AVDD_EN, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
}

/* ─── Headphone detect task: report to Board A on change + 1s heartbeat ──
 *  Also switches the speaker amp (PIN_AMP_EN) off while headphones are
 *  plugged in and back on when they are removed. */
static void hp_detect_task(void *param) {
    bool last_plugged = !(gpio_get_level(PIN_HP_DET) == 0);

    uint32_t last_sent_ms = 0;
    while (1) {
        bool plugged = (gpio_get_level(PIN_HP_DET) == 0);  /* active-low switch */
        uint32_t now_ms = esp_timer_get_time() / 1000;
        if (plugged != last_plugged) {
            last_plugged = plugged;
            last_sent_ms = now_ms;
            if (plugged) gpio_set_level(PIN_AMP_EN, 0);
            es8388_set_headphone_active(plugged);
            if (!plugged) {
                vTaskDelay(pdMS_TO_TICKS(5));
                gpio_set_level(PIN_AMP_EN, 1);
            }
            ESP_LOGI(TAG, "HP %s → amp %s", plugged ? "plugged" : "unplugged",
                     plugged ? "OFF" : "ON");
            uart_slave_c_send_hp_status(plugged ? 1 : 0);
        } else if ((now_ms - last_sent_ms) >= 1000) {
            last_sent_ms = now_ms;
            uart_slave_c_send_hp_status(plugged ? 1 : 0);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static void beat_report_task(void *param)
{
    (void)param;
    for (;;) {
        uint8_t beat_step, beat_total;
        if (amy_bridge_beat_poll(&beat_step, &beat_total)) {
            uart_slave_c_send_beat(beat_step, beat_total);
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

/* ─── app_main ─────────────────────────────────────────────────────── */
extern "C" void app_main(void)
{
    /* ── Startup delay: let USB serial enumerate and power rails settle ── */
    vTaskDelay(pdMS_TO_TICKS(500));

    esp_err_t nvs_ret = nvs_flash_init();
    if (nvs_ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_ret);

    audio_power_prepare();

    /* AMY's multithreaded I2S renderer needs the current task handle
     * to notify us when audio blocks are ready. In Arduino this is set
     * automatically; in pure ESP-IDF we set it explicitly. */
    amy_update_handle = xTaskGetCurrentTaskHandle();

    /* ── Init peripherals ── */
    es8388_init_i2c();
    bool headphones_plugged = gpio_get_level(PIN_HP_DET) == 0;
    es8388_set_headphone_active(headphones_plugged);
    amy_bridge_init();      /* allocates PSRAM for I2S DMA / audio buffers */
    gpio_set_level(PIN_AMP_EN, headphones_plugged ? 0 : 1);
    uart_slave_c_init();
    bt_antenna_test_init(); /* low-duty broadcast only; no scan/poll task */
    esp_err_t usb_ret = usb_audio_host_start();
    if (usb_ret != ESP_OK) {
        ESP_LOGE(TAG, "USB audio host unavailable: %s", esp_err_to_name(usb_ret));
    }

    /* ── Headphone plug detection → Board A ──
     *  Stack 4096: uart_slave_send_framed_response() builds a frame buffer
     *  plus a 256-byte hex dump on its stack — 2048 overflowed. */
    xTaskCreate(hp_detect_task, "hp_detect", 4096, NULL, 5, NULL);
    xTaskCreate(beat_report_task, "beat_report", 3072, NULL, 3, NULL);

    /* ── PSRAM pre-allocation: reserve REMAINING PSRAM after AMY ── */
    size_t psram_sz = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    if (psram_sz > 0) {
        void *ps = heap_caps_calloc(1, psram_sz, MALLOC_CAP_SPIRAM);
        if (ps) {
            printf("PSRAM: %u bytes reserved\n", (unsigned)psram_sz);
        }
    }

    printf("MD-7 ready\n");

    /* AMY render/fill tasks run at the highest priority on cores 0/1.
     * Keep this notification/I2S pump immediately below them. */
    vTaskPrioritySet(NULL, configMAX_PRIORITIES - 2);

    /* ── Audio pump: amy_update and blocking I2S provide natural pacing ── */
    while (1) {
        amy_bridge_update();
    }
}
