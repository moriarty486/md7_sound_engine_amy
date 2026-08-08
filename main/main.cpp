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

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

/* amy_update_handle is needed by AMY's multithreaded I2S renderer to
 * notify app_main() when audio blocks are ready. In Arduino this is set
 * automatically; in pure ESP-IDF we must set it explicitly. */
extern TaskHandle_t amy_update_handle;

static const char *TAG = "MAIN";

/* ─── PA (Power Amplifier) ─────────────────────────────────────────── */
static void pa_enable(void) {
    gpio_set_direction(PIN_AMP_EN, GPIO_MODE_OUTPUT);
    gpio_set_direction(PIN_AVDD_EN, GPIO_MODE_OUTPUT);
    gpio_set_direction(PIN_HP_DET, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIN_HP_DET, GPIO_PULLUP_ONLY);
    gpio_set_level(PIN_AMP_EN, 1);   /* HIGH = speakers ON */
    gpio_set_level(PIN_AVDD_EN, 1);   /* HIGH = ES8388 ON */
    printf("PA ON\n");
}

/* ─── Core 0 idle task ─────────────────────────────────────────────── */
static void core0_loop(void *param) {
    while (1) { vTaskDelay(pdMS_TO_TICKS(100)); }
}

/* ─── app_main ─────────────────────────────────────────────────────── */
extern "C" void app_main(void)
{
    /* ── Startup delay: let USB serial enumerate and power rails settle ── */
    vTaskDelay(pdMS_TO_TICKS(500));

    pa_enable();

    /* AMY's multithreaded I2S renderer needs the current task handle
     * to notify us when audio blocks are ready. In Arduino this is set
     * automatically; in pure ESP-IDF we set it explicitly. */
    amy_update_handle = xTaskGetCurrentTaskHandle();

    /* ── Init peripherals ── */
    es8388_init_i2c();
    amy_bridge_init();      /* allocates PSRAM for I2S DMA / audio buffers */
    uart_slave_c_init();
    sd_card_init();
    bt_antenna_test_init();     /* Bluedroid BLE antenna test */

    /* ── PSRAM pre-allocation: reserve REMAINING PSRAM after AMY ── */
    size_t psram_sz = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    if (psram_sz > 0) {
        void *ps = heap_caps_calloc(1, psram_sz, MALLOC_CAP_SPIRAM);
        if (ps) {
            printf("PSRAM: %u bytes reserved\n", (unsigned)psram_sz);
        }
    }

    /* ── Core 0 idle task ── */
    TaskHandle_t core0_hdl;
    xTaskCreatePinnedToCore(core0_loop, "core0", 4096, NULL, 1, &core0_hdl, 0);

    printf("MD-7 ready\n");

    /* ── Main loop ── */
    while (1) {
        amy_bridge_update();

        /* Beat sync */
        uint8_t beat_step, beat_total;
        if (amy_bridge_beat_poll(&beat_step, &beat_total)) {
            uart_slave_c_send_beat(beat_step, beat_total);
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
