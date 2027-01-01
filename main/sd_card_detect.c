/*
 * sd_card_detect.c — SD card socket detect switch (Board C IO8)
 *
 * PIN_SD_DET is the microSD socket's card-detect contact.  Instead of
 * polling the card every few hundred ms, the pin is wired as a GPIO edge
 * interrupt, so a card inserted or pulled out is handled the moment it
 * happens:
 *
 *   inserted → mount the card, reload load_info.json (slot records + kit)
 *   removed  → stop streams, unmount, clear the slot table
 *
 * After every change — and once a second as a heartbeat, so a Board A that
 * restarts catches up — Board C sends CMD_SD_STATUS to Board A.  Board A
 * then reloads every SD-backed browser: the SD picker (sampler loader), the
 * Turntable file browser and the sampler's slot names/kit.
 */
#include "sd_card_detect.h"

#include "pin_config_c.h"
#include "sd_card_bridge.h"
#include "load_info.h"
#include "patch_edits.h"
#include "comm/uart_slave_c.h"

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "SD_DETECT";

/* The contact bounces for a few ms on insertion, and a fast double edge is
 * still one physical event. */
#define SD_DET_DEBOUNCE_MS    60
#define SD_DET_HEARTBEAT_US   1000000LL

/* The task runs the same heavy calls as the UART task (SD mount/unmount,
 * load_info restore, amy_bridge_stop_samples → sound_fx_apply): 4096 was
 * not enough and a removal overflowed the stack into the heap. */
#define SD_DET_TASK_STACK   12288

static TaskHandle_t s_det_task;
static int          s_present_level;   /* pin level that means "card in" */

static void IRAM_ATTR sd_det_isr(void *arg)
{
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR((TaskHandle_t)arg, &wake);
    if (wake) portYIELD_FROM_ISR();
}

static inline int det_level(void)
{
    return gpio_get_level((gpio_num_t)PIN_SD_DET);
}

static void sd_detect_task(void *arg)
{
    (void)arg;
    int64_t last_send_us = 0;

    for (;;) {
        bool changed = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500)) > 0;
        if (changed) {
            /* Debounce: wait until the contact has been stable for one
             * interval; then drop any edges that fired meanwhile. */
            int lvl = det_level();
            for (;;) {
                vTaskDelay(pdMS_TO_TICKS(SD_DET_DEBOUNCE_MS));
                int now_lvl = det_level();
                if (now_lvl == lvl) break;
                lvl = now_lvl;
            }
            ulTaskNotifyTake(pdTRUE, 0);

            bool present = (lvl == s_present_level);
            if (present && !sd_card_is_mounted()) {
                ESP_LOGI(TAG, "card inserted — mounting");
                if (sd_card_init() == ESP_OK) {
                    load_info_restore();
                    patch_edits_restore();
                    ESP_LOGI(TAG, "card inserted — mounted (stack hwm %u)",
                             (unsigned)uxTaskGetStackHighWaterMark(NULL));
                } else {
                    ESP_LOGW(TAG, "card inserted — mount failed");
                }
            } else if (!present && sd_card_is_mounted()) {
                ESP_LOGI(TAG, "card removed — unmounting");
                sd_card_unmount();
                load_info_clear();
                patch_edits_clear();
                ESP_LOGI(TAG, "card removed — done (stack hwm %u)",
                         (unsigned)uxTaskGetStackHighWaterMark(NULL));
            }
        }

        int64_t now_us = esp_timer_get_time();
        if (changed || now_us - last_send_us >= SD_DET_HEARTBEAT_US) {
            last_send_us = now_us;
            uart_slave_c_send_sd_status(sd_card_is_mounted() ? 1 : 0);
        }
    }
}

void sd_card_detect_start(void)
{
    /* Configure the pin before reading it.  The interrupt type starts
     * disabled and is armed only after the handler is registered. */
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << PIN_SD_DET,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    /* Learn which level means "card in" from the boot mount: the socket
     * either shorts CD to GND when a card is seated (the usual wiring) or
     * opens it.  Comparing the pin with what the boot mount saw handles
     * both polarities without a per-board constant. */
    int boot_level = det_level();
    if (sd_card_is_mounted()) s_present_level = boot_level;
    else                      s_present_level = boot_level ? 0 : 1;

    xTaskCreate(sd_detect_task, "sd_detect", SD_DET_TASK_STACK, NULL, 4,
                &s_det_task);
    gpio_install_isr_service(0);
    gpio_isr_handler_add((gpio_num_t)PIN_SD_DET, sd_det_isr, s_det_task);
    gpio_set_intr_type((gpio_num_t)PIN_SD_DET, GPIO_INTR_ANYEDGE);

    ESP_LOGI(TAG, "card detect on GPIO%d (present level %d, boot %s)",
             (int)PIN_SD_DET, s_present_level,
             sd_card_is_mounted() ? "mounted" : "no card");
}
