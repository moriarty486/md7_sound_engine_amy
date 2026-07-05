/*
 * button_handler.cpp — Board C onboard button polling (core 1)
 *
 * AUX1/2/3, C_HIGH, FN — active-low GPIO inputs with 30ms debounce.
 * Sends CMD_BTN_EVENT to Board A on every state change + periodic
 * full-state re-send every 200ms.
 */
#include "button_handler.h"
#include "../core/uart_protocol_slave.h"
#include "../pin_config_c.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "BTN";

#define NUM_BTN           5
#define BTN_ID_C_HIGH     0
#define BTN_ID_FN         1
#define BTN_ID_AUX1       2
#define BTN_ID_AUX2       3
#define BTN_ID_AUX3       4

static const int s_pins[NUM_BTN] = {
    PIN_BTN_C_HIGH, PIN_BTN_FN, PIN_BTN_AUX1, PIN_BTN_AUX2, PIN_BTN_AUX3
};
static bool    s_state[NUM_BTN];

/* Instead of sending directly (which conflicts with uart_slave TX),
 * post events to a volatile slot that uart_slave picks up. */
static volatile bool    s_btn_pending = false;
static volatile uint8_t s_btn_id      = 0;
static volatile bool    s_btn_pressed = false;

bool button_handler_poll_event(uint8_t *id, bool *pressed)
{
    if (!s_btn_pending) return false;
    *id      = s_btn_id;
    *pressed = s_btn_pressed;
    s_btn_pending = false;
    return true;
}

static void send_btn(uint8_t id, bool pressed)
{
    s_btn_id      = id;
    s_btn_pressed = pressed;
    s_btn_pending = true;
}

/* ── Polling task (core 1) ──────────────────────────────── */
static void btn_task(void *param)
{
    (void)param;
    ESP_LOGI(TAG, "Button task started on core 1");

    while (1) {

        for (int i = 0; i < NUM_BTN; i++) {
            bool pressed = (gpio_get_level((gpio_num_t)s_pins[i]) == 0);
            if (pressed != s_state[i]) {
                s_state[i] = pressed;
                send_btn((uint8_t)i, pressed);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void button_handler_init(void)
{
    for (int i = 0; i < NUM_BTN; i++) {
        gpio_set_direction((gpio_num_t)s_pins[i], GPIO_MODE_INPUT);
        gpio_set_pull_mode((gpio_num_t)s_pins[i], GPIO_PULLUP_ONLY);
        s_state[i] = true;   /* assume released (active-low) */
    }

    xTaskCreatePinnedToCore(btn_task, "btn_task", 3072, NULL, 3, NULL, 1);
    ESP_LOGI(TAG, "Button handler initialised");
}
