/*
 * es8388_driver.c — ES8388 Audio Codec Driver
 *
 * ES8388 init is handled by amy_bridge.cpp (I2C registers).
 * Volume control is in es8388_bridge.cpp.
 */
#include "es8388_driver.h"
#include "esp_log.h"

static const char *TAG = "ES8388";

esp_err_t es8388_init(void) {
    ESP_LOGI(TAG, "ES8388 init (delegated to amy_bridge)");
    return ESP_OK;
}
