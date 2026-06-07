/*
 * es8388_driver.c — ES8388 Audio Codec Driver
 *
 * ES8388 is initialized by ML_SynthTools Audio_Setup() at boot.
 * Volume control functions are implemented in es8388_bridge.cpp
 * (C++ bridge to ML_SynthTools ES8388_SetOUT1VOL/ES8388_SetOUT2VOL).
 */
#include "es8388_driver.h"
#include "esp_log.h"

static const char *TAG = "ES8388";

esp_err_t es8388_init(void) {
    ESP_LOGI(TAG, "ES8388 init (delegated to ML_SynthTools Audio_Setup)");
    return ESP_OK;
}
