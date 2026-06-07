/*
 * es8388_bridge.cpp — C→C++ bridge for ML_SynthTools ES8388 functions
 *
 * ML_SynthTools ES8388_SetOUT1VOL/ES8388_SetOUT2VOL are compiled as
 * C++ (mangled) in ml_inline.cpp.  es8388_driver.c is plain C.
 * This file provides C-linkage wrappers so the C code can call them.
 */
#include "es8388_driver.h"
#include "esp_log.h"

static const char *TAG = "ES8388_BRIDGE";

/* ML_SynthTools ES8388 volume functions (C++ linkage) */
extern void ES8388_SetOUT1VOL(float vol);
extern void ES8388_SetOUT2VOL(float vol);

extern "C" {

void es8388_set_speaker_vol(uint8_t pct)
{
    if (pct > 100) pct = 100;
    float vol = (float)pct / 100.0f;
    ESP_LOGI(TAG, "SET SPK vol: %u%% → %.2f", pct, vol);
    ES8388_SetOUT2VOL(vol);
}

void es8388_set_hp_vol(uint8_t pct)
{
    if (pct > 100) pct = 100;
    float vol = (float)pct / 100.0f;
    ESP_LOGI(TAG, "SET HP vol: %u%% → %.2f", pct, vol);
    ES8388_SetOUT1VOL(vol);
}

}  /* extern "C" */
