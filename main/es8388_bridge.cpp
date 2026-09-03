/*
 * es8388_bridge.cpp — ES8388 Volume Control
 *
 * Volume registers from ES8388 datasheet (via ML_SynthTools reference implementation).
 * Uses I2C bus (initialized in amy_bridge.cpp).
 */
#include "es8388_driver.h"
#include <cmath>
#include "esp_log.h"
#include "driver/i2c.h"
#include "freertos/semphr.h"

static const char *TAG = "ES8388_BRIDGE";
#define ES8388_ADDR  0x10
#define ES8388_DACCONTROL3 0x19
#define ES8388_DACCONTROL4 0x1A
#define ES8388_DACCONTROL5 0x1B
#define ES8388_DAC_MUTED    0x26
#define ES8388_DAC_ACTIVE   0x22

static SemaphoreHandle_t s_codec_mutex;
static uint8_t s_speaker_pct = 80;
static uint8_t s_headphone_pct = 60;
static bool s_headphone_active;
static bool s_playback_started;
static bool s_idle_attenuated;

static esp_err_t es8388_wr(uint8_t reg, uint8_t val)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (ES8388_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, val, true);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(I2C_NUM_0, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    return ret;
}

static SemaphoreHandle_t codec_mutex(void)
{
    if (!s_codec_mutex) s_codec_mutex = xSemaphoreCreateMutex();
    return s_codec_mutex;
}

static uint8_t volume_to_dac_reg(uint8_t pct)
{
    if (pct == 0) return 0xC0;
    float db = 20.0f * log10f((float)pct / 100.0f);
    int reg = (int)lroundf(-2.0f * db);
    if (reg < 0) reg = 0;
    if (reg > 0xC0) reg = 0xC0;
    return (uint8_t)reg;
}

static void apply_active_volume_locked(void)
{
    uint8_t pct = s_headphone_active ? s_headphone_pct : s_speaker_pct;
    uint8_t reg = s_idle_attenuated ? 0xC0 : volume_to_dac_reg(pct);
    esp_err_t ret = ESP_OK;
    if (!s_playback_started) reg = 0xC0;
    if (s_playback_started) ret |= es8388_wr(ES8388_DACCONTROL3, ES8388_DAC_ACTIVE);
    ret |= es8388_wr(ES8388_DACCONTROL4, reg);
    ret |= es8388_wr(ES8388_DACCONTROL5, reg);
    if (s_playback_started && pct == 0 && !s_idle_attenuated) {
        ret |= es8388_wr(ES8388_DACCONTROL3, ES8388_DAC_MUTED);
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Volume update failed: %s", esp_err_to_name(ret));
    }
}

extern "C" {

void es8388_set_speaker_vol(uint8_t pct)
{
    if (pct > 100) pct = 100;
    SemaphoreHandle_t mutex = codec_mutex();
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    s_speaker_pct = pct;
    if (!s_headphone_active) apply_active_volume_locked();
    xSemaphoreGive(mutex);
    ESP_LOGI(TAG, "SPK volume: %u%%", pct);
}

void es8388_set_hp_vol(uint8_t pct)
{
    if (pct > 100) pct = 100;
    SemaphoreHandle_t mutex = codec_mutex();
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    s_headphone_pct = pct;
    if (s_headphone_active) apply_active_volume_locked();
    xSemaphoreGive(mutex);
    ESP_LOGI(TAG, "HP volume: %u%%", pct);
}

void es8388_set_headphone_active(bool active)
{
    SemaphoreHandle_t mutex = codec_mutex();
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    s_headphone_active = active;
    apply_active_volume_locked();
    xSemaphoreGive(mutex);
}

void es8388_start_playback(void)
{
    SemaphoreHandle_t mutex = codec_mutex();
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    s_playback_started = true;
    apply_active_volume_locked();
    xSemaphoreGive(mutex);
}

void es8388_enter_idle(void)
{
    SemaphoreHandle_t mutex = codec_mutex();
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    s_idle_attenuated = true;
    apply_active_volume_locked();
    xSemaphoreGive(mutex);
}

void es8388_finish_idle(void)
{
    SemaphoreHandle_t mutex = codec_mutex();
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    if (s_idle_attenuated && s_playback_started) {
        esp_err_t ret = es8388_wr(ES8388_DACCONTROL3, ES8388_DAC_MUTED);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Idle mute failed: %s", esp_err_to_name(ret));
        }
    }
    xSemaphoreGive(mutex);
}

void es8388_exit_idle(void)
{
    SemaphoreHandle_t mutex = codec_mutex();
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    s_idle_attenuated = false;
    apply_active_volume_locked();
    xSemaphoreGive(mutex);
}

}  /* extern "C" */
