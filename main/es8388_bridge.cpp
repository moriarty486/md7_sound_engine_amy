/*
 * es8388_bridge.cpp — ES8388 Volume Control
 *
 * Volume registers from ES8388 datasheet (via ML_SynthTools reference implementation).
 * Uses I2C bus (initialized in amy_bridge.cpp).
 */
#include "es8388_driver.h"
#include "esp_log.h"
#include "driver/i2c.h"

static const char *TAG = "ES8388_BRIDGE";
#define ES8388_ADDR  0x10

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

extern "C" {

void es8388_set_speaker_vol(uint8_t pct)
{
    if (pct > 100) pct = 100;
    /* ES8388 volume: 0x00 = 0 dB (max), 0x21 = -33 dB (min).
     * Map 100% → 0x00, 0% → 0x21 */
    uint8_t v = (uint8_t)((float)(100 - pct) / 100.0f * 0x21);
    es8388_wr(0x30, v); es8388_wr(0x31, v);
    ESP_LOGI(TAG, "SPK vol: %u%% → 0x%02X", pct, v);
}

void es8388_set_hp_vol(uint8_t pct)
{
    if (pct > 100) pct = 100;
    uint8_t v = (uint8_t)((float)(100 - pct) / 100.0f * 0x21);
    es8388_wr(0x2E, v); es8388_wr(0x2F, v);
    ESP_LOGI(TAG, "HP vol: %u%% → 0x%02X", pct, v);
}

}  /* extern "C" */
