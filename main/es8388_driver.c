/*
 * es8388_driver.c — ES8388 Audio Codec Driver (Stub, New Driver API)
 *
 * Phase 1 skeleton. Full register-level init in Phase 3.
 * Private I²C bus: IO21 (SDA), IO47 (SCL).
 *
 * Uses ESP-IDF v5.x new I2C master driver (driver/i2c_master.h)
 * to avoid conflict with Arduino Wire library on I2C_NUM_0.
 */
#include "es8388_driver.h"
#include "pin_config_c.h"
#include "driver/i2c_master.h"
#include "esp_log.h"

static const char *TAG = "ES8388";

static i2c_master_bus_handle_t s_bus_handle = NULL;
static i2c_master_dev_handle_t s_dev_handle = NULL;

#define ES8388_I2C_ADDR  0x10   /* ES8388 I²C address */

esp_err_t es8388_init(void) {
    /* Configure private I²C bus I2C_NUM_1 for ES8388 (new driver API) */
    i2c_master_bus_config_t bus_conf = {
        .clk_source   = I2C_CLK_SRC_DEFAULT,
        .i2c_port     = I2C_NUM_1,
        .sda_io_num   = PIN_ES8388_SDA,
        .scl_io_num   = PIN_ES8388_SCL,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0,
        .flags = {
            .enable_internal_pullup = true,
        },
    };

    esp_err_t ret = i2c_new_master_bus(&bus_conf, &s_bus_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C_NUM_1 new master bus failed: %s", esp_err_to_name(ret));
        return ret;
    }

    i2c_device_config_t dev_conf = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = ES8388_I2C_ADDR,
        .scl_speed_hz    = 100000,
    };

    ret = i2c_master_bus_add_device(s_bus_handle, &dev_conf, &s_dev_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C_NUM_1 add device failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "ES8388 I²C bus ready on IO%d/IO%d (reg write stubbed)",
             PIN_ES8388_SDA, PIN_ES8388_SCL);

    /* TODO Phase 3: Full register sequence for 16-bit 44.1kHz stereo */

    return ESP_OK;
}