/*
 * es8388_driver.c — ES8388 Audio Codec Driver
 *
 * Owns the private I2C bus/device used by codec initialization and volume.
 */
#include "es8388_driver.h"
#include "pin_config_c.h"
#include "esp_log.h"
#include "driver/i2c_master.h"

static const char *TAG = "ES8388";
#define ES8388_ADDR        0x10
#define ES8388_I2C_PORT    I2C_NUM_0
#define ES8388_I2C_FREQ_HZ 400000

static i2c_master_bus_handle_t s_bus_handle;
static i2c_master_dev_handle_t s_device_handle;

esp_err_t es8388_init(void)
{
    if (s_device_handle) return ESP_OK;

    const i2c_master_bus_config_t bus_config = {
        .i2c_port = ES8388_I2C_PORT,
        .sda_io_num = PIN_ES8388_SDA,
        .scl_io_num = PIN_ES8388_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0,
        .flags = {
            .enable_internal_pullup = true,
            .allow_pd = false,
        },
    };
    esp_err_t ret = i2c_new_master_bus(&bus_config, &s_bus_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Create I2C bus failed: %s", esp_err_to_name(ret));
        return ret;
    }

    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = ES8388_ADDR,
        .scl_speed_hz = ES8388_I2C_FREQ_HZ,
        .scl_wait_us = 0,
        .flags = {
            .disable_ack_check = false,
        },
    };
    ret = i2c_master_bus_add_device(s_bus_handle, &device_config, &s_device_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Add I2C device failed: %s", esp_err_to_name(ret));
        i2c_del_master_bus(s_bus_handle);
        s_bus_handle = NULL;
        return ret;
    }

    ESP_LOGI(TAG, "I2C master ready at 0x%02x", ES8388_ADDR);
    return ESP_OK;
}

esp_err_t es8388_write_register(uint8_t reg, uint8_t value)
{
    if (!s_device_handle) return ESP_ERR_INVALID_STATE;
    const uint8_t data[] = { reg, value };
    return i2c_master_transmit(s_device_handle, data, sizeof(data), 100);
}

esp_err_t es8388_read_register(uint8_t reg, uint8_t *value)
{
    if (!s_device_handle || !value) return ESP_ERR_INVALID_ARG;
    return i2c_master_transmit_receive(s_device_handle, &reg, 1, value, 1, 100);
}
