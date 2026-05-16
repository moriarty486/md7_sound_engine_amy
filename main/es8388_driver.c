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
    /* TODO Phase 3: Full register sequence for 16-bit 44.1kHz stereo.
     *
     * IMPORTANT: I²C port I2C_NUM_1 is reserved for the I²C slave
     * (inter‑board communication, uart_slave_c.c on pins 39/38).
     * The ES8388 codec MUST use I2C_NUM_0 when register writes are
     * implemented, or share I2C_NUM_0 with Arduino Wire if the
     * codec is on the same physical bus (pins 21/47). */

    (void)s_bus_handle;  /* unused until Phase 3 */
    (void)s_dev_handle;  /* unused until Phase 3 */

    ESP_LOGI(TAG, "ES8388 I²C bus deferred (I2C_NUM_1 reserved for slave), "
             "IO%d/IO%d (reg write stubbed)", PIN_ES8388_SDA, PIN_ES8388_SCL);

    return ESP_OK;
}
