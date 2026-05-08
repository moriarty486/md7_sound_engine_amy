/*
 * i2c_slave_c.h — Board C I²C Slave Handler
 *
 * Listens at address 0x0A on the shared I²C bus.
 * Receives audio commands from Board A (master).
 */
#pragma once
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Initialize I²C slave on shared bus at address 0x0A (I2C_ADDR_AUDIO).
 *  Must be called before any other I²C operations.
 */
esp_err_t i2c_slave_c_init(void);

#ifdef __cplusplus
}
#endif