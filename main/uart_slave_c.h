/*
 * uart_slave_c.h — Board C UART Receiver
 *
 * Replaces the former I²C slave at address 0x0A.
 * Receives framed audio commands from Board A over UART.
 */
#pragma once
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Initialize UART receiver on the inter-board UART port.
 *  Must be called after SD card / filesystem setup completes.
 */
esp_err_t uart_slave_c_init(void);

#ifdef __cplusplus
}
#endif