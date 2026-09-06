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

/** Send a beat pulse frame back to Board A (CMD_BEAT_PULSE).
 *  Called from amy_bridge_beat_poll() in the main loop. */
esp_err_t uart_slave_c_send_beat(uint8_t step, uint8_t total_steps);

/** Send headphone-detect status to Board A (CMD_HP_STATUS).
 *  plugged: 1 = headphones plugged, 0 = speaker. */
esp_err_t uart_slave_c_send_hp_status(uint8_t plugged);

/** Send one raw inline-headset HID report and resulting USB volume to Board A. */
esp_err_t uart_slave_c_send_usb_headset_report(const uint8_t *report,
												uint8_t report_len,
												uint8_t volume);

#ifdef __cplusplus
}
#endif