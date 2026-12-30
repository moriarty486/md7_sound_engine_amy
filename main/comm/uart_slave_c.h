/*
 * uart_slave_c.h — Board C UART Receiver
 *
 * Replaces the former I²C slave at address 0x0A.
 * Receives framed audio commands from Board A over UART.
 */
#pragma once
#include <stdint.h>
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

/** MIDI clock state to Board A (CMD_MIDI_CLOCK_STATE): MD7_CLOCK_STATE_*,
 *  and the tempo in BPM (0 = unknown). */
esp_err_t uart_slave_c_send_clock_state(uint8_t state, uint16_t bpm);

/** Send headphone-detect status to Board A (CMD_HP_STATUS).
 *  plugged: 1 = headphones plugged, 0 = speaker. */
esp_err_t uart_slave_c_send_hp_status(uint8_t plugged);

/** Send the SD card-detect state to Board A (CMD_SD_STATUS).
 *  mounted: 1 = a card is seated and mounted, 0 = no card. */
esp_err_t uart_slave_c_send_sd_status(uint8_t mounted);

/** Forward one MIDI message (1-3 bytes) received from a host to Board A
 *  (CMD_MIDI_IN). source: MIDI_IN_SRC_USB or MIDI_IN_SRC_BLE. */
esp_err_t uart_slave_c_send_midi_in(uint8_t source, const uint8_t *msg,
                                    uint8_t len);

/** Pass a host's SysEx request to Board A (CMD_HOST_REQ): source + body. */
esp_err_t uart_slave_c_send_host_req(const uint8_t *data, uint8_t len);

/** Tell Board A a card sync started or ended (CMD_HOST_SYNC, MD7_SYNC_*). */
esp_err_t uart_slave_c_send_host_sync(uint8_t state);

/** One piece of a SysEx message, or a channel message, for the Power In host
 *  (CMD_RELAY_TO_A). */
esp_err_t uart_slave_c_send_relay(const uint8_t *data, uint8_t len);

/** Send one raw inline-headset HID report and resulting USB volume to Board A. */
esp_err_t uart_slave_c_send_usb_headset_report(const uint8_t *report,
												uint8_t report_len,
												uint8_t volume);

#ifdef __cplusplus
}
#endif