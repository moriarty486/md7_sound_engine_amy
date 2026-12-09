/*
 * ble_midi.h — BLE MIDI (GATT) and BLE HID mouse for Board C
 *
 * Both services live in one GATTS application: a host that speaks BLE-MIDI
 * gets the MIDI service, a PC/phone gets the HID mouse that turns M0/M1 into a
 * scroll wheel or trackpad. Advertising is connectable and carries both UUIDs,
 * so either kind of host can find the board.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Register the GATT services (idle: no advertising yet). */
esp_err_t ble_midi_init(void);

/** Start/stop connectable advertising (the antenna beacon is suspended while
 *  MIDI or HID is on). */
esp_err_t ble_midi_set_enabled(bool enabled);
esp_err_t ble_hid_set_enabled(bool enabled);
bool ble_midi_is_enabled(void);
bool ble_hid_is_enabled(void);
bool ble_midi_is_connected(void);
/** Bring-up diagnostics for the status frame (see ble_midi.c). */
void ble_midi_get_diag(uint8_t *stage, uint8_t *err);
bool ble_midi_is_advertising(void);

/** Send raw MIDI bytes (a complete message per call: 2 or 3 bytes). BLE-MIDI
 *  framing and timestamps are added here. */
void ble_midi_send(const uint8_t *msg, size_t len);

/** Send one MIDI message of any length that fits a single BLE-MIDI packet
 *  (a short SysEx such as the Device Inquiry reply). */
void ble_midi_send_bytes(const uint8_t *msg, size_t len);

/** BLE HID input report: buttons bitmask, relative X/Y, wheel, AC Pan. */
bool ble_hid_send_report(uint8_t buttons, int8_t x, int8_t y, int8_t wheel,
                         int8_t pan);

#ifdef __cplusplus
}
#endif
