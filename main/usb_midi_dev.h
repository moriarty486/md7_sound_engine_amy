/*
 * usb_midi_dev.h — ESP32-S3 USB device: class-compliant MIDI + HID mouse
 *
 * The OTG peripheral can be a host (usb_audio_host) or a device, never both.
 * Board C boots into this role only when the MIDI/USB page enabled it, and the
 * selection is persisted by midi_out.c.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Install the composite MIDI + HID device stack. */
esp_err_t usb_midi_dev_start(void);

/** Tear the device stack down (the port returns to usb_host / Serial-JTAG). */
esp_err_t usb_midi_dev_stop(void);

bool usb_midi_dev_is_installed(void);
/** True while the host has configured usb_midi_dev (SetConfiguration). */
bool usb_midi_dev_is_mounted(void);

/** Queue USB-MIDI event packets (4 bytes each: CIN, status, data1, data2).
 *  Ignored unless the host has the MIDI interface open. */
void usb_midi_dev_write(const uint8_t *packets, size_t len);

/** Send raw MIDI bytes, one or more whole messages including SysEx;
 *  TinyUSB packs them into event packets. Ignored when not mounted. */
void usb_midi_dev_write_bytes(const uint8_t *msg, size_t len);

/** Read up to cap bytes of MIDI the host has sent, as a raw byte stream.
 *  Returns 0 when there is none or the device is not mounted. */
/** Sends raw MIDI bytes, waiting for FIFO space up to timeout_ms. False if
 *  not mounted or the host stopped reading. For SysEx replies longer than
 *  the 64-byte FIFO, which usb_midi_dev_write_bytes() would cut short. */
bool usb_midi_dev_write_all(const uint8_t *msg, size_t len, uint32_t timeout_ms);

size_t usb_midi_dev_read(uint8_t *buf, size_t cap);

/** HID mouse report: relative motion, wheel and horizontal pan (-127..127).
 *  Returned false when the host has not requested a report yet. */
bool usb_midi_dev_hid_report(uint8_t buttons, int8_t x, int8_t y,
                             int8_t wheel, int8_t pan);

#ifdef __cplusplus
}
#endif
