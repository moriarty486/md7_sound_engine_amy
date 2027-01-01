/*
 * midi_out.h — MIDI / HID output for Board C
 *
 * One place that fans note on/off, CC and knob motion out to whichever
 * transports are enabled (BLE and/or USB), so the sound engine's note path
 * only has to call midi_out_note_on()/midi_out_note_off() and everything
 * downstream follows.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* CC sent alongside every note.  An undefined controller: CC1 is MOD in
 * doc/midi_implementation.md, and the mirror would move it with every note. */
#define MIDI_OUT_CC_MIRROR 105

typedef struct {
    bool ble_enabled;
    bool usb_enabled;
    bool ble_advertising;
    bool ble_connected;
    bool usb_installed;
    bool usb_mounted;
    uint8_t channel;        /* 1..16 */
    uint16_t notes_sent;
    uint8_t ble_stage;      /* BLE bring-up progress, see ble_midi.c   */
    uint8_t ble_error;      /* last esp_err_t / GATT status            */
} midi_out_status_t;

/** True when the persisted configuration wants the OTG in device mode.
 *  Checked at boot *before* the USB-audio host is started. */
bool midi_out_usb_requested(void);

/** Clear the persisted USB-MIDI device role without restarting (the USB-audio
 *  host owns the OTG now and its toggle handles the reboot).  Returns true if
 *  USB-MIDI was on. */
bool midi_out_usb_role_clear(void);

/** Start the enabled transports. Safe to call once, after NVS init. */
esp_err_t midi_out_init(void);

/** Persist and apply the transport selection. Changing the USB role needs the
 *  OTG re-initialised, so that case reboots Board C (the MIDI/USB page says
 *  so). Returns ESP_OK once the setting is stored. */
esp_err_t midi_out_set_enabled(bool ble, bool usb);
esp_err_t midi_out_set_channel(uint8_t channel);
void midi_out_get_status(midi_out_status_t *status);

/* ── MIDI out ──────────────────────────────────── */
void midi_out_note_on(uint8_t note, uint8_t velocity);
void midi_out_note_off(uint8_t note, uint8_t velocity);
void midi_out_cc(uint8_t cc, uint8_t value);
void midi_out_program_change(uint8_t program);
/** Pitch Bend: lsb and msb are 7 bits each (8192 = centre). */
void midi_out_pitch_bend(uint8_t lsb, uint8_t msb);
void midi_out_all_notes_off(void);
/** One real-time byte (F8 Clock, FA Start, FB Continue, FC Stop). Not on a channel. */
void midi_out_realtime(uint8_t byte);

/* ── HID out (M0/M1 as scroll wheel / trackpad) ── */
bool midi_out_hid_available(void);
void midi_out_hid_scroll(int8_t dx, int8_t dy);
void midi_out_hid_move(int8_t dx, int8_t dy);
void midi_out_hid_buttons(uint8_t mask);

#ifdef __cplusplus
}
#endif
