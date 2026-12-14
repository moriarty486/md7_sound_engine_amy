/*
 * midi_in.h — MIDI input from the USB and BLE hosts
 *
 * USB (usb_midi_dev.c) and BLE (ble_midi.c) hand their received bytes here.
 * A task parses them (midi_in_parse.c), answers a Universal Device Inquiry
 * itself, and forwards every other message to Board A as CMD_MIDI_IN, so
 * Board A, which owns the UI and the sound settings, decides what each one
 * does and the screen stays in step.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Create the queue and task. Call before midi_out_init(), which starts the
 *  transports that feed it. Input that arrives earlier is dropped. */
esp_err_t midi_in_init(void);

/** USB: the host has sent MIDI; the task reads it from TinyUSB. */
void midi_in_notify_usb(void);

/** BLE: one BLE-MIDI packet written by the host. Copied; safe to call from
 *  the Bluetooth task. */
void midi_in_ble_packet(const uint8_t *pkt, size_t len);

/** The device itself wrote the card ("" for several files): tell editors
 *  (CARD_CHANGED). Safe to call from any task. */
void midi_in_card_changed(const char *path);

/** The user cancelled a sync on the device: end it and tell the host
 *  (SYNC_STATE 2). Safe to call from any task. */
void midi_in_sync_cancel(void);

#ifdef __cplusplus
}
#endif
