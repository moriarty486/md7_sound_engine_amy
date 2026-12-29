/*
 * midi_in.h — MIDI input from the USB and BLE hosts, and from the Power In
 * host, which Board A relays
 *
 * USB (usb_midi_dev.c) and BLE (ble_midi.c) hand their received bytes here.
 * A task parses them (midi_in_parse.c), answers a Universal Device Inquiry
 * itself, and forwards every other message to Board A as CMD_MIDI_IN, so
 * Board A, which owns the UI and the sound settings, decides what each one
 * does and the screen stays in step.
 */
#pragma once

#include <stdbool.h>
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

/** CMD_HOST_RSP from Board A: its reply to a host request, or a notice.
 *  Copied; safe to call from the UART task. */
void midi_in_host_rsp(const uint8_t *data, size_t len);

/** CMD_HOST_RSP_PART from Board A: one piece of a long notice (the screen
 *  mirror). Copied; safe to call from the UART task. Dropped, never
 *  waited for, when the MIDI input task is behind. */
void midi_in_host_part(const uint8_t *data, size_t len);

/** CMD_RELAY_TO_C from Board A: one piece of a SysEx message, or a channel
 *  message, from the Power In host. Copied, never waits; call from the UART task only. */
void midi_in_relay_part(const uint8_t *data, size_t len);

/** Board A's user cancelled the card sync. Safe to call from the UART task;
 *  md7_host_sync_cancelled() then runs on the MIDI input task. */
void midi_in_sync_cancel(void);

/* ── Card sync hooks, for the SD card commands ──────────────────────── */

/** Call with true at SYNC_BEGIN (Board A shows "Syncing...") and with false
 *  whenever the session ends: SYNC_END, host gone quiet or cancel. Call it
 *  with false only after load_info.json has been re-read, as Board A then
 *  asks for the slot names and kit. */
void md7_host_sync(bool active);

/** A key was pressed on Board A during a sync. Does nothing by default:
 *  define it to end the session and send SYNC_STATE 2. */
void md7_host_sync_cancelled(void);

#ifdef __cplusplus
}
#endif
