/*
 * amy_bridge.h — UART Protocol → AMY Synth Engine Bridge
 *
 * Replaces ml_synth_bridge.h.  Translates Board A's UART commands
 * (CMD_SET_SOUND_FX, CMD_NOTE_ON, etc.) into AMY events.
 *
 * ES8388 I2C-only init + AMY I2S direct output.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── Public API ────────────────────────────────── */

/** Initialise AMY engine + ES8388 I2C registers.
 *  Called once from setup() after PSRAM allocation. */
void amy_bridge_init(void);

/** Called from loop() every audio cycle.
 *  AMY renders + pushes to I2S internally. */
void amy_bridge_update(void);

/* ── UART command handlers (called from uart_slave_c.c) ── */
void amy_bridge_note_on(uint8_t note, uint8_t velocity);
void amy_bridge_note_off(uint8_t note);
void amy_bridge_set_sound_fx(uint16_t fx_id);
void amy_bridge_all_notes_off(void);
void amy_bridge_set_volume(uint8_t volume);
void amy_bridge_set_sustain(bool on);
void amy_bridge_set_octave(int8_t octave);

/* ── ES8388 I2C-only init (kept separate from AMY) ── */
void es8388_init_i2c(void);

#ifdef __cplusplus
}
#endif
