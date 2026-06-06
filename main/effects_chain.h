/*
 * effects_chain.h — Audio Effects Chain C API
 *
 * Thin wrapper around ML_SynthTools effects (Reverb, DelayQ, Phaser,
 * Tremolo, Vibrato, PitchShifter, Chorus) for UART command control.
 *
 * All effects are already wired in the audio pipeline
 * (ml_synth_sampler_example.cpp main loop).  This header exposes
 * setter functions so uart_slave_c.c can control them via CMD_SET_PARAM.
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── Effect type selector (mirrors effect_type_t in i2c_protocol.h) ── */
#define FX_REVERB    0
#define FX_DELAY     1
#define FX_CHORUS    2
#define FX_FILTER    3
#define FX_TREMOLO   4
#define FX_FLANGER   5

/* ── Reverb ────────────────────────────────────── */
void effects_reverb_set_level(float value);     /* 0.0 (dry) … 1.0 (full wet) */

/* ── Delay ─────────────────────────────────────── */
void effects_delay_set_output_level(float value);
void effects_delay_set_feedback(float value);
void effects_delay_set_length(uint32_t samples);

/* ── Phaser ────────────────────────────────────── */
void effects_phaser_set_depth(float value);     /* 0.0 … 1.0 */
void effects_phaser_set_feedback(float value);  /* allpass feedback gain */

/* ── Tremolo ───────────────────────────────────── */
void effects_tremolo_set_speed(float hz);
void effects_tremolo_set_depth(float value);    /* 0.0 … 1.0 */

/* ── Vibrato ───────────────────────────────────── */
void effects_vibrato_set_depth(float value);
void effects_vibrato_set_intensity(float value);

/* ── Pitch Shifter ─────────────────────────────── */
void effects_pitchshifter_set_speed(float speed);
void effects_pitchshifter_set_mix(float mix);
void effects_pitchshifter_set_feedback(float fb);

/* ── Chorus ────────────────────────────────────── */
void effects_chorus_set_depth(float value);
void effects_chorus_set_speed(float value);
void effects_chorus_set_delay(float value);
void effects_chorus_set_output_level(float value);

/* ── Bulk control ──────────────────────────────── */
/** Set a parameter by its i2c_protocol.h param_id.
 *  value: 0–127 (U7 fixed-point, scaled to effect's internal range). */
void effects_set_param(uint8_t param_id, uint8_t value);

#ifdef __cplusplus
}
#endif
