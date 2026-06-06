/*
 * effects_chain.cpp — Audio Effects Chain Implementation
 *
 * Bridges UART CMD_SET_PARAM to ML_SynthTools effect modules.
 * All effects are already wired in the main audio loop — this file
 * just exposes the setter functions for real-time control.
 */
#include "effects_chain.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ── U7 (0-127) → float (0.0–1.0) conversion ──── */
static inline float u7_to_float(uint8_t v) {
    return (float)v / 127.0f;
}

/* ── ML_SynthTools effect modules (declared in ml_synth_sampler_example.cpp) ── */

/*
 * Forward-declare only the functions we need.  Full header inclusion
 * is avoided because ML_SynthTools headers contain conflicting C/C++
 * overloads that fail under strict -fpermissive compilation.
 */
#ifdef __cplusplus
extern "C" {
#endif

/* ── Reverb ────────────────────────────────────── */
void Reverb_SetLevel(uint8_t unused, float value);

/* ── DelayQ ────────────────────────────────────── */
void DelayQ_SetOutputLevel(uint8_t param, float value);
void DelayQ_SetFeedback(uint8_t param, float value);
void DelayQ_SetLength(uint8_t param, uint32_t value);

/* ── Phaser ────────────────────────────────────── */
void Phaser_SetDepth(uint8_t unused, float value);
void Phaser_SetG(uint8_t unused, float value);

/* ── Chorus ────────────────────────────────────── */
void Chorus_SetDepth(uint8_t unused, float value);
void Chorus_SetSpeed(uint8_t unused, float value);
void Chorus_SetDelay(uint8_t unused, float value);
void Chorus_SetOutputLevel(uint8_t unused, float value);

#ifdef __cplusplus
}
#endif

/* ── C++ classes (in global scope of ml_synth_sampler_example.cpp) ── */
#include <ml_tremolo.h>
#include <ml_vibrato.h>
#include <ml_pitch_shifter.h>

extern ML_Tremolo      tremolo;
extern ML_Vibrato      vibrato;
extern ML_PitchShifter pitchShifter;

/* ── Reverb ────────────────────────────────────── */
void effects_reverb_set_level(float value) {
    Reverb_SetLevel(0, value);
}

/* ── Delay ─────────────────────────────────────── */
void effects_delay_set_output_level(float value) {
    DelayQ_SetOutputLevel(0, value);
}

void effects_delay_set_feedback(float value) {
    DelayQ_SetFeedback(0, value);
}

void effects_delay_set_length(uint32_t samples) {
    DelayQ_SetLength(0, samples);
}

/* ── Phaser ────────────────────────────────────── */
void effects_phaser_set_depth(float value) {
    Phaser_SetDepth(0, value);
}

void effects_phaser_set_feedback(float value) {
    Phaser_SetG(0, value);
}

/* ── Tremolo ───────────────────────────────────── */
void effects_tremolo_set_speed(float hz) {
    tremolo.setSpeed(hz);
}

void effects_tremolo_set_depth(float value) {
    tremolo.setDepth(value);
}

/* ── Vibrato ───────────────────────────────────── */
void effects_vibrato_set_depth(float value) {
    vibrato.setDepth(value);
}

void effects_vibrato_set_intensity(float value) {
    vibrato.setIntensity(value);
}

/* ── Pitch Shifter ─────────────────────────────── */
void effects_pitchshifter_set_speed(float speed) {
    pitchShifter.setSpeed(speed);
}

void effects_pitchshifter_set_mix(float mix) {
    pitchShifter.setMix(mix);
}

void effects_pitchshifter_set_feedback(float fb) {
    pitchShifter.setFeedback(fb);
}

/* ── Chorus ────────────────────────────────────── */
void effects_chorus_set_depth(float value) {
    Chorus_SetDepth(0, value);
}

void effects_chorus_set_speed(float value) {
    Chorus_SetSpeed(0, value);
}

void effects_chorus_set_delay(float value) {
    Chorus_SetDelay(0, value);
}

void effects_chorus_set_output_level(float value) {
    Chorus_SetOutputLevel(0, value);
}

/* ═══════════════════════════════════════════════════
 *  Bulk parameter dispatch — maps PARAM_* IDs
 *  (from i2c_protocol.h / uart_protocol_slave.h)
 *  to the correct effect setter.
 * ═══════════════════════════════════════════════════ */

#include "uart_protocol_slave.h"

void effects_set_param(uint8_t param_id, uint8_t value)
{
    float fval = u7_to_float(value);  /* U7 → 0.0 … 1.0 */

    switch (param_id) {
    case PARAM_FX_TYPE:
        /* FX type select — stored for UI, doesn't change audio */
        break;

    case PARAM_FX_MIX:
        /* Reverb wet/dry mix */
        effects_reverb_set_level(fval);
        break;

    case PARAM_FX_TIME:
        /* Delay time */
        {
            /* Map 0-127 → 500-12000 samples (11 ms … 272 ms @ 44.1 kHz) */
            uint32_t len = 500 + (uint32_t)(fval * 11500.0f);
            effects_delay_set_length(len);
        }
        break;

    case PARAM_FX_FEEDBACK:
        /* Delay feedback */
        effects_delay_set_feedback(fval * 0.9f);  /* 0 … 0.9 */
        break;

    case PARAM_FX_RATE:
        /* Chorus / modulation rate */
        {
            float hz = 0.1f + fval * 9.9f;  /* 0.1 … 10 Hz */
            effects_chorus_set_speed(hz);
            effects_tremolo_set_speed(hz * 0.5f);
        }
        break;

    case PARAM_FILTER_CUTOFF:
        /* Phaser depth (maps to filter-like sweep) */
        effects_phaser_set_depth(fval);
        /* Also set vibrato intensity for filter-like modulation */
        effects_vibrato_set_intensity(fval * 0.5f);
        break;

    case PARAM_FILTER_RES:
        /* Phaser feedback → resonance-like effect */
        effects_phaser_set_feedback(fval * 0.95f);
        break;

    default:
        break;
    }
}

#ifdef __cplusplus
}
#endif
