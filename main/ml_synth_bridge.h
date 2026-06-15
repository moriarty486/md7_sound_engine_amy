/*
 * ml_synth_bridge.h — C-compatible bridge to synthesis engines
 *
 * Exposes a pure-C API that uart_slave_c.c can call.
 * Routes audio rendering to one of five engines:
 *   - MultiSawSynth  (C-style) — Rich detuned saw for aggressive sounds
 *   - ML_EPiano      (class)   — Rhodes physical model with extensive
 *                                timbre shaping via curves/damping/modulation
 *   - EasySynth      (custom)  — Polyphonic wavetable synth
 *   - Organ          (C-style) — Tonewheel organ with drawbar control
 *   - FmSynth        (C-style) — 4-operator YM2612-style FM synthesis
 *
 * All 22 sound effects (see uart_protocol_slave.h sound_fx_t enum) are
 * selectable via ml_synth_set_sound_fx(), and convenience macros combine
 * sound selection + note triggering in a single call.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

/* Forward declare C++ classes */
#ifdef __cplusplus
class ML_EPiano;
#else
typedef struct ML_EPiano ML_EPiano;
#endif

/* Include sound effect IDs for macro definitions */
#include "uart_protocol_slave.h"

/* Engine type exposed for audio-loop dispatch */
typedef enum {
    ENGINE_MULTISAW  = 0,
    ENGINE_EPIANO    = 1,
    ENGINE_EASYSYNTH = 2,
    ENGINE_ORGAN     = 3,
    ENGINE_FMSYNTH   = 4,
    ENGINE_SAMPLER   = 5,
    ENGINE_COUNT
} synth_engine_t;

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Initialize both synth engines with the default sound preset.
 * Must be called once at boot, before any note events.
 */
void ml_synth_init(void);

/**
 * Trigger a Note-On event on the active engine.
 * @param note     MIDI note number (0-127)
 * @param velocity MIDI velocity (0-127)
 */
void ml_synth_note_on(uint8_t note, uint8_t velocity);

/**
 * Trigger a Note-Off event on the active engine.
 * @param note     MIDI note number (0-127)
 * @param velocity Release velocity (may be 0)
 */
void ml_synth_note_off(uint8_t note, uint8_t velocity);

/**
 * Set a parameter on the active engine.
 * @param param_id  Parameter ID (see PARAM_* in uart_protocol_slave.h)
 * @param value     Parameter value
 */
void ml_synth_set_param(uint8_t param_id, uint8_t value);

/**
 * Immediately stop all sounding notes on all engines (panic).
 */
void ml_synth_all_notes_off(void);

/**
 * Sustain pedal (MIDI CC64).  When ON, NoteOff events are deferred —
 * notes continue ringing until sustain is released.
 * @param on  true = pedal down (sustain), false = pedal up
 */
void ml_synth_set_sustain(bool on);

/**
 * Select a sound effect engine by ID (see sound_fx_t enum).
 * Switches the active engine and loads the appropriate preset.
 * @param fx_id  Sound effect ID (SOUND_FX_* enum values)
 */
void ml_synth_set_sound_fx(uint8_t fx_id);

/**
 * Set a parameter on the active engine (generic slider 0-127 range).
 * Only valid for ENGINE_EASYSYNTH; mapped to EasySynth_SetParam internals.
 * @param slider  Slider index (0-5 correspond to engine params)
 * @param value   Value 0-127
 */
void ml_synth_set_engine_param(uint8_t slider, uint8_t value);

/**
 * Return the currently active engine type.
 * The audio processing loop uses this to dispatch rendering.
 */
synth_engine_t ml_synth_get_active_engine(void);

/**
 * Set the global octave shift (-2 … +2).
 * Applied automatically in ml_synth_note_on() — the MIDI note is
 * shifted by octave * 12 before being dispatched to the active engine.
 * Clamped to keep the resulting note within 0–127.
 *
 * @param octave  Signed octave shift (-2 to +2)
 * @return        The octave value that was actually set
 */
int8_t ml_synth_set_octave(int8_t octave);

/**
 * Get the current octave shift value.
 */
int8_t ml_synth_get_octave(void);

/**
 * Render one audio buffer through the active engine.
 * @param left   Left-channel output buffer (float, SAMPLE_BUFFER_SIZE)
 * @param right  Right-channel output buffer (float, SAMPLE_BUFFER_SIZE)
 * @param len    Number of samples in each buffer
 */
void ml_synth_process(float *left, float *right, int len);

/**
 * Return an estimated CPU load percentage (0-100).
 * The audio task should update this periodically.
 */
uint8_t ml_synth_get_cpu_load_pct(void);

/**
 * Return whether an audio underrun occurred since the last status poll.
 */
bool ml_synth_get_underrun(void);

/**
 * Accessor: return a pointer to the global ML_EPiano instance.
 * Kept for backward-compatibility with existing audio-loop code.
 */
ML_EPiano *ml_synth_get_epiano(void);

/* ═══════════════════════════════════════════════════════════════
 *  Convenience macros: combine sound-fx selection + note_on in one line
 *
 *  Usage example:
 *    ML_NOTE_SAW(60, 100);        // play middle C with Saw wave at full velocity
 *    ML_NOTE_FM_BELL(72, 80);     // play C6 with Bell timbre
 *    ML_NOTE_PIANO(48, 64);       // play C4 with Piano
 *
 *  Each macro calls both:
 *    1. ml_synth_set_sound_fx() — switch to the given sound engine
 *    2. ml_synth_note_on()      — fire the note
 *
 *  NOTE: Changing sound engines silences all currently-sounding notes
 *        on the old engine.  For polyphonic multi-timbral use, call
 *        ml_synth_set_sound_fx() once before a phrase and then use
 *        plain ml_synth_note_on/off for each note.
 * ═══════════════════════════════════════════════════════════════ */

/* ── MultiSawSynth: oscillator-based ──────────────── */
#define ML_NOTE_SAW(note, vel)      do { ml_synth_set_sound_fx(SOUND_FX_MULTISAW_SAW);      ml_synth_note_on((note), (vel)); } while(0)
#define ML_NOTE_SINE(note, vel)     do { ml_synth_set_sound_fx(SOUND_FX_MULTISAW_SINE);     ml_synth_note_on((note), (vel)); } while(0)
#define ML_NOTE_TRIANGLE(note, vel) do { ml_synth_set_sound_fx(SOUND_FX_MULTISAW_TRIANGLE); ml_synth_note_on((note), (vel)); } while(0)
#define ML_NOTE_SQUARE(note, vel)   do { ml_synth_set_sound_fx(SOUND_FX_MULTISAW_SQUARE);   ml_synth_note_on((note), (vel)); } while(0)

/* ── FmSynth: 4-op YM2612-style FM ───────────────── */
#define ML_NOTE_FM_EPIANO(note, vel) do { ml_synth_set_sound_fx(SOUND_FX_FMSYNTH_EPIANO); ml_synth_note_on((note), (vel)); } while(0)
#define ML_NOTE_FM_BELL(note, vel)   do { ml_synth_set_sound_fx(SOUND_FX_FMSYNTH_BELL);   ml_synth_note_on((note), (vel)); } while(0)


/* ── ML_EPiano: physical-model timbres ────────────── */
#define ML_NOTE_PIANO(note, vel)      do { ml_synth_set_sound_fx(SOUND_FX_EPIANO_PIANO);      ml_synth_note_on((note), (vel)); } while(0)
#define ML_NOTE_STRINGS(note, vel)    do { ml_synth_set_sound_fx(SOUND_FX_EPIANO_STRINGS);    ml_synth_note_on((note), (vel)); } while(0)
#define ML_NOTE_FLUTE(note, vel)      do { ml_synth_set_sound_fx(SOUND_FX_EPIANO_FLUTE);      ml_synth_note_on((note), (vel)); } while(0)
/* ── EasySynth: wavetable / polyphonic ────────────── */
#define ML_NOTE_BRASS(note, vel)      do { ml_synth_set_sound_fx(SOUND_FX_EASYSYNTH_BRASS);      ml_synth_note_on((note), (vel)); } while(0)
#define ML_NOTE_CLARINET(note, vel)   do { ml_synth_set_sound_fx(SOUND_FX_EASYSYNTH_CLARINET);   ml_synth_note_on((note), (vel)); } while(0)
/* ── ML_EPiano: physical-model ────────────────────── */
#define ML_NOTE_WURLI(note, vel)      do { ml_synth_set_sound_fx(SOUND_FX_EPIANO_WURLI);      ml_synth_note_on((note), (vel)); } while(0)
#define ML_NOTE_VOX_AHH(note, vel)    do { ml_synth_set_sound_fx(SOUND_FX_EPIANO_VOX_AHH);    ml_synth_note_on((note), (vel)); } while(0)
/* ── EasySynth ────────────────────────────────────── */
#define ML_NOTE_VIBRAPHONE(note, vel) do { ml_synth_set_sound_fx(SOUND_FX_EASYSYNTH_VIBRAPHONE); ml_synth_note_on((note), (vel)); } while(0)
/* ── ML_EPiano ────────────────────────────────────── */
#define ML_NOTE_ACOUSTIC(note, vel)   do { ml_synth_set_sound_fx(SOUND_FX_EPIANO_ACOUSTIC);   ml_synth_note_on((note), (vel)); } while(0)
/* ── EasySynth ────────────────────────────────────── */
#define ML_NOTE_HARP(note, vel)       do { ml_synth_set_sound_fx(SOUND_FX_EASYSYNTH_HARP);       ml_synth_note_on((note), (vel)); } while(0)
/* ── ML_EPiano ────────────────────────────────────── */
#define ML_NOTE_HUMMING(note, vel)    do { ml_synth_set_sound_fx(SOUND_FX_EPIANO_HUMMING);    ml_synth_note_on((note), (vel)); } while(0)

/* ── MultiSawSynth: aggressive / percussive ───────── */
#define ML_NOTE_ROBBO(note, vel)      do { ml_synth_set_sound_fx(SOUND_FX_MULTISAW_ROBBO);   ml_synth_note_on((note), (vel)); } while(0)
#define ML_NOTE_SHUTTER(note, vel)    do { ml_synth_set_sound_fx(SOUND_FX_MULTISAW_SHUTTER); ml_synth_note_on((note), (vel)); } while(0)

/* ── MultiSawSynth: hybrid layers ─────────────────── */
#define ML_NOTE_JUNO_POLY(note, vel) do { ml_synth_set_sound_fx(SOUND_FX_MULTISAW_JUNO_POLY); ml_synth_note_on((note), (vel)); } while(0)
/* ── ML_EPiano ────────────────────────────────────── */
#define ML_NOTE_OCEAN_PAD(note, vel) do { ml_synth_set_sound_fx(SOUND_FX_EPIANO_OCEAN_PAD); ml_synth_note_on((note), (vel)); } while(0)
/* ── MultiSawSynth ────────────────────────────────── */
#define ML_NOTE_SAWSQUARE(note, vel) do { ml_synth_set_sound_fx(SOUND_FX_MULTISAW_SAWSQUARE); ml_synth_note_on((note), (vel)); } while(0)

/* ── Organ: tonewheel drawbar engine ───────────── */
#define ML_NOTE_ORGAN_JAZZ(note, vel) do { ml_synth_set_sound_fx(SOUND_FX_ORGAN_JAZZ); ml_synth_note_on((note), (vel)); } while(0)
#define ML_NOTE_ORGAN_FULL(note, vel) do { ml_synth_set_sound_fx(SOUND_FX_ORGAN_FULL); ml_synth_note_on((note), (vel)); } while(0)
#define ML_NOTE_ORGAN_SOFT(note, vel) do { ml_synth_set_sound_fx(SOUND_FX_ORGAN_SOFT); ml_synth_note_on((note), (vel)); } while(0)

#ifdef __cplusplus
}
#endif