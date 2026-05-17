/*
 * ml_synth_bridge.h — C-compatible bridge to the ML_EPiano engine (C++)
 *
 * This header exposes a pure-C API that uart_slave_c.c can call.
 * The implementation (ml_synth_bridge.cpp) forwards calls to the
 * ML_EPiano instance (self-generated electric piano synthesis).
 *
 * Based on the ml_epiano_example approach — no SF2/sampler loading required.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

/* Forward declare ML_EPiano for the accessor */
#ifdef __cplusplus
class ML_EPiano;
#else
typedef struct ML_EPiano ML_EPiano;
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Trigger a Note-On event on the epiano engine.
 * @param note     MIDI note number (0-127)
 * @param velocity MIDI velocity (0-127)
 */
void ml_synth_note_on(uint8_t note, uint8_t velocity);

/**
 * Trigger a Note-Off event on the epiano engine.
 * @param note     MIDI note number (0-127)
 * @param velocity Release velocity (may be 0)
 */
void ml_synth_note_off(uint8_t note, uint8_t velocity);

/**
 * Set an epiano parameter.
 * @param param_id  Parameter ID (see PARAM_* in uart_protocol_slave.h)
 * @param value     Parameter value
 */
void ml_synth_set_param(uint8_t param_id, uint8_t value);

/**
 * Immediately stop all sounding notes (panic).
 */
void ml_synth_all_notes_off(void);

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
 * Return a pointer to the global ML_EPiano instance.
 * Used by the audio processing loop to render audio.
 */
ML_EPiano *ml_synth_get_epiano(void);

#ifdef __cplusplus
}
#endif
