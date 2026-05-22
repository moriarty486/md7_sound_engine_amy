/*
 * Copyright (c) 2022 Marcel Licence
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/**
 * @file easySynth.h
 * @author Marcel Licence (ported to ESP-IDF by moriarty486)
 * @date 17.12.2021
 *
 * @brief   Polyphonic synthesizer module (ported to ESP-IDF from Arduino)
 *
 * Implementation of a simple polyphonic synthesizer module
 * - supports polyphony (configurable max voices & oscillators)
 * - ADSR envelopes for velocity and filter
 * - Per-voice resonant filters
 * - Main stereo filter
 * - LFO modulation and pitch bend
 * - Wavetable-based oscillator with 7 waveforms
 */

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Param indices for EasySynth_SetParam function
 */
#define EASYSYNTH_PARAM_VEL_ENV_ATTACK   0
#define EASYSYNTH_PARAM_VEL_ENV_DECAY    1
#define EASYSYNTH_PARAM_VEL_ENV_SUSTAIN  2
#define EASYSYNTH_PARAM_VEL_ENV_RELEASE  3
#define EASYSYNTH_PARAM_FIL_ENV_ATTACK   4
#define EASYSYNTH_PARAM_FIL_ENV_DECAY    5
#define EASYSYNTH_PARAM_FIL_ENV_SUSTAIN  6
#define EASYSYNTH_PARAM_FIL_ENV_RELEASE  7

#define EASYSYNTH_PARAM_MAIN_FILT_CUTOFF     10
#define EASYSYNTH_PARAM_MAIN_FILT_RESO       11
#define EASYSYNTH_PARAM_VOICE_FILT_RESO      12
#define EASYSYNTH_PARAM_VOICE_NOISE_LEVEL    13

#define EASYSYNTH_PARAM_PITCH_BEND_RANGE     14
#define EASYSYNTH_PARAM_MODULATION_SPEED     15
#define EASYSYNTH_PARAM_MODULATION_PITCH     16

void EasySynth_Init(float sampleRate);
void EasySynth_NoteOn(uint8_t ch, uint8_t note, float vel);
void EasySynth_Process(float *left, float *right, uint32_t len);
void EasySynth_NoteOff(uint8_t ch, uint8_t note);
void EasySynth_PitchBend(uint8_t ch, float bend);
void EasySynth_ModulationWheel(uint8_t ch, float value);
void EasySynth_SetParam(uint8_t slider, float value);
void EasySynth_SetWaveForm(uint8_t waveform, float value);
void EasySynth_AllNotesOff(void);

#ifdef __cplusplus
}
#endif