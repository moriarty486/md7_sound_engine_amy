/*
 * uart_protocol_slave.h — Protocol definitions for Board C (UART Slave)
 *
 * Mirror of the shared i2c_protocol.h from Board A.
 * Both files must stay in sync.
 */
#pragma once

#include <stdint.h>

/* ── Legacy I²C addresses (retained for reference) ──── */
#define I2C_ADDR_DISPLAY      0x08   /* Board A (master) */
#define I2C_ADDR_MOTOR        0x09   /* Board B */
#define I2C_ADDR_AUDIO        0x0A   /* Board C */
#define I2C_ADDR_AS5600       0x36   /* Magnetic encoder */

/* ── UART frame constants (must match Board A sender) ── */
#define UART_FRAME_SYNC       0xAA
#define UART_FRAME_MAX_DATA   128

/* ── Board A → Board C Commands ────────────────── */
#define CMD_NOTE_ON            0x30  /* + note(1) + velocity(1) */
#define CMD_NOTE_OFF           0x31  /* + note(1) + velocity(1) */
#define CMD_SELECT_PRESET      0x32  /* + preset(1) */
#define CMD_SET_PARAM          0x33  /* + param_id(1) + value(1) */
#define CMD_SET_BPM            0x34  /* + bpm_hi(1) + bpm_lo(1) */
#define CMD_PLAY_CHORD         0x35  /* + root(1) + quality(1) */
#define CMD_SET_OCTAVE         0x36  /* + octave(1) [signed] */
#define CMD_REQ_STATUS         0x37  /* → 7 bytes status */
#define CMD_LOOPER_CTL         0x38  /* + track(1) + action(1) */
#define CMD_SET_DRUM_PATTERN   0x39  /* + pattern(1) */
#define CMD_ALL_NOTES_OFF      0x3A  /* panic */
#define CMD_SET_MUTE            0x3B  /* + mute(1): 0=unmute, 1=mute local notes */
#define CMD_SET_SOUND_FX       0x3C  /* + sound_fx_id(1) — select sound effect engine */
#define CMD_KEYPRESS_BITS      0x3D  /* + mask_lo(1) + mask_hi(1) — 12-bit keypress bitmask for low‑latency scan‑rate updates */
#define CMD_BTN_EVENT          0x3E  /* Board C→A: + btn_id(1) + state(1) */
#define CMD_SET_SPEAKER_VOL     0x3F  /* + vol_pct(1): speaker output volume 0-100 */
#define CMD_SET_HP_VOL          0x40  /* + vol_pct(1): headphone output volume 0-100 */
#define CMD_ACK_KEYPRESS       0xFD  /* Board C → A: ack for note on/off, + note(1) (legacy, deprecated) */
#define CMD_PING               0xFF  /* connection check → PONG */
#define CMD_PONG               0xFE  /* response to PING */

/* ── Parameter IDs (subset used by Board C) ────── */
#define PARAM_VOLUME         0x00
#define PARAM_FX_TYPE        0x01
#define PARAM_FX_MIX         0x02
#define PARAM_FX_TIME        0x03
#define PARAM_FX_FEEDBACK    0x04
#define PARAM_FX_RATE        0x05
#define PARAM_FILTER_CUTOFF      0x06
#define PARAM_FILTER_RES         0x07
#define PARAM_QUICK_DAMP_VALUE   0x08
#define PARAM_QUICK_DAMP_THRES   0x09
#define PARAM_MODULATION_DEPTH   0x0A
#define PARAM_SOUND_C1           0x0B
#define PARAM_SOUND_C2           0x0C

/* ── Sound Effect IDs (for CMD_SET_SOUND_FX) ─────── */
typedef enum {
    /* ── Engine: MultiSawSynth (detuned oscillator stack) ── */
    SOUND_FX_MULTISAW_SAW        = 0,
    SOUND_FX_MULTISAW_SINE       = 1,
    SOUND_FX_MULTISAW_TRIANGLE   = 2,
    SOUND_FX_MULTISAW_SQUARE     = 3,
    /* ── Engine: FmSynth (4-op YM2612-style FM) ── */
    SOUND_FX_FMSYNTH_EPIANO      = 4,
    SOUND_FX_FMSYNTH_BELL        = 5,
    /* ── Engine: ML_EPiano (physical-model timbres) ── */
    SOUND_FX_EPIANO_PIANO        = 6,
    SOUND_FX_EPIANO_STRINGS      = 7,
    /* ── Engine: MultiSawSynth (hybrid patches) ── */
    SOUND_FX_MULTISAW_JUNO_POLY  = 8,
    /* ── Engine: ML_EPiano (physical-model) ── */
    SOUND_FX_EPIANO_FLUTE        = 9,
    /* ── Engine: EasySynth (wavetable / polyphonic) ── */
    SOUND_FX_EASYSYNTH_BRASS     = 10,
    /* ── Engine: ML_EPiano ── */
    SOUND_FX_EPIANO_OCEAN_PAD    = 11,
    /* ── Engine: EasySynth ── */
    SOUND_FX_EASYSYNTH_CLARINET  = 12,
    /* ── Engine: ML_EPiano ── */
    SOUND_FX_EPIANO_WURLI        = 13,
    SOUND_FX_EPIANO_VOX_AHH      = 14,
    /* ── Engine: EasySynth ── */
    SOUND_FX_EASYSYNTH_VIBRAPHONE = 15,
    /* ── Engine: ML_EPiano ── */
    SOUND_FX_EPIANO_ACOUSTIC     = 16,
    /* ── Engine: EasySynth ── */
    SOUND_FX_EASYSYNTH_HARP      = 17,
    /* ── Engine: ML_EPiano ── */
    SOUND_FX_EPIANO_HUMMING      = 18,
    /* ── Engine: MultiSawSynth (aggressive / percussive) ── */
    SOUND_FX_MULTISAW_ROBBO      = 19,
    SOUND_FX_MULTISAW_SHUTTER    = 20,
    SOUND_FX_MULTISAW_SAWSQUARE  = 21,
    /* ── Engine: Organ (tonewheel drawbar engine) ── */
    SOUND_FX_ORGAN_JAZZ          = 22,
    SOUND_FX_ORGAN_FULL          = 23,
    SOUND_FX_ORGAN_SOFT          = 24,
    SOUND_FX_COUNT
} sound_fx_t;
