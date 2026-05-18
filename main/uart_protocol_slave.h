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
#define CMD_NOTES_STATE        0x3B  /* + count(1) + [note(1)+velocity(1)]*N — batch snapshot of all held notes */
#define CMD_SET_SOUND_FX       0x3C  /* + sound_fx_id(1) — select sound effect engine */
#define CMD_ACK_NOTES_STATE    0xFC  /* Board C → A: ack for CMD_NOTES_STATE batch */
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
    /* Analog — oscillator-based */
    SOUND_FX_ANALOG_SAW        = 0,
    SOUND_FX_ANALOG_SINE       = 1,
    SOUND_FX_ANALOG_TRIANGLE   = 2,
    SOUND_FX_ANALOG_SQUARE     = 3,
    /* FM — 4-op FM synthesis */
    SOUND_FX_FM_EPIANO         = 4,
    SOUND_FX_FM_BELL           = 5,
    /* Sample — wavetable / epiano approximations */
    SOUND_FX_SAMPLE_PIANO      = 6,
    SOUND_FX_SAMPLE_STRINGS    = 7,
    SOUND_FX_HYBRID_JUNO_POLY  = 8,
    SOUND_FX_SAMPLE_FLUTE      = 9,
    SOUND_FX_SAMPLE_BRASS      = 10,
    SOUND_FX_HYBRID_OCEAN_PAD  = 11,
    SOUND_FX_SAMPLE_CLARINET   = 12,
    SOUND_FX_SAMPLE_WURLI      = 13,
    SOUND_FX_SAMPLE_VOX_AHH    = 14,
    SOUND_FX_SAMPLE_VIBRAPHONE = 15,
    SOUND_FX_SAMPLE_ACOUSTIC   = 16,
    SOUND_FX_SAMPLE_HARP       = 17,
    SOUND_FX_SAMPLE_HUMMING    = 18,
    SOUND_FX_SAMPLE_ROBBO      = 19,
    SOUND_FX_SAMPLE_SHUTTER    = 20,
    SOUND_FX_HYBRID_SAWSQUARE  = 21,
    SOUND_FX_COUNT
} sound_fx_t;
