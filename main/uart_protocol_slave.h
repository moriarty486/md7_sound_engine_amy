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

/* ── SD Card / Sampler File Ops ───────────────── */
#define CMD_SD_LIST             0x41  /* Board A→C: request file listing */
#define CMD_SD_LOAD             0x42  /* Board A→C: + bank(1)+preset_idx(1)+fname_len(1)+fname(N) */
#define CMD_SD_LIST_RESP        0x43  /* Board C→A: file listing entry */
#define CMD_SD_LOAD_RESP        0x44  /* Board C→A: + bank(1)+result(1)+preset_cnt(1)+name_len(1)+name(N)+[pN_len(1)+pN_name(N)...] */
#define CMD_SD_LIST_PRESETS     0x45  /* Board A→C: + fname_len(1)+fname(N) — list presets in SF2 */
#define CMD_SD_LIST_PRESETS_RESP 0x46 /* Board C→A: + total(1)+[file_idx(1)+name_len(1)+name(N)...] */
#define CMD_SET_SUSTAIN        0x47  /* Board A→C: + pedal(1): 0=off, 1=on */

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
#define PARAM_SUSTAIN            0x0D  /* 0=off, 1-127=on — piano-style sustain pedal */

/* ── Sound Effect IDs (for CMD_SET_SOUND_FX) ─────── */
typedef enum {
    /* ── MultiSawSynth: detuned analog oscillator stack (5) ── */
    SOUND_FX_MULTISAW_SAW        = 0,   /* bright, buzzy saw */
    SOUND_FX_MULTISAW_JUNO_POLY  = 1,   /* wide chorus pad */
    SOUND_FX_MULTISAW_ROBBO      = 2,   /* punchy bass with sub */
    SOUND_FX_MULTISAW_SAWSQUARE  = 3,   /* layered saw+square */
    SOUND_FX_MULTISAW_SHUTTER    = 4,   /* percussive noise hit */

    /* ── EasySynth: wavetable polyphonic (8) ── */
    SOUND_FX_EASYSYNTH_VIBRAPHONE = 5,  /* triangle, bell-like */
    SOUND_FX_EASYSYNTH_BRASS     = 6,   /* saw, bright attack */
    SOUND_FX_EASYSYNTH_CLARINET  = 7,   /* pulse, woodwind */
    SOUND_FX_EASYSYNTH_HARP      = 8,   /* square, plucked */
    SOUND_FX_EASYSYNTH_STRINGS   = 9,   /* saw, slow pad */
    SOUND_FX_EASYSYNTH_LEAD      = 10,  /* saw, fast attack */
    SOUND_FX_EASYSYNTH_FLUTE     = 11,  /* sine, breathy */
    SOUND_FX_EASYSYNTH_ORGAN     = 12,  /* pulse, hollow */

    /* ── ML_EPiano: physical-model timbres (6) ── */
    SOUND_FX_EPIANO_PIANO        = 13,  /* upright piano */
    SOUND_FX_EPIANO_WURLI        = 14,  /* Wurlitzer electric */
    SOUND_FX_EPIANO_STRINGS      = 15,  /* orchestral strings */
    SOUND_FX_EPIANO_VOX_AHH      = 16,  /* choir vocal pad */
    SOUND_FX_EPIANO_OCEAN_PAD    = 17,  /* ambient wash */
    SOUND_FX_EPIANO_ACOUSTIC     = 18,  /* guitar-like */

    /* ── FmSynth: 4-op FM (8) ── */
    SOUND_FX_FMSYNTH_EPIANO      = 19,  /* DX7 E.Piano */
    SOUND_FX_FMSYNTH_BELL        = 20,  /* bright bell */
    SOUND_FX_FMSYNTH_BRASS       = 21,  /* brass section */
    SOUND_FX_FMSYNTH_BASS        = 22,  /* FM bass */
    SOUND_FX_FMSYNTH_STRINGS     = 23,  /* string ensemble */
    SOUND_FX_FMSYNTH_LEAD        = 24,  /* synth lead */
    SOUND_FX_FMSYNTH_ORGAN       = 25,  /* pipe organ */
    SOUND_FX_FMSYNTH_STEELDRUM   = 26,  /* steel drum */

    /* ── Organ: tonewheel drawbar (4) ── */
    SOUND_FX_ORGAN_JAZZ          = 27,  /* 888000000 */
    SOUND_FX_ORGAN_FULL          = 28,  /* all drawbars */
    SOUND_FX_ORGAN_SOFT          = 29,  /* flute 808000000 */
    SOUND_FX_ORGAN_PERC          = 30,  /* 888 + percussion */

    /* ── Sampler: multi-sample playback (4) ── */
    SOUND_FX_SAMPLER_BANK_A      = 31,  /* Piano / Chromatic */
    SOUND_FX_SAMPLER_BANK_B      = 32,  /* Drums / Percussion */
    SOUND_FX_SAMPLER_BANK_C      = 33,  /* SFX / One-Shots */
    SOUND_FX_SAMPLER_BANK_D      = 34,  /* Custom / User */

    SOUND_FX_COUNT
} sound_fx_t;
