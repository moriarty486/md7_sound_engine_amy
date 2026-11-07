/*
 * i2c_protocol.h — shared across all three ESP32 projects
 * Multi-ESP32 Synthesizer Communication Protocol
 *
 * This file defines the I²C address map, command codes, parameter IDs,
 * and enumerations used by Board A (Master), Board B (Motor Controller),
 * and Board C (Sound Engine).
 */
#pragma once

#include <stdint.h>

/* ── I²C Addresses ─────────────────────────────── */
#define I2C_ADDR_DISPLAY      0x08   /* Board A (master) */
#define I2C_ADDR_MOTOR        0x09   /* Board B */
#define I2C_ADDR_AUDIO        0x0A   /* Board C */
#define I2C_ADDR_AS5600       0x36   /* Magnetic encoder */

/* ── Heartbeat/Ping Command ────────────────────── */
#define CMD_PING              0xFF   /* Heartbeat ping (no response needed) */

/* ── Board A → Board B Commands ────────────────── */
#define CMD_SET_MOTOR_ANGLE    0x10  /* + motor(1) + angle_hi(1) + angle_lo(1) */
#define CMD_READ_MOTOR_ANGLE   0x11  /* + motor(1) → angle_hi + angle_lo */
#define CMD_SET_MOTOR_MODE     0x12  /* + motor(1) + mode(1) */
#define CMD_SET_MOTOR_TORQUE   0x13  /* + motor(1) + torque(1) */
#define CMD_SET_MOTOR_DETENTS  0x14  /* + motor(1) + detents(1) */
#define CMD_READ_BOTH_ANGLES   0x15  /* → m0_hi + m0_lo + m1_hi + m1_lo */

/* ── Board A → Board C Commands ────────────────── */
#define CMD_NOTE_ON            0x30  /* + note(1) + velocity(1) */
#define CMD_NOTE_OFF           0x31  /* + note(1) */
#define CMD_SELECT_PRESET      0x32  /* + preset(1) */
#define CMD_SET_PARAM          0x33  /* + param_id(1) + value(1) */
#define CMD_SET_BPM            0x34  /* + bpm_hi(1) + bpm_lo(1) */
#define CMD_PLAY_CHORD         0x35  /* + root(1) + quality(1) */
#define CMD_SET_OCTAVE         0x36  /* + octave(1) [signed] */
#define CMD_REQ_STATUS         0x37  /* → 7 bytes status */
#define CMD_LOOPER_CTL         0x38  /* + track(1) + action(1) */
#define CMD_SET_DRUM_PATTERN   0x39  /* + pattern(1) */
#define CMD_ALL_NOTES_OFF      0x3A  /* panic */
#define CMD_SET_SPEAKER_VOL     0x3F  /* + vol_pct(1): speaker volume 0-100 */
#define CMD_SET_HP_VOL          0x40  /* + vol_pct(1): headphone volume 0-100 */
#define CMD_HP_STATUS           0x52  /* Board C→A: + plugged(1): 1=HP plugged, 0=speaker */
#define CMD_SET_USB_AUDIO       0x53  /* Board A→C: + enabled(1), persist and reboot into USB role */
#define CMD_SET_USB_VOL         0x54  /* Board A→C: + vol_pct(1): USB speaker volume 0-100 */
#define CMD_SET_MIC_VOL         0x76  /* Board A→C: + gain_pct(1): USB mic input gain 0-100 */
#define CMD_SLOT_PITCH_SET      0x77  /* Board A→C: +slot(2)+semi(1)+cents(1) — base pitch tune (JSON) */
#define CMD_SLOT_PITCH_SET_RESP 0x78  /* Board C→A: +slot(2)+ok(1) */
#define CMD_SLOT_PATCH_ARM      0x79  /* Board A→C: +slot(2) — decode the slot's WAV into a RAM PCM
                                       * preset and arm the patch sampler (user patch 1024, synth 3) */
#define CMD_SLOT_PATCH_ARM_RESP 0x7A  /* Board C→A: +slot(2)+ok(1) */
#define CMD_SEQ_NOTE            0x7B  /* Board A→C: +step(1)+pattern_len(1)+note(1)+vel(1)
                                       * +dur_steps(1)+target(1)+tag(1)+tag_off(1) — schedule a
                                       * sequencer-page note (target: 0=GM drums, 1=current melodic,
                                       * 2=WAV patch sampler). dur_steps=0 → no note-off (drums). */
/* ── Sequencer track channels (4-track sequencer) ── */
#define CMD_SEQ_TRK_SETUP       0x80
#define CMD_SEQ_TRK_KIT         0x81
#define CMD_SEQ_TRK_NOTE        0x82
#define CMD_SEQ_TRK_PARAM       0x83
#define CMD_LOOPER_VOICE_NOTE   0x87  /* + voice(1) + drum_note(1) + vel(1) */
#define CMD_LOOPER_VOICE_FX     0x88  /* + voice(1) + pan(1) + pitch(1, +24 = 0) */
#define CMD_DIAG_CODEC          0x84  /* Board A→C: no payload — factory codec check →
                                       * Board C→A: + ok(1) + 4×{reg(1),val(1)} */
#define CMD_DIAG_TONE           0x85  /* Board A→C: + freq_lo(1)+freq_hi(1)+dur_10ms(1)
                                       * — factory speaker test tone →
                                       * Board C→A: + ok(1)+peak_hi(1)+peak_lo(1)+usb(1) */
#define CMD_DIAG_SD             0x86  /* Board A→C: + size_kb(1, 0 = default) — factory
                                       * SD read/write speed test → Board C→A:
                                       * + mounted(1)+ok(1)+wr_kbps(2)+rd_kbps(2)
                                       * + size_kb(2)+verified(1)+free_mb(2) */

/* ── Sequencer track channel enums ─────────────── */
#define SEQ_TRK_COUNT     4
#define SEQ_TRK_KEYS      13

typedef enum {
    SEQ_TRACK_NOTES = 0,
    SEQ_TRACK_SAMPLER = 1,
    SEQ_TRACK_OFF = 0xFF
} seq_track_type_t;

typedef enum {
    SEQ_KIT_NONE = 0,
    SEQ_KIT_WAV  = 1,
    SEQ_KIT_DRUM = 2
} seq_kit_kind_t;

typedef enum {
    SEQ_TRK_PARAM_ATK = 0,
    SEQ_TRK_PARAM_LPF = 1,
    SEQ_TRK_PARAM_HPF = 2,
    SEQ_TRK_PARAM_PITCH = 3,
    SEQ_TRK_PARAM_REL = 4,
    SEQ_TRK_PARAM_PAN = 5,
    SEQ_TRK_PARAM_VOL = 6
} seq_trk_param_t;
#define CMD_PITCH_BEND          0x4D  /* Board A→C: + bend_lo(1) + bend_hi(1) — 14-bit pitch bend, centre=8192 */
#define CMD_SET_PATTERN_LEN     0x4E  /* Board A→C: + len(1) — beat hook pattern length */

/* ── SD Card / Sampler File Ops ───────────────── */
#define CMD_SD_LIST             0x41  /* Board A→C: + [path_len(1)+path(N)] relative dir
                                       * (no payload = card root); dirs flagged 0x04 */
#define CMD_SD_MAKE_TEST        0x62  /* Board A→C: no payload — debug: create testdir +
                                       * small test WAVs on the SD card (browser tests) */
#define CMD_SD_LOAD             0x42  /* Board A→C: + bank(1) + filename(N) load sample */
#define CMD_SD_LIST_RESP        0x43  /* Board C→A: file listing entry (see sd_card_bridge.h) */
#define CMD_SD_LOAD_RESP        0x44  /* Board C→A: + bank(1) + result(1) + name(N) loaded confirmation */

/* ── Enums ──────────────────────────────────────── */
typedef enum {
    PRESET_ANALOG = 0,
    PRESET_FM,
    PRESET_SAMPLER
} sound_preset_t;

typedef enum {
    MOTOR_MODE_DETENT = 0,
    MOTOR_MODE_FREE_SPIN,
    MOTOR_MODE_SPRING_RETURN,
    MOTOR_MODE_END_STOP
} motor_mode_t;

typedef enum {
    LOOPER_RECORD = 0,
    LOOPER_PLAY,
    LOOPER_STOP,
    LOOPER_OVERDUB,
    LOOPER_CLEAR
} looper_action_t;

typedef enum {
    PARAM_VOLUME          = 0x00,
    PARAM_FX_TYPE         = 0x01,
    PARAM_FX_MIX          = 0x02,
    PARAM_FX_TIME         = 0x03,
    PARAM_FX_FEEDBACK     = 0x04,
    PARAM_FX_RATE         = 0x05,
    PARAM_FILTER_CUTOFF   = 0x06,
    PARAM_FILTER_RES      = 0x07,
    PARAM_MOTOR0_ASSIGN   = 0x08,
    PARAM_MOTOR1_ASSIGN   = 0x09,
    PARAM_ARP_MODE        = 0x0A,
    PARAM_ARP_OCTAVES     = 0x0B,
    PARAM_VIBRATO         = 0x0E,   /* 0 = off, else vibrato depth */
    PARAM_ADSR_ATTACK     = 0x0F,
    PARAM_ADSR_DECAY      = 0x10,
    PARAM_ADSR_SUSTAIN    = 0x11,
    PARAM_ADSR_RELEASE    = 0x12
} param_id_t;

/* ── Semantic aliases for common effect parameters   */
#define I2C_PARAM_MASTER_VOLUME     PARAM_VOLUME
#define I2C_PARAM_REVERB            PARAM_FX_MIX        /* wet/dry for reverb */
#define I2C_PARAM_CHORUS            PARAM_FX_RATE       /* chorus rate */
#define I2C_PARAM_DELAY             PARAM_FX_TIME       /* delay time */
#define I2C_PARAM_FILTER_CUTOFF     PARAM_FILTER_CUTOFF
#define I2C_PARAM_FILTER_RESONANCE  PARAM_FILTER_RES

typedef enum {
    ASSIGN_FILTER_CUTOFF  = 0,
    ASSIGN_FILTER_RES,
    ASSIGN_FX_MIX,
    ASSIGN_FX_TIME,
    ASSIGN_VOLUME,
    ASSIGN_BPM,
    ASSIGN_ARP_RATE,
    ASSIGN_NONE
} motor_assign_t;

typedef enum {
    CHORD_MAJOR = 0,
    CHORD_MINOR,
    CHORD_DIM,
    CHORD_AUG
} chord_quality_t;

typedef enum {
    EFFECT_REVERB = 0,
    EFFECT_DELAY,
    EFFECT_CHORUS,
    EFFECT_FILTER,
    EFFECT_TREMOLO,
    EFFECT_FLANGER
} effect_type_t;
