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

/* ── UART frame constants (shared with all boards) ── */
#include "uart_frame.h"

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
#define CMD_SET_SOUND_FX       0x3C  /* + sound_fx_lo(1) + sound_fx_hi(1) — select sound effect (0-257) */
#define CMD_KEYPRESS_BITS      0x3D  /* + mask_lo(1) + mask_hi(1) — 12-bit keypress bitmask for low‑latency scan‑rate updates */
#define CMD_BTN_EVENT          0x3E  /* Board C→A: + btn_id(1) + state(1) */
#define CMD_SET_SPEAKER_VOL     0x3F  /* + vol_pct(1): speaker output volume 0-100 */
#define CMD_SET_HP_VOL          0x40  /* + vol_pct(1): headphone output volume 0-100 */

/* ── SD Card / Sampler File Ops ───────────────── */
#define CMD_SD_LIST             0x41  /* Board A→C: request file listing */
#define CMD_SD_LOAD             0x42  /* Board A→C: + bank(1)+preset_idx(1)+fname_len(1)+fname(N) */
#define CMD_SD_UNLOAD           0x63  /* Board A→C: + bank(1) — unload WAV bank (frees file+buffers) */
#define CMD_SD_LIST_RESP        0x43  /* Board C→A: file listing entry */
#define CMD_SD_LOAD_RESP        0x44  /* Board C→A: + bank(1)+result(1)+preset_cnt(1)+name_len(1)+name(N)+[pN_len(1)+pN_name(N)...] */
#define CMD_SD_LIST_PRESETS     0x45  /* Board A→C: + fname_len(1)+fname(N) — list presets in SF2 */
#define CMD_SD_LIST_PRESETS_RESP 0x46 /* Board C→A: + total(1)+[file_idx(1)+name_len(1)+name(N)...] */
#define CMD_SET_SUSTAIN        0x47  /* Board A→C: + pedal(1): 0=off, 1=on */

/* ── Drum & Sequencer Commands ────────────────── */
#define CMD_DRUM_NOTE          0x48  /* Board A→C: + drum_note(1) + velocity(1) */
#define CMD_SEQUENCER_RUN      0x49  /* Board A→C: + run(1): 0=stop, 1=play */
#define CMD_SEQUENCER_CLEAR    0x4A  /* Board A→C: clear all sequencer events */
#define CMD_BEAT_PULSE         0x4B  /* Board C→A: + step(1) + total_steps(1) — beat sync pulse */
#define CMD_DRUMS_ON           0x4C  /* Board A→C: restore drum voices (no data) */
#define CMD_PITCH_BEND         0x4D  /* Board A→C: + bend_lo(1) + bend_hi(1) — 14-bit pitch bend, centre=8192 */
#define CMD_SET_PATTERN_LEN    0x4E  /* Board A→C: + len(1) — beat hook pattern length */
#define CMD_UART_TEST          0x50  /* Board A→C: + seq(2) + payload(N) — echo back as CMD_UART_TEST_ACK */
#define CMD_UART_TEST_ACK      0x51  /* Board C→A: + seq(2) + payload(N) — test echo reply */
#define CMD_HP_STATUS          0x52  /* Board C→A: + plugged(1): 1=HP plugged, 0=speaker */
#define CMD_SET_USB_AUDIO      0x53  /* Board A→C: + enabled(1), persist and reboot into USB role */
#define CMD_SET_USB_VOL        0x54  /* Board A→C: + vol_pct(1): USB speaker volume 0-100 */
#define CMD_DJ_LOAD            0x55  /* Board A→C: + deck(1)+fname_len(1)+fname(N) */
#define CMD_DJ_TRANSPORT       0x56  /* Board A→C: + deck(1)+playing(1) */
#define CMD_DJ_MIX             0x57  /* Board A→C: + param(1)+value(1), value 0-100 */
#define CMD_DJ_SCRUB           0x58  /* Board A→C: + deck(1)+signed_delta_cdeg(2) */
#define CMD_DJ_RATE            0x5A  /* Board A→C: + deck(1)+signed_rate_permille(2)
                                      * 1000 = 33 1/3 RPM, negative = reverse,
                                      * 0 = stop (position retained) */
#define CMD_DJ_POS             0x5B  /* Board A→C: + deck(1)+signed_delta_cdeg(4) */
#define CMD_DJ_STATUS          0x59  /* A→C request; C→A active mask + frame progress */
#define CMD_USB_HEADSET_REPORT 0x5A  /* Board C→A: len(1)+raw HID report+USB volume(1) */
#define CMD_VU_STREAM          0x5C  /* Board A→C: + enabled(1) — start/stop the 30 Hz VU feed */
#define CMD_VU_LEVEL           0x5D  /* Board C→A: + level(1): AMY output peak 0-100 (log-mapped) */
#define CMD_WAVE_STREAM        0x5E  /* Board A→C: + enabled(1) — start/stop the 30 Hz waveform feed */
#define CMD_WAVE_DATA          0x5F  /* Board C→A: 128 signed 8-bit samples (left ch, trigger-aligned) */
#define CMD_SAMPLER_MODE       0x60  /* Board A→C: + enabled(1) + bank(1): 0xFF = last loaded SD WAV.
                                      * While enabled, note on/off play the file-backed PCM
                                      * sample (pitched from C4) instead of the AMY patch */
#define CMD_SAMPLER_KIT        0x61  /* Board A→C: + 13 bytes: WAV bank per key (C4..B4, C-HIGH);
                                      * 0xFF = default bank from CMD_SAMPLER_MODE */

#define DJ_MIX_CROSSFADER      0x00
#define DJ_MIX_MASTER          0x01
#define DJ_MIX_EQ_TILT         0x02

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
#define PARAM_VIBRATO            0x0E  /* 0 = off, else vibrato depth */
#define PARAM_ADSR_ATTACK        0x0F
#define PARAM_ADSR_DECAY         0x10
#define PARAM_ADSR_SUSTAIN       0x11
#define PARAM_ADSR_RELEASE       0x12
#define PARAM_FILTER_TYPE        0x13  /* 0=LP12, 1=LP24, 2=BP, 3=HP */
#define PARAM_FILTER_ENV         0x14  /* eg0 → cutoff depth, 0-127 */
#define PARAM_FILTER_KBD         0x15  /* key tracking, 0-127 */
#define PARAM_FILTER_MOD         0x16  /* LFO → cutoff depth, 0-127 */

/* ── Sound Effect IDs (for CMD_SET_SOUND_FX) ─────── */
/*  0-127: Juno-6 patches
 * 128-255: DX7 FM patches
 *     256: dpwe piano (partials engine)
 *     257: amyboard default
 * See amy/patches.h for the full list. */
#define NUM_PATCHES             258
