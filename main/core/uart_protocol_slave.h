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
#define CMD_SD_LIST             0x41  /* Board A→C: + [path_len(1)+path(N)] relative dir
                                       * (no payload = card root); C→A answers with
                                       * CMD_SD_LIST_RESP frames (dirs flagged 0x04) */
#define CMD_SD_LOAD             0x42  /* Board A→C: + bank(1)+preset_idx(1)+fname_len(1)+fname(N) */
#define CMD_SD_UNLOAD           0x63  /* Board A→C: + bank(1) — unload WAV bank (frees file+buffers) */
#define CMD_SD_LIST_RESP        0x43  /* Board C→A: file listing entry */
#define CMD_SD_MAKE_TEST        0x62  /* Board A→C: no payload — debug: create testdir +
                                       * small test WAVs on the SD card (browser tests) */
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
#define CMD_SET_MIC_VOL        0x76  /* Board A→C: + gain_pct(1): USB mic input gain 0-100 */
#define CMD_SLOT_PITCH_SET     0x77  /* Board A→C: +slot(2)+semi(1)+cents(1) — base pitch tune (JSON) */
#define CMD_SLOT_PITCH_SET_RESP 0x78 /* Board C→A: +slot(2)+ok(1) */
#define CMD_SLOT_PATCH_ARM      0x79 /* Board A→C: +slot(2) — decode the slot's WAV into a RAM PCM
                                      * preset and arm the patch sampler (user patch 1024) */
#define CMD_SLOT_PATCH_ARM_RESP 0x7A /* Board C→A: +slot(2)+ok(1) */
#define CMD_SEQ_TRK_SETUP       0x80 /* Board A→C: + track(1) + type(1) + patch_lo(1) + patch_hi(1) */
#define CMD_SEQ_TRK_KIT         0x81 /* Board A→C: + track(1) + 13×{kind(1),val_lo(1),val_hi(1),bank(1)} */
#define CMD_SEQ_TRK_NOTE        0x82 /* Board A→C: + track(1) + on(1) + note(1) + vel(1) */
#define CMD_SEQ_TRK_PARAM       0x83 /* Board A→C: + track(1) + param(1) + value(1) */
#define CMD_LOOPER_VOICE_NOTE   0x87 /* Board A→C: + voice(1) + drum_note(1) + vel(1) */
#define CMD_LOOPER_VOICE_FX     0x88 /* Board A→C: + voice(1) + pan(1) + pitch(1) */
#define CMD_DIAG_CODEC          0x84 /* Board A→C: no payload — factory codec check →
                                      * Board C→A: + ok(1) + 4×{reg(1),val(1)} */
#define CMD_DIAG_TONE           0x85 /* Board A→C: + freq_lo(1)+freq_hi(1)+dur_10ms(1)
                                      * — factory speaker test tone →
                                      * Board C→A: + ok(1)+peak_hi(1)+peak_lo(1)+usb(1) */
#define CMD_DIAG_SD             0x86 /* Board A→C: + size_kb(1, 0 = default) — factory
                                      * SD read/write speed test → Board C→A:
                                      * + mounted(1)+ok(1)+wr_kbps(2)+rd_kbps(2)
                                      * + size_kb(2)+verified(1)+free_mb(2) */
#define CMD_SEQ_NOTE            0x7B /* Board A→C: +step(1)+pattern_len(1)+note(1)+vel(1)
                                      * +dur_steps(1)+target(1)+tag(1)+tag_off(1) — schedule a
                                      * sequencer-page note (target: 0=GM drums, 1=current melodic,
                                      * 2=WAV patch sampler). dur_steps=0 → no note-off (drums). */
#define CMD_DJ_LOAD            0x55  /* Board A→C: + deck(1)+fname_len(1)+fname(N) */
#define CMD_DJ_TRANSPORT       0x56  /* Board A→C: + deck(1)+playing(1) */
#define CMD_DJ_MIX             0x57  /* Board A→C: + param(1)+value(1), value 0-100 */
#define CMD_DJ_SCRUB           0x58  /* Board A→C: + deck(1)+signed_delta_cdeg(2) */
#define CMD_DJ_RATE            0x5A  /* Board A→C: + deck(1)+signed_rate_permille(2)
                                      * 1000 = 33 1/3 RPM, negative = reverse,
                                      * 0 = stop (position retained) */
#define CMD_DJ_POS             0x5B  /* Board A→C: + deck(1)+signed_delta_cdeg(4) */
#define CMD_DJ_STATUS          0x59  /* A→C request; C→A active mask + frame progress */
/* MIDI / USB Out (Board A → C, plus one status reply) */
#define CMD_MIDI_CFG           0x7C  /* + flags(1): bit0 BLE, bit1 USB + channel(1) */
#define CMD_MIDI_HID           0x7D  /* + kind(1) + dx(1,signed) + dy(1,signed)
                                        kind: 0 = scroll, 1 = pointer move   */
#define CMD_MIDI_STATUS_REQ    0x7E  /* Board A→C: request a status frame       */
#define CMD_MIDI_STATUS        0x7F  /* Board C→A: + ble_on(1)+usb_on(1)+
                                        ble_adv(1)+ble_conn(1)+usb_mount(1)+
                                        channel(1)+notes_lo(1)+notes_hi(1)   */

#define CMD_USB_HEADSET_REPORT 0x5A  /* Board C→A: len(1)+raw HID report+USB volume(1) */
#define CMD_VU_STREAM          0x5C  /* Board A→C: + enabled(1) — start/stop the 30 Hz VU feed */
#define CMD_VU_LEVEL           0x5D  /* Board C→A: + level(1): AMY output peak 0-100 (log-mapped) */
#define CMD_WAVE_STREAM        0x5E  /* Board A→C: + enabled(1) — start/stop the 30 Hz waveform feed */
#define CMD_WAVE_DATA          0x5F  /* Board C→A: 128 signed 8-bit samples (left ch, trigger-aligned) */
#define CMD_SAMPLER_MODE       0x60  /* Board A→C: + enabled(1) + bank(1): 0xFF = last loaded SD WAV.
                                      * While enabled, note on/off play the file-backed PCM
                                      * sample (pitched from C4) instead of the AMY patch */
#define CMD_SAMPLER_KIT        0x61  /* Board A→C: + 13×{slot_lo(1),slot_hi(1),bank(1)} = 39 bytes;
                                      * slot 0xFFFF = no slot, bank 0xFF = default bank */

/* ── Beat & Sampler · slot records / waveform / trim ── */
#define CMD_SLOT_SET           0x6A  /* Board A→C: + slot(2) + fname_len(1) + fname(N) — set a slot's
                                      * WAV FILE RECORD (probe header only; NO bank is opened) */
#define CMD_SLOT_SET_RESP      0x6B  /* Board C→A: + slot(2) + ok(1) */
#define CMD_SLOT_LIST_REQ      0x6C  /* Board A→C: no payload — list all populated slot file records */
#define CMD_SLOT_LIST_RESP     0x6D  /* Board C→A: + total(1)+idx(1)+slot(2)+name_len(1)+name(N);
                                      * one frame per populated slot (idx 0..total-1);
                                      * total=0 = no slot records */
#define CMD_SLOT_BANK_LOAD     0x6E  /* Board A→C: + slot(2) + bank(1) — open the slot's file record
                                      * into a WAV bank; the FULL file name is resolved from
                                      * load_info.json (never sent over the wire) */
#define CMD_SLOT_BANK_LOAD_RESP 0x6F /* Board C→A: + slot(2) + bank(1) + ok(1) */
#define CMD_KIT_GET            0x70  /* Board A→C: no payload — read the key→slot kit from the
                                      * SD manifest (load_info.json is the single truth) */
#define CMD_KIT_GET_RESP       0x71  /* Board C→A: + ok(1) + 13×slot(2); ok=0 = not restored yet */
#define CMD_KIT_SET            0x72  /* Board A→C: + 13×slot(2) — persist the kit into the SD manifest */
#define CMD_KIT_SET_RESP       0x73  /* Board C→A: + ok(1) */
#define CMD_MIC_REC            0x74  /* Board A→C: + action(1): 1=start, 0=stop, 2=status, 3=clear result,
                                      * 4=cancel+delete */
#define CMD_MIC_RESP           0x75  /* Board C→A: + state(1)+level(1)+peak(1)+secs(2)+name_len(1)+name(N);
                                      * state: 0 idle, 1 rec, 2 no-mic, 3 saved, 4 error, 5 saving */
/* ── Beat & Sampler · slot info / waveform / trim ── */
#define CMD_SLOT_INFO          0x64  /* Board A→C: + slot_lo(1) + slot_hi(1) — query a slot's WAV info */
#define CMD_SLOT_INFO_RESP     0x65  /* Board C→A: + slot(2)+ok(1)+rate_hz(4)+ch(1)+frames(4)+dur_ms(4)+trim_start(4)+trim_end(4) = 24B */
#define CMD_WAVEFORM           0x66  /* Board A→C: + slot(2) + buckets(1) — request min/max envelope */
#define CMD_WAVEFORM_RESP      0x67  /* Board C→A: + seq(1)+total(1)+n(1)+n×(min,max int8) — streamed chunks */
#define CMD_TRIM_SET           0x68  /* Board A→C: + slot(2) + start(4) + end(4) — save trim range (frames) */
#define CMD_TRIM_SET_RESP      0x69  /* Board C→A: + slot(2) + ok(1) */

#define DJ_MIX_CROSSFADER      0x00
#define DJ_MIX_MASTER          0x01
#define DJ_MIX_EQ_TILT         0x02

#define CMD_ACK_KEYPRESS       0xFD  /* Board C → A: ack for note on/off, + note(1) (legacy, deprecated) */
#define CMD_PING               0xFF  /* connection check → PONG */
#define CMD_PONG               0xFE  /* response to PING */

/* ── Sequencer track channel enums (keep in sync with Board A) ── */
#define SEQ_TRK_COUNT     4
#define SEQ_TRK_KEYS      13

#define SEQ_TRACK_NOTES   0        /* one factory patch per track */
#define SEQ_TRACK_SAMPLER 1        /* per-key WAV slot / drum sample */
#define SEQ_TRACK_OFF     0xFF     /* release the track's synth */

#define SEQ_KIT_NONE      0
#define SEQ_KIT_WAV       1
#define SEQ_KIT_DRUM      2

#define SEQ_TRK_PARAM_ATK   0
#define SEQ_TRK_PARAM_LPF   1
#define SEQ_TRK_PARAM_HPF   2
#define SEQ_TRK_PARAM_PITCH 3
#define SEQ_TRK_PARAM_REL   4
#define SEQ_TRK_PARAM_PAN   5
#define SEQ_TRK_PARAM_VOL   6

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
