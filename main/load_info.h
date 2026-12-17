/*
 * load_info.h — SD load-info JSON (Board C)
 *
 * Persists which WAV file occupies each user slot so the RAM WAV banks
 * are restored automatically at boot (no manual re-load via Board A).
 *
 * File: /sdcard/load_info.json
 * {
 *   "version": 2,
 *   "trim_unit": "frames",
 *   "slots": [
 *     {
 *       "slot": 258,
 *       "file": "KICK_808.wav",
 *       "start": 0, "end": 0,
 *       "sample_rate_hz": 48000,
 *       "channels": 2,
 *       "frames": 14460831,
 *       "duration_ms": 301267,
 *       "pitch": { "mode": "original", "base_note": 60, "fine_cents": 0 }
 *     }
 *   ]
 * }
 *
 * Slot <-> WAV bank: INDEPENDENT.  A slot is a FILE RECORD (name + trim +
 * format) — "Load WAV to slot" is Board A bookkeeping only.  WAV banks
 * are playback resources: Board A opens one (CMD_SD_LOAD) when a slot is
 * assigned to a kit key.  Slots 258..359 are the user slots.
 *
 * start/end are PCM frame indices in the source file at its native sample
 * rate: playback range is [start, end); end == 0 means "to end of file".
 * Both are STORED for the future Waveform VIEW / TRIM feature — the
 * current playback path plays the whole file and ignores them.
 *
 * sample_rate_hz / channels / frames / duration_ms describe the source
 * file.  They are informational — refreshed from the file itself on every
 * load/restore, so v1 manifests without them are upgraded in place.
 *
 * pitch (mode/base_note/fine_cents) is STORED for the future SAMPLE PITCH
 * feature (Figma 11:2 / 11:48) — playback currently plays at 1.0x and
 * ignores it.
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* User slot window: 258..359 (102 file records). */
#define LI_SLOT_BASE  258
#define LI_SLOT_COUNT 102

#ifdef __cplusplus
extern "C" {
#endif

/** Drop the in-RAM slot table (called at the start of restore()). */
void load_info_init(void);

/** Card removed: clear the slot table and the kit, and mark the empty
 *  table as a valid answer so SLOT_LIST_REQ / KIT_GET report "nothing"
 *  instead of waiting for a restore that cannot happen without a card. */
void load_info_clear(void);

/** Boot: read /sdcard/load_info.json and load each entry into its WAV bank.
 *  Call once after the SD card is mounted and AMY is initialised. */
void load_info_restore(void);

/** Runtime: record a probed WAV as a slot's file (NO bank involvement).
 *  Re-setting the same file keeps its trim/pitch; a different file resets
 *  them.  Saves the JSON.  Returns false on an invalid slot/file. */
bool load_info_set_slot_file(uint16_t slot, const char *file,
                             uint32_t sample_rate_hz, uint8_t channels,
                             uint32_t total_frames);

/** Runtime: drop `slot` from the JSON (bank unloaded / key cleared). */
void load_info_note_unload(uint16_t slot);

/** Future trim editor: set the [start, end) frame range for `slot` and save.
 *  Returns false when the slot has no tracked file. */
bool load_info_set_trim(uint16_t slot, uint32_t start, uint32_t end);

/** Future trim editor / playback: read the range.
 *  Returns false when the slot has no tracked file. */
bool load_info_get_trim(uint16_t slot, uint32_t *start, uint32_t *end);

/** Copy the tracked file name for `slot` ("" when untracked).
 *  Returns false when the slot has no tracked file. */
bool load_info_get_file(uint16_t slot, char *out, size_t out_size);

/** List all populated slot numbers (ascending) into `slots`, up to
 *  `max_slots` entries.  Returns the number of slots written. */
int load_info_list_slots(uint16_t *slots, int max_slots);

/* Key→slot kit: 13 entries (C4..C-HIGH); 0xFFFF = unassigned.  It lives
 * in the SAME JSON as the slot records — the SD card is the single
 * source of truth for the whole Beat & Sampler state. */
#define LI_KIT_KEYS 13

/** Copy the persisted key→slot kit out of RAM. */
void load_info_get_kit(uint16_t slot[LI_KIT_KEYS]);

/** Replace the kit (values sanitized: anything outside 258..359 becomes
 *  0xFFFF) and save the JSON.  False when not restored yet / save failed. */
bool load_info_set_kit(const uint16_t slot[LI_KIT_KEYS]);

/** True once the boot restore finished.  The UART task starts before
 *  load_info_restore() — handlers must wait (or refuse) until this is
 *  true so they never answer/overwrite with an empty table. */
bool load_info_ready(void);

/* SAMPLE PITCH modes (see the `pitch` JSON section). */
#define LOAD_INFO_PITCH_ORIGINAL   0  /* every key plays the sample as recorded */
#define LOAD_INFO_PITCH_KEY_TRACK  1  /* pressed key - base_note transposes it */

/** Future Sample Pitch editor: set the pitch settings for `slot` and save.
 *  fine_cents is -100..+100; base_note is a MIDI note (60 = C4).
 *  Returns false when the slot has no tracked file. */
bool load_info_set_pitch(uint16_t slot, uint8_t mode, int16_t base_note,
                         int16_t fine_cents);

/** Read the stored pitch settings. false = slot not tracked. */
bool load_info_get_pitch(uint16_t slot, uint8_t *mode, int16_t *base_note,
                         int16_t *fine_cents);

/** Read the stored sample format (whatever was last measured from the
 *  file). false = slot not tracked. */
bool load_info_get_format(uint16_t slot, uint32_t *sample_rate_hz,
                          uint8_t *channels, uint32_t *total_frames,
                          uint32_t *duration_ms);

#ifdef __cplusplus
}
#endif
