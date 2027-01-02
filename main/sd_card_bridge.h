/*
 * sd_card_bridge.h — SD Card Filesystem Bridge (Board C)
 *
 * Provides SD card init, directory listing, and sample loading
 * via ESP-IDF's sdmmc driver with custom pin mapping.
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "sdmmc_cmd.h"
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Filename buffer: up to 120 bytes plus NUL, within the 128-byte UART payload. */
#define SD_MAX_FILENAME  121

/** Maximum entries per directory listing response */
#define SD_LIST_MAX_ENTRIES  32

/** AMY file-backed PCM preset range reserved for SD WAV banks. */
#define SD_WAV_PRESET_BASE   240

/** Number of loadable SD WAV banks (presets 240..255).
 *  Banks 0/1 are the DJ decks, 2..14 are the Beat & Sampler kit keys
 *  (key k -> bank 2+k), 15 is spare.  Streamed from SD — each loaded bank
 *  holds only a 16 KB stdio buffer + an 8 KB AMY stream window (PSRAM). */
#define SD_WAV_BANKS         16

/** File entry returned in a directory listing */
typedef struct {
    char    name[SD_MAX_FILENAME];
    uint32_t size;           /* bytes */
    bool    is_dir;          /* true if directory */
    bool    is_wav;          /* true if .wav file */
    bool    is_sf2;          /* true if .sf2 (soundfont) file */
    bool    is_mp3;          /* true if .mp3 file (Turntable only) */
} sd_file_entry_t;

/**
 * Initialize the SD card in SDMMC 4-bit mode using the custom pin
 * mapping from pin_config_c.h.  Mounts FAT at /sdcard.
 *
 * @return ESP_OK on success
 */
esp_err_t sd_card_init(void);

/**
 * Unmount the card and release everything that holds its files: stop any
 * playback streaming from SD, close every WAV bank's stream and the AMY
 * file handles, then unmount FAT and the SDMMC host.  Called when the
 * card-detect switch reports the card was removed; a no-op when no card
 * is mounted, so the socket can be emptied safely at any time.
 *
 * @return ESP_OK on success
 */
esp_err_t sd_card_unmount(void);

/**
 * Check if the SD card is mounted and ready.
 */
bool sd_card_is_mounted(void);

/** Mounted card handle (NULL when not mounted) — raw sector I/O. */
sdmmc_card_t *sd_card_handle(void);

/**
 * List a directory of the SD card (root when rel_path is NULL/"").
 * Returns subdirectories (is_dir) plus .wav, .sf2 and .mp3 files.  rel_path is
 * a RELATIVE path like "samples/drums" — no leading '/', no "..".
 *
 * Entries are numbered in directory order after filtering; the call fills
 * up to max_entries of them from number `start`, and reports how many the
 * whole folder has, so a caller can page through a folder of any size.
 *
 * @param rel_path  Relative directory path ("" or NULL = card root)
 * @param start     First entry to return (0 = from the beginning)
 * @param entries   Output array, caller-allocated (SD_LIST_MAX_ENTRIES)
 * @param max_entries  Size of entries array
 * @param out_count    Number of entries actually filled
 * @param out_total    Entries in the whole folder (may be NULL)
 * @return ESP_OK on success
 */
esp_err_t sd_card_list_dir(const char *rel_path, int start,
                           sd_file_entry_t *entries, int max_entries,
                           int *out_count, int *out_total);

/** Debug helper: create /sdcard/testdir (+ an empty subdir) and two small
 *  test WAVs (root_tone.wav, testdir/sub_tone.wav) to exercise the
 *  directory browser.  Existing files are overwritten. */
esp_err_t sd_card_make_test_files(void);

/**
 * Load a WAV file from SD card into a WAV bank (streamed from SD, not RAM).
 * The file is loaded as a file-backed AMY PCM preset pitched from its
 * own sample rate; MIDI note 60 plays it at native speed.
 *
 * @param filename  Root-directory file name, e.g. "Kick.wav"
 * @param bank      WAV bank index (0..SD_WAV_BANKS-1) to load into
 * @return ESP_OK on success
 */
esp_err_t sd_card_load_wav(const char *filename, uint8_t bank);

/** A SysEx sync session: close every bank and refuse loads, so card writes
 *  never fight streaming; then reopen the banks that were open. */
void sd_card_sync_begin(void);
void sd_card_sync_end(void);
bool sd_card_syncing(void);

/** Unload a WAV bank: closes its file handle and frees its stream buffers. */
esp_err_t sd_card_unload_wav(uint8_t bank);

/** Load a root-directory WAV or MP3 as a file-backed DJ deck preset. */
esp_err_t sd_card_load_dj_wav(const char *filename, uint8_t deck);

/** Get the AMY PCM preset assigned to a WAV bank. */
uint16_t sd_card_get_wav_preset(uint8_t bank);

/** Query the format of a loaded WAV bank: sample rate (Hz), channels
 *  (1 = mono, 2 = stereo) and whole-file frame count.
 *  Returns ESP_ERR_NOT_FOUND when the bank is empty. */
esp_err_t sd_card_get_wav_info(uint8_t bank, uint32_t *sample_rate_hz,
                               uint8_t *channels, uint32_t *total_frames);

/** Probe a root-directory WAV: parse its header only (no WAV bank, no
 *  stream kept open).  Fills rate (Hz), channels and whole-file frames.
 *  Used for slot file records (CMD_SLOT_SET). */
esp_err_t sd_card_probe_wav(const char *filename, uint32_t *sample_rate_hz,
                            uint8_t *channels, uint32_t *total_frames);

/** Build a min/max waveform envelope for a root-directory WAV file.
 *  Reads the file directly (sparse sampling for long files, ~2 MB max),
 *  decimating into `buckets` min/max pairs (int8, -128..127).
 *  Used by the UART waveform command for Board A's trim editor. */
esp_err_t sd_card_build_waveform(const char *filename, int8_t *out_min,
                                 int8_t *out_max, uint16_t buckets);

/**
 * Load a single preset from a SoundFont (.sf2) file.
 *
 * @param filename   Full path, e.g. "/Piano.sf2"
 * @param bank       Sampler bank index (0-3) for display tracking
 * @param preset_idx File-order phdr index of the preset to load (0..N-1)
 * @return ESP_OK on success
 */
esp_err_t sd_card_load_sf2(const char *filename, uint8_t bank, uint8_t preset_idx);

/**
 * Get the name of the currently loaded sample in a given bank.
 * Returns empty string if bank is empty.
 */
const char *sd_card_get_loaded_name(uint8_t bank);

/**
 * Get the bank index (0-3) that was most recently loaded.
 * This is the bank whose per-sample parameters (hold/release
 * from SF2) are active.  Always use this bank for playback.
 */
uint8_t sd_card_get_loaded_bank(void);

/**
 * Get the program number of the active preset (file-order index).
 * Use with Sampler_ProgramChange(0, prog) to select a preset.
 */
uint8_t sd_card_get_loaded_program(void);

/**
 * Get the number of presets in the most recently loaded SF2.
 * Returns 0 if no SF2 has been loaded or if the count is
 * unknown (e.g. after a WAV load).
 */
uint8_t sd_card_get_preset_count(void);

/**
 * Get the name of a preset from the most recently loaded SF2.
 * Names are in file order (phdr order).  Program 0 = index 0, etc.
 * @param index  0-based preset index (0..3)
 * @return preset name (max 20 chars), or "" if out of range
 */
const char *sd_card_get_preset_name(uint8_t index);

/** Translate LVGL slot (0-3) → file-order program number for ProgramChange */
uint8_t sd_card_get_slot_program(uint8_t slot);

/**
 * Parse an SF2 file and return sorted preset names + file indices.
 * Does NOT load any samples — just reads phdr headers.
 *
 * @param filename   Path to .sf2 file
 * @param out_count  [out] Number of presets found
 * @param out_names  [out] Array of preset names (caller allocates 4×21)
 * @param out_idx    [out] File-order index for each sorted preset
 * @return ESP_OK on success
 */
esp_err_t sd_card_list_presets(const char *filename,
                                uint8_t *out_count,
                                char (*out_names)[21],
                                uint8_t *out_idx);

#ifdef __cplusplus
}
#endif
