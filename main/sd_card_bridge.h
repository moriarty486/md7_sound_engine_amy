/*
 * sd_card_bridge.h — SD Card Filesystem Bridge (Board C)
 *
 * Provides SD card init, directory listing, and sample loading
 * via ESP-IDF's sdmmc driver with custom pin mapping.
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Maximum filename length for directory listings */
#define SD_MAX_FILENAME  64

/** Maximum entries per directory listing response */
#define SD_LIST_MAX_ENTRIES  32

/** File entry returned in a directory listing */
typedef struct {
    char    name[SD_MAX_FILENAME];
    uint32_t size;           /* bytes */
    bool    is_dir;          /* true if directory */
    bool    is_wav;          /* true if .wav file */
    bool    is_sf2;          /* true if .sf2 (soundfont) file */
} sd_file_entry_t;

/**
 * Initialize the SD card in SDMMC 4-bit mode using the custom pin
 * mapping from pin_config_c.h.  Mounts FAT at /sdcard.
 *
 * @return ESP_OK on success
 */
esp_err_t sd_card_init(void);

/**
 * Check if the SD card is mounted and ready.
 */
bool sd_card_is_mounted(void);

/**
 * List all .wav and .sf2 files in the root directory of the SD card.
 *
 * @param entries   Output array, caller-allocated (SD_LIST_MAX_ENTRIES)
 * @param max_entries  Size of entries array
 * @param out_count    Number of entries actually filled
 * @return ESP_OK on success
 */
esp_err_t sd_card_list_dir(sd_file_entry_t *entries, int max_entries,
                           int *out_count);

/**
 * Load a WAV file from SD card into the sampler engine.
 * The file is loaded as a multi-key (chromatic) sample.
 *
 * @param filename  Full path, e.g. "/Piano.wav"
 * @param bank      Sampler bank index (0-3) to load into
 * @return ESP_OK on success
 */
esp_err_t sd_card_load_wav(const char *filename, uint8_t bank);

/**
 * Load a SoundFont (.sf2) file from SD card into the sampler engine.
 * Loads all instruments from the soundfont.
 *
 * @param filename  Full path, e.g. "/synth.sf2"
 * @param bank      Sampler bank index (0-3) to load into
 * @return ESP_OK on success
 */
esp_err_t sd_card_load_sf2(const char *filename, uint8_t bank);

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

#ifdef __cplusplus
}
#endif
