/*
 * sd_card_bridge.cpp — SD Card Filesystem Bridge (Board C)
 *
 * Uses Arduino's SD_MMC library to mount SD in 4-bit mode with
 * custom pins from pin_config_c.h.  Provides directory listing.
 * SF2/WAV sample loading replaced by AMY built-in patches.
 */
#include "sd_card_bridge.h"
#include "pin_config_c.h"
#include "esp_log.h"
#include "esp_err.h"
#include <SD_MMC.h>
#include <string.h>
#include <stdio.h>

static const char *SD_TAG = "SD_BRIDGE";
static bool s_sd_mounted = false;

/* ── SD INIT ───────────────────────────────────── */
esp_err_t sd_card_init(void)
{
    if (s_sd_mounted) return ESP_OK;
    ESP_LOGI(SD_TAG, "Initialising SD card (SDMMC 4-bit)...");

    SD_MMC.setPins((int)PIN_SD_CLK, (int)PIN_SD_MOSI, (int)PIN_SD_MISO,
                   (int)PIN_SD_DAT1, (int)PIN_SD_DAT2, (int)PIN_SD_CS);

    if (!SD_MMC.begin("/sdcard", false, false, 40000)) {
        ESP_LOGE(SD_TAG, "SD_MMC.begin() failed");
        return ESP_FAIL;
    }
    ESP_LOGI(SD_TAG, "SD mounted: %llu MB", SD_MMC.cardSize()/(1024*1024));
    s_sd_mounted = true;
    return ESP_OK;
}

bool sd_card_is_mounted(void) { return s_sd_mounted; }

/* ── FILE LISTING ──────────────────────────────── */
static bool is_wav_ext(const char *name) {
    const char *e = strrchr(name, '.');
    return e && (strcasecmp(e, ".wav") == 0);
}
static bool is_sf2_ext(const char *name) {
    const char *e = strrchr(name, '.');
    return e && (strcasecmp(e, ".sf2") == 0);
}

esp_err_t sd_card_list_dir(sd_file_entry_t *entries, int max_entries,
                           int *out_count)
{
    if (!s_sd_mounted || !out_count) return ESP_FAIL;
    *out_count = 0;

    File root = SD_MMC.open("/");
    if (!root || !root.isDirectory()) return ESP_FAIL;

    File f = root.openNextFile();
    while (f && *out_count < max_entries) {
        const char *name = f.name();
        if (!f.isDirectory() && (is_wav_ext(name) || is_sf2_ext(name))) {
            sd_file_entry_t *e = &entries[*out_count];
            strncpy(e->name, name, SD_MAX_FILENAME - 1);
            e->name[SD_MAX_FILENAME - 1] = '\0';
            e->size = f.size();
            e->is_dir = false;
            e->is_wav = is_wav_ext(name);
            e->is_sf2 = is_sf2_ext(name);
            (*out_count)++;
        }
        f = root.openNextFile();
    }
    root.close();
    return ESP_OK;
}

/* ── STUBS (SF2/WAV loading replaced by AMY built-in patches) ── */
const char *sd_card_get_loaded_name(uint8_t bank) { (void)bank; return ""; }
uint8_t sd_card_get_loaded_bank(void) { return 0; }
uint8_t sd_card_get_loaded_program(void) { return 0; }
uint8_t sd_card_get_preset_count(void) { return 0; }
const char *sd_card_get_preset_name(uint8_t idx) { (void)idx; return ""; }
uint8_t sd_card_get_slot_program(uint8_t slot) { (void)slot; return 0; }
esp_err_t sd_card_load_wav(const char *filename, uint8_t bank) {
    (void)filename; (void)bank; return ESP_FAIL;
}
esp_err_t sd_card_load_sf2(const char *filename, uint8_t bank, uint8_t idx) {
    (void)filename; (void)bank; (void)idx; return ESP_FAIL;
}
esp_err_t sd_card_list_presets(const char *filename, uint8_t *out_count,
                               char (*out_names)[21], uint8_t *out_idx) {
    (void)filename; *out_count = 0;
    if (out_idx) *out_idx = 0;
    return ESP_FAIL;
}
