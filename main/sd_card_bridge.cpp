/*
 * sd_card_bridge.cpp — SD Card Filesystem Bridge (Board C)
 *
 * Uses ESP-IDF SDMMC 4-bit driver + FATFS VFS to mount SD,
 * using custom pins from pin_config_c.h.
 */
#include "sd_card_bridge.h"
#include "pin_config_c.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"
#include <dirent.h>
#include <string.h>
#include <stdio.h>
#include <sys/stat.h>

static const char *SD_TAG = "SD_BRIDGE";
static bool s_sd_mounted = false;
static sdmmc_card_t *s_card = NULL;

/* ── SD INIT ───────────────────────────────────── */
esp_err_t sd_card_init(void)
{
    if (s_sd_mounted) return ESP_OK;
    ESP_LOGI(SD_TAG, "Initialising SD card (SDMMC 4-bit)...");

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.flags = SDMMC_HOST_FLAG_4BIT;
    host.slot = SDMMC_HOST_SLOT_1;

    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 4;
    slot.clk   = (gpio_num_t)PIN_SD_CLK;
    slot.cmd   = (gpio_num_t)PIN_SD_MOSI;
    slot.d0    = (gpio_num_t)PIN_SD_MISO;
    slot.d1    = (gpio_num_t)PIN_SD_DAT1;
    slot.d2    = (gpio_num_t)PIN_SD_DAT2;
    slot.d3    = (gpio_num_t)PIN_SD_CS;

    esp_vfs_fat_sdmmc_mount_config_t mount = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024,
    };

    esp_err_t ret = esp_vfs_fat_sdmmc_mount("/sdcard", &host, &slot,
                                             &mount, &s_card);
    if (ret != ESP_OK) {
        ESP_LOGE(SD_TAG, "SD mount failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(SD_TAG, "SD mounted: %llu MB",
             (uint64_t)((uint64_t)s_card->csd.capacity * s_card->csd.sector_size)
             / (1024 * 1024));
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

    DIR *dir = opendir("/sdcard");
    if (!dir) return ESP_FAIL;

    struct dirent *de;
    while ((de = readdir(dir)) && *out_count < max_entries) {
        if (de->d_type != DT_REG) continue;
        const char *name = de->d_name;
        if (!is_wav_ext(name) && !is_sf2_ext(name)) continue;

        char full[256];
        snprintf(full, sizeof(full), "/sdcard/%s", name);
        struct stat st;
        if (stat(full, &st) != 0) continue;

        sd_file_entry_t *e = &entries[*out_count];
        strncpy(e->name, name, SD_MAX_FILENAME - 1);
        e->name[SD_MAX_FILENAME - 1] = '\0';
        e->size = st.st_size;
        e->is_dir = false;
        e->is_wav = is_wav_ext(name);
        e->is_sf2 = is_sf2_ext(name);
        (*out_count)++;
    }
    closedir(dir);
    return ESP_OK;
}

/* ── STUBS ── */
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
