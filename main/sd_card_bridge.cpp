/*
 * sd_card_bridge.cpp — SD Card Filesystem Bridge (Board C)
 *
 * Uses Arduino's SD_MMC library to mount SD in 4-bit mode with
 * custom pins from pin_config_c.h.  Provides directory listing
 * and sample loading (WAV) into the Sampler engine.
 */
#include "sd_card_bridge.h"
#include "pin_config_c.h"
#include <ml_sampler.h>
#include <ml_wavfile.h>
#include <ml_soundfont.h>
#include "esp_log.h"
#include "esp_err.h"

/* Arduino SD_MMC */
#include <SD_MMC.h>

/* ML_SynthTools FS abstraction — bridges SD_MMC to precompiled lib */
#include "fs/fs_access.h"
#include "sf_to_sampler.h"
#include "wav_to_sampler.h"

#include <string.h>
#include <stdio.h>

static const char *SD_TAG = "SD_BRIDGE";

/* ── SD card state ────────────────────────────── */
static bool s_sd_mounted = false;

/* ── Loaded sample names per bank ─────────────── */
static char s_loaded_name[4][SD_MAX_FILENAME] = {0};
static uint8_t s_last_loaded_bank = 0;  /* bank with actual sample data */
static uint8_t s_last_loaded_program = 0; /* active program# for Sampler_ProgramChange */
static uint8_t s_loaded_preset_count = 0;  /* presets in last loaded SF2 */
static char s_loaded_preset_names[4][21] = {{0}};  /* first 4 preset names */
static uint8_t s_slot_to_prog[4] = {0,1,2,3};      /* LVGL slot → file program */

/* ═══════════════════════════════════════════════
 *  SD CARD INITIALISATION
 * ═══════════════════════════════════════════════ */

esp_err_t sd_card_init(void)
{
    if (s_sd_mounted) return ESP_OK;

    ESP_LOGI(SD_TAG, "Initialising SD card (SDMMC 4-bit mode)...");

    /* Set custom pin mapping: SD_MMC.setPins(clk, cmd, d0, d1, d2, d3) */
    if (!SD_MMC.setPins((int)PIN_SD_CLK,   /* CLK  = GPIO15 */
                        (int)PIN_SD_MOSI,  /* CMD  = GPIO7  */
                        (int)PIN_SD_MISO,  /* D0   = GPIO4  */
                        (int)PIN_SD_DAT1,  /* D1   = GPIO5  */
                        (int)PIN_SD_DAT2,  /* D2   = GPIO6  */
                        (int)PIN_SD_CS))   /* D3   = GPIO9  */
    {
        ESP_LOGW(SD_TAG, "SD_MMC.setPins failed — trying anyway");
    }

    bool ok = SD_MMC.begin("/sdcard", false, false, 40000);
    /* mode1bit=false → 4-bit mode (2× bandwidth)
     * format=false    → don't format on failure
     * max_freq=40000  → 40 MHz SDMMC clock           */
    if (!ok) {
        ESP_LOGE(SD_TAG, "SD_MMC.begin() failed: no card or wiring issue");
        return ESP_FAIL;
    }

    uint8_t cardType = SD_MMC.cardType();
    if (cardType == CARD_NONE) {
        ESP_LOGE(SD_TAG, "No SD card detected");
        return ESP_FAIL;
    }

    const char *typeStr =
        (cardType == CARD_MMC)  ? "MMC"  :
        (cardType == CARD_SD)   ? "SDSC" :
        (cardType == CARD_SDHC) ? "SDHC" : "UNKNOWN";

    uint64_t cardSize = SD_MMC.cardSize() / (1024 * 1024);
    ESP_LOGI(SD_TAG, "SD card mounted: type=%s size=%llu MB",
             typeStr, cardSize);

    s_sd_mounted = true;

    /* Bridge the library's FS abstraction to our already-mounted SD_MMC.
     * FS_Setup() will detect the card is mounted and wire FS_OpenFile etc.
     * This enables SF2ToSmpl_LoadAllInstrumentsFromSF() to work. */
    FS_Setup();
    ESP_LOGI(SD_TAG, "FS_Setup() done — SF2 loader available");

    return ESP_OK;
}

bool sd_card_is_mounted(void)
{
    return s_sd_mounted;
}

/* ═══════════════════════════════════════════════
 *  DIRECTORY LISTING
 * ═══════════════════════════════════════════════ */

static bool is_wav_ext(const char *name)
{
    size_t len = strlen(name);
    if (len < 5) return false;
    return (strcasecmp(name + len - 4, ".wav") == 0);
}

static bool is_sf2_ext(const char *name)
{
    size_t len = strlen(name);
    if (len < 5) return false;
    return (strcasecmp(name + len - 4, ".sf2") == 0);
}

esp_err_t sd_card_list_dir(sd_file_entry_t *entries, int max_entries,
                           int *out_count)
{
    if (!s_sd_mounted) {
        ESP_LOGE(SD_TAG, "Cannot list dir: SD card not mounted");
        *out_count = 0;
        return ESP_ERR_INVALID_STATE;
    }

    *out_count = 0;
    File root = SD_MMC.open("/");
    if (!root || !root.isDirectory()) {
        ESP_LOGE(SD_TAG, "Failed to open root directory");
        if (root) root.close();
        return ESP_FAIL;
    }

    File file = root.openNextFile();
    while (file && *out_count < max_entries) {
        const char *fname = file.name();
        if (fname[0] == '/') fname++;

        /* Skip macOS resource-fork files (._FileName) */
        if (fname[0] == '.' && fname[1] == '_') {
            file.close();
            file = root.openNextFile();
            continue;
        }

        if (is_wav_ext(fname) || is_sf2_ext(fname)) {
            sd_file_entry_t *e = &entries[*out_count];
            strncpy(e->name, fname, SD_MAX_FILENAME - 1);
            e->name[SD_MAX_FILENAME - 1] = '\0';
            e->size   = (uint32_t)file.size();
            e->is_dir = file.isDirectory();
            e->is_wav = is_wav_ext(fname);
            e->is_sf2 = is_sf2_ext(fname);
            (*out_count)++;
        }
        file.close();
        file = root.openNextFile();
    }
    if (file) file.close();
    root.close();

    ESP_LOGI(SD_TAG, "Listed %d audio files", *out_count);
    return ESP_OK;
}

/* ═══════════════════════════════════════════════
 *  WAV / SF2 LOADING — delegates to official loaders
 *  from loaddata_examples.cpp / wav_to_sampler /
 *  sf_to_sampler.  These use FS_OpenFile/readBytes
 *  which are now bridged via FS_Setup().
 * ═══════════════════════════════════════════════ */

esp_err_t sd_card_load_wav(const char *filename, uint8_t bank)
{
    if (!s_sd_mounted) return ESP_ERR_INVALID_STATE;
    if (bank > 3) return ESP_ERR_INVALID_ARG;

    /* Build absolute path — FS_OpenFile passes this directly to SD_MMC.open() */
    char fullpath[SD_MAX_FILENAME + 2];
    if (filename[0] != '/') {
        snprintf(fullpath, sizeof(fullpath), "/%s", filename);
    } else {
        snprintf(fullpath, sizeof(fullpath), "%s", filename);
    }

    ESP_LOGI(SD_TAG, "Loading WAV: %s → bank %d", fullpath, bank);

    /* Reset the 239-sample slot counter via re-init.
     * DO NOT ProgramChange — Init resets to program 0. */
    Sampler_Init(48000);
    {
        extern int16_t *sample_buffer;
        if (sample_buffer) {
            Sampler_SetSampleBuffer((uint8_t *)sample_buffer, 8 * 1024 * 1024);
        }
    }

    /* Use the official WAV loader from wav_to_sampler.cpp.
     * W2S_ALL_NOTES maps the sample to the entire keyboard chromatically.
     * The loader handles Sampler_StartTransfer/AddSamples/EndTransfer
     * internally — do NOT call ClearAllSamples before it. */
    WavToSmpl_FileToSingleNote(FS_ID_SD_MMC, fullpath, W2S_ALL_NOTES);

    s_loaded_preset_count = 0;  /* WAV has no presets */

    printf("\n========================================\n");
    printf(" WAV LOADED: %s\n", fullpath);
    printf(" Samples: %d\n", Sampler_GetSampleCount());
    printf("========================================\n\n");

    const char *shortName = strrchr(filename, '/');
    if (shortName) shortName++; else shortName = filename;
    strncpy(s_loaded_name[bank], shortName, SD_MAX_FILENAME - 1);
    s_loaded_name[bank][SD_MAX_FILENAME - 1] = '\0';

    /* Default to program 0 */
    Sampler_ProgramChange(0, 0);
    s_last_loaded_bank = bank;
    ESP_LOGI(SD_TAG, "Loaded WAV → slot %d: %s", bank, s_loaded_name[bank]);
    return ESP_OK;
}

/* ═══════════════════════════════════════════════
 *  SF2 — delegates to official SF2 loader
 * ═══════════════════════════════════════════════ */

esp_err_t sd_card_load_sf2(const char *filename, uint8_t bank, uint8_t preset_idx)
{
    if (!s_sd_mounted) return ESP_ERR_INVALID_STATE;
    if (bank > 3) return ESP_ERR_INVALID_ARG;

    char fullpath[SD_MAX_FILENAME + 2];
    if (filename[0] != '/') {
        snprintf(fullpath, sizeof(fullpath), "/%s", filename);
    } else {
        snprintf(fullpath, sizeof(fullpath), "%s", filename);
    }

    ESP_LOGI(SD_TAG, "Loading SF2: %s → bank %d", fullpath, bank);

    /* The precompiled library has a hardcoded 239-sample slot limit
     * in Sampler_NewSample.  ClearAllSamples does NOT reset the
     * internal counter.  We must call Sampler_Init again to zero it,
     * then re-register the buffer (Init resets that too).
     *
     * DO NOT call Sampler_ProgramChange before loading!  The SF2
     * loader assigns presets starting from the current program
     * number, so a pre-load ProgramChange offsets all presets.
     * Program selection is handled by apply_sampler_preset(). */
    Sampler_Init(48000);
    {
        extern int16_t *sample_buffer;
        if (sample_buffer) {
            Sampler_SetSampleBuffer((uint8_t *)sample_buffer, 8 * 1024 * 1024);
        }
    }

    /* Read preset info from SF2 header (no samples loaded yet) */
    uint8_t preset_count = 0;
    char    preset_names[4][21];
    uint8_t file_indices[4];
    sd_card_list_presets(fullpath, &preset_count, preset_names, file_indices);

    /* Store for UART / display */
    s_loaded_preset_count = preset_count;
    for (uint8_t p = 0; p < 4; p++) {
        memcpy(s_loaded_preset_names[p], preset_names[p], 21);
        s_slot_to_prog[p] = file_indices[p];
    }

    /* Find display slot for this file-order index (before loading) */
    uint8_t disp_slot = 0;
    for (uint8_t p = 0; p < 4; p++) {
        if (file_indices[p] == preset_idx) { disp_slot = p; break; }
    }

    /* Load ALL presets in file order (official project pattern).
     * Program numbers are assigned sequentially: prog 0 = file idx 0,
     * prog 1 = file idx 1, etc.  We use Sampler_ProgramChange to
     * select the requested preset after loading. */
    SF2ToSmpl_LoadCompleteSoundFont(FS_ID_SD_MMC, fullpath);

    printf("\n########################################\n");
    printf(" LOADED ALL  preset_idx=%d  slot=%d  name=%s\n",
           preset_idx, disp_slot,
           preset_count > disp_slot ? preset_names[disp_slot] : "?");
    printf(" Samples: %d   Presets: %d\n",
           Sampler_GetSampleCount(), preset_count);
    for (uint8_t p = 0; p < preset_count && p < 4; p++) {
        printf("  prog %d → slot %d : %s\n",
               file_indices[p], p, preset_names[p]);
    }
    printf("########################################\n\n");

    printf("\n========================================\n");
    printf(" SF2 LOADED: %s\n", fullpath);
    printf(" Samples: %d   Presets: %d\n",
           Sampler_GetSampleCount(), preset_count);
    printf(" Active: %s  (prog=%d)\n",
           preset_count > disp_slot ? preset_names[disp_slot] : "?",
           (int)preset_idx);
    printf(" Memory:  used=%" PRIu32 "  free=%" PRIu32 "  max=%" PRIu32 "\n",
           Sampler_GetUsedSpace(), Sampler_GetFreeSpace(),
           Sampler_GetMaxSpace());
    printf("========================================\n\n");

    const char *shortName = strrchr(filename, '/');
    if (shortName) shortName++; else shortName = filename;
    strncpy(s_loaded_name[bank], shortName, SD_MAX_FILENAME - 1);
    s_loaded_name[bank][SD_MAX_FILENAME - 1] = '\0';

    /* Select the requested preset.  preset_idx IS the program number
     * because LoadCompleteSoundFont assigns them in file order.
     * This is the official project pattern. */
    s_last_loaded_program = preset_idx;
    Sampler_ProgramChange(0, preset_idx);
    s_last_loaded_bank = bank;
    ESP_LOGI(SD_TAG, "Loaded SF2 → slot %d: %s (prog %d)", bank,
             s_loaded_name[bank], (int)preset_idx);
    return ESP_OK;
}

/* ═══════════════════════════════════════════════
 *  ACCESSORS
 * ═══════════════════════════════════════════════ */

const char *sd_card_get_loaded_name(uint8_t bank)
{
    if (bank > 3) return "";
    return s_loaded_name[bank];
}

uint8_t sd_card_get_loaded_bank(void)
{
    return s_last_loaded_bank;
}

uint8_t sd_card_get_loaded_program(void)
{
    return s_last_loaded_program;
}

uint8_t sd_card_get_preset_count(void)
{
    return s_loaded_preset_count;
}

const char *sd_card_get_preset_name(uint8_t index)
{
    if (index >= 4) return "";
    return s_loaded_preset_names[index];
}

uint8_t sd_card_get_slot_program(uint8_t slot)
{
    if (slot >= 4) return slot;
    return s_slot_to_prog[slot];
}

esp_err_t sd_card_list_presets(const char *filename,
                                uint8_t *out_count,
                                char (*out_names)[21],
                                uint8_t *out_idx)
{
    if (!s_sd_mounted) {
        ESP_LOGE(SD_TAG, "list_presets: SD not mounted");
        return ESP_ERR_INVALID_STATE;
    }
    if (!out_count || !out_names || !out_idx) return ESP_ERR_INVALID_ARG;

    *out_count = 0;

    char fullpath[SD_MAX_FILENAME + 2];
    if (filename[0] != '/') snprintf(fullpath, sizeof(fullpath), "/%s", filename);
    else snprintf(fullpath, sizeof(fullpath), "%s", filename);

    ESP_LOGI(SD_TAG, "list_presets: opening %s", fullpath);
    File f = SD_MMC.open(fullpath);
    if (!f) {
        ESP_LOGE(SD_TAG, "list_presets: open failed for %s", fullpath);
        return ESP_ERR_NOT_FOUND;
    }

    uint8_t hdr[12];
    if (f.read(hdr, 12) != 12 || memcmp(hdr, "RIFF", 4) != 0
                              || memcmp(hdr + 8, "sfbk", 4) != 0) {
        f.close();
        return ESP_FAIL;
    }

    /* Scan chunks for "phdr" */
    uint8_t ck[8];
    uint32_t phdr_size = 0;
    while (f.read(ck, 8) == 8) {
        uint32_t ck_size = (uint32_t)ck[4] | ((uint32_t)ck[5] << 8)
                         | ((uint32_t)ck[6] << 16) | ((uint32_t)ck[7] << 24);
        if (memcmp(ck, "phdr", 4) == 0) { phdr_size = ck_size; break; }
        if (memcmp(ck, "LIST", 4) == 0) { f.seek(4, SeekCur); continue; }
        f.seek(ck_size, SeekCur);
    }

    if (phdr_size < 38) { f.close(); return ESP_FAIL; }

    uint8_t total = (uint8_t)(phdr_size / 38);
    if (total > 0) total--;
    uint8_t max_p = (total < 4) ? total : 4;

    uint16_t wp[4];
    uint8_t  file_idx[4];

    for (uint8_t p = 0; p < max_p; p++) {
        uint8_t rec[38];
        if (f.read(rec, 38) != 38) break;
        wp[p] = (uint16_t)rec[0x14] | ((uint16_t)rec[0x15] << 8);
        memcpy(out_names[p], rec, 20);
        out_names[p][20] = '\0';
        file_idx[p] = p;
    }
    f.close();

    /* Sort by wPreset ascending */
    for (uint8_t i = 0; i < max_p; i++) {
        for (uint8_t j = i + 1; j < max_p; j++) {
            if (wp[j] < wp[i]) {
                uint16_t tw = wp[i]; wp[i] = wp[j]; wp[j] = tw;
                char tn[21]; memcpy(tn, out_names[i], 21);
                memcpy(out_names[i], out_names[j], 21);
                memcpy(out_names[j], tn, 21);
                uint8_t ti = file_idx[i]; file_idx[i] = file_idx[j]; file_idx[j] = ti;
            }
        }
    }

    for (uint8_t p = 0; p < max_p; p++) out_idx[p] = file_idx[p];
    *out_count = total;
    ESP_LOGI(SD_TAG, "list_presets: found %d presets", total);
    return ESP_OK;
}
