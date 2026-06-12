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

    bool ok = SD_MMC.begin("/sdcard", true, false, 40000);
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

    /* Reset the 239-sample slot counter via re-init */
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

    const char *shortName = strrchr(filename, '/');
    if (shortName) shortName++; else shortName = filename;
    strncpy(s_loaded_name[bank], shortName, SD_MAX_FILENAME - 1);
    s_loaded_name[bank][SD_MAX_FILENAME - 1] = '\0';

    Sampler_ProgramChange(0, 0);
    ESP_LOGI(SD_TAG, "Loaded WAV → bank %d: %s", bank, s_loaded_name[bank]);
    return ESP_OK;
}

/* ═══════════════════════════════════════════════
 *  SF2 — delegates to official SF2 loader
 * ═══════════════════════════════════════════════ */

esp_err_t sd_card_load_sf2(const char *filename, uint8_t bank)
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
     * then re-register the buffer (Init resets that too). */
    Sampler_Init(48000);
    {
        extern int16_t *sample_buffer;
        if (sample_buffer) {
            Sampler_SetSampleBuffer((uint8_t *)sample_buffer, 8 * 1024 * 1024);
        }
    }

    /* Match the official example: use LoadCompleteSoundFont for
     * realistic piano/ensemble SF2s with velocity layers and
     * key-range splits.  This loads all sample data first, then
     * creates instruments — the order matters for the precompiled
     * library's internal buffer management. */
    SF2ToSmpl_LoadCompleteSoundFont(FS_ID_SD_MMC, fullpath);

    /* Diagnostic: show how many instruments / how much sample data
     * was actually loaded vs. the library's internal limits. */
    printf("[BRIDGE] Sampler after SF2 load: samples=%d free=%" PRIu32
           " used=%" PRIu32 " max=%" PRIu32 "\n",
           Sampler_GetSampleCount(),
           Sampler_GetFreeSpace(), Sampler_GetUsedSpace(),
           Sampler_GetMaxSpace());

    const char *shortName = strrchr(filename, '/');
    if (shortName) shortName++; else shortName = filename;
    strncpy(s_loaded_name[bank], shortName, SD_MAX_FILENAME - 1);
    s_loaded_name[bank][SD_MAX_FILENAME - 1] = '\0';

    Sampler_ProgramChange(0, 0);
    ESP_LOGI(SD_TAG, "Loaded SF2 → bank %d: %s", bank, s_loaded_name[bank]);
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
