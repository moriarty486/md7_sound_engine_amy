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
static uint8_t s_loaded_preset_count = 0;  /* presets in last loaded SF2 */
static char s_loaded_preset_names[4][21] = {{0}};  /* first 4 preset names */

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

    /* Read preset count directly from the SF2 file header.
     * ML_SF2_GetSoundFontInfo() also reads the file, but it
     * only works when called from inside LoadCompleteSoundFont
     * (which holds the file open).  We parse the phdr chunk
     * ourselves so we can report the count before loading. */
    {
        File f = SD_MMC.open(fullpath);
        if (f) {
            uint8_t hdr[12];
            if (f.read(hdr, 12) == 12
                && memcmp(hdr, "RIFF", 4) == 0
                && memcmp(hdr + 8, "sfbk", 4) == 0)
            {
                /* Scan chunks for "phdr" */
                uint8_t ck[8];
                uint32_t phdr_size = 0;
                while (f.read(ck, 8) == 8) {
                    uint32_t ck_size = (uint32_t)ck[4]
                                     | ((uint32_t)ck[5] << 8)
                                     | ((uint32_t)ck[6] << 16)
                                     | ((uint32_t)ck[7] << 24);
                    if (memcmp(ck, "phdr", 4) == 0) {
                        phdr_size = ck_size;
                        break;
                    }
                    /* LIST chunks contain sub-chunks — skip payload */
                    if (memcmp(ck, "LIST", 4) == 0) {
                        f.seek(4, SeekCur);  /* skip list type id */
                        continue;            /* read first sub-chunk next */
                    }
                    /* Skip this chunk's data */
                    f.seek(ck_size, SeekCur);
                }
                if (phdr_size >= 38) {
                    s_loaded_preset_count = (uint8_t)(phdr_size / 38);
                    if (s_loaded_preset_count > 0) {
                        s_loaded_preset_count--;  /* terminal record */
                    }

                    /* Sort presets by wPreset (MIDI program number) so
                     * program 0 = lowest wPreset, matching Polyphone. */
                    uint8_t max_p = (s_loaded_preset_count < 4)
                                     ? s_loaded_preset_count : 4;
                    uint16_t wp[4];
                    char     nm[4][21];
                    uint8_t  idx[4];

                    for (uint8_t p = 0; p < max_p; p++) {
                        uint8_t rec[38];
                        if (f.read(rec, 38) != 38) break;
                        wp[p] = (uint16_t)rec[0x14] | ((uint16_t)rec[0x15] << 8);
                        memcpy(nm[p], rec, 20);
                        nm[p][20] = '\0';
                        idx[p] = p;
                        printf("[PHDR] raw[%d] wPreset=%d name=%.20s\n", p, wp[p], nm[p]);
                    }

                    /* Bubble sort by wPreset ascending */
                    for (uint8_t i = 0; i < max_p; i++) {
                        for (uint8_t j = i + 1; j < max_p; j++) {
                            if (wp[j] < wp[i]) {
                                uint16_t tw = wp[i]; wp[i] = wp[j]; wp[j] = tw;
                                char tn[21]; memcpy(tn, nm[i], 21);
                                memcpy(nm[i], nm[j], 21);
                                memcpy(nm[j], tn, 21);
                                uint8_t ti = idx[i]; idx[i] = idx[j]; idx[j] = ti;
                            }
                        }
                    }

                    /* Store sorted names, build load order */
                    for (uint8_t p = 0; p < max_p; p++) {
                        memcpy(s_loaded_preset_names[p], nm[p], 21);
                    }

                    /* Load in sorted order so prog 0 = lowest wPreset */
                    SF2ToSmpl_LoadCompleteSoundFontSorted(FS_ID_SD_MMC, fullpath,
                                                           idx, max_p);
                }
            }
            f.close();
        }
    }  /* end phdr parse + sorted load */

    printf("\n========================================\n");
    printf(" SF2 LOADED: %s\n", fullpath);
    printf(" Samples: %d   Presets: %d\n",
           Sampler_GetSampleCount(), s_loaded_preset_count);
    for (uint8_t p = 0; p < 4 && s_loaded_preset_names[p][0]; p++) {
        printf("   [%d] %s\n", p, s_loaded_preset_names[p]);
    }
    printf(" Memory:  used=%" PRIu32 "  free=%" PRIu32 "  max=%" PRIu32 "\n",
           Sampler_GetUsedSpace(), Sampler_GetFreeSpace(),
           Sampler_GetMaxSpace());
    printf("========================================\n\n");

    const char *shortName = strrchr(filename, '/');
    if (shortName) shortName++; else shortName = filename;
    strncpy(s_loaded_name[bank], shortName, SD_MAX_FILENAME - 1);
    s_loaded_name[bank][SD_MAX_FILENAME - 1] = '\0';

    /* Quick test: verify each program is selectable.
     * ProgramChange should be a no-op if the sampler has
     * instruments at that program number. */
    printf("[BRIDGE] Testing program select: ");
    for (uint8_t p = 0; p < s_loaded_preset_count && p < 4; p++) {
        Sampler_ProgramChange(0, p);
        printf("p%d=%d ", p, Sampler_GetSampleCount());
    }
    printf("\n");

    /* Default to the bank that was requested */
    Sampler_ProgramChange(0, bank);
    s_last_loaded_bank = bank;
    ESP_LOGI(SD_TAG, "Loaded SF2 → slot %d: %s", bank, s_loaded_name[bank]);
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

uint8_t sd_card_get_preset_count(void)
{
    return s_loaded_preset_count;
}

const char *sd_card_get_preset_name(uint8_t index)
{
    if (index >= 4) return "";
    return s_loaded_preset_names[index];
}
