/*
 * sd_card_bridge.cpp — SD Card Filesystem Bridge (Board C)
 *
 * Uses ESP-IDF SDMMC 4-bit driver + FATFS VFS to mount SD,
 * using custom pins from pin_config_c.h.
 */
#include "sd_card_bridge.h"
#include "esp_attr.h"
#include "pin_config_c.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"
#include "esp_heap_caps.h"

/* SD clock: 40 MHz = SD "High Speed", the fastest the ESP32-S3 SDMMC host can
 * run without 1.8 V signaling (SDR50/DDR50 need level shifting the board does
 * not have).  Mount falls back to 20 MHz default speed if the card or the
 * wiring cannot take it. */
#ifndef SD_CARD_CLK_KHZ
#define SD_CARD_CLK_KHZ SDMMC_FREQ_HIGHSPEED     /* 40000 */
#endif
extern "C" {
#include "amy/amy.h"
}
#include <dirent.h>
#include <string.h>
#include <stdio.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <math.h>
#include <sys/stat.h>
#include "midi_in.h"
#include "amy_bridge.h"      /* amy_bridge_stop_samples() on card removal */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

static const char *SD_TAG = "SD_BRIDGE";
static bool s_sd_mounted = false;
static sdmmc_card_t *s_card = NULL;
static char s_loaded_name[SD_WAV_BANKS][SD_MAX_FILENAME];
static uint8_t s_loaded_bank;
static volatile bool s_syncing;    /* a host is writing the card over SysEx */
static char s_reopen[SD_WAV_BANKS][SD_MAX_FILENAME];   /* banks to reopen after */

/* File-handle pool for AMY's streamed WAV presets.  Handle 0 is reserved
 * (0 = failure on open), so AMY_SD_MAX_OPEN_FILES-1 files can be open at
 * once.  20 handles cover 2 DJ decks + 13 kit keys + spare; the PCM stream
 * windows are allocated from PSRAM by main.cpp's reservation margin. */
#define AMY_SD_MAX_OPEN_FILES 21
#define AMY_SD_STREAM_BUFFER_BYTES (8 * 1024)
static int s_amy_fds[AMY_SD_MAX_OPEN_FILES];
static uint32_t s_amy_pos[AMY_SD_MAX_OPEN_FILES];
/* ESP32-S3 SDMMC cannot DMA from PSRAM, and sdmmc_read_sectors() silently
 * degrades to 512-byte single-sector reads when the buffer is in PSRAM.
 * FatFs reads therefore go through one internal DMA-capable bounce buffer.
 * Use the VFS open/read/lseek API directly: stdio with an unbuffered FILE
 * makes newlib's fread() read one byte per VFS call, which limited these
 * 8 KB reads to ~30 KB/s. */
static uint8_t *s_amy_sd_bounce;
static SemaphoreHandle_t s_amy_sd_bounce_mutex;

static uint32_t amy_sd_open(char *filename, const char *mode)
{
    if (!filename || !mode || mode[0] != 'r') return 0;
    const int fd = open(filename, O_RDONLY);
    if (fd < 0) return 0;
    for (uint32_t handle = 1; handle < AMY_SD_MAX_OPEN_FILES; handle++) {
        if (s_amy_fds[handle] < 0) {
            s_amy_fds[handle] = fd;
            s_amy_pos[handle] = 0;
            return handle;
        }
    }
    close(fd);
    return 0;
}

static uint32_t amy_sd_read(uint32_t handle, uint8_t *bytes, uint32_t len)
{
    if (handle == 0 || handle >= AMY_SD_MAX_OPEN_FILES ||
        s_amy_fds[handle] < 0 || !bytes) {
        return 0;
    }
    const int fd = s_amy_fds[handle];
    if (!s_amy_sd_bounce || !s_amy_sd_bounce_mutex) {
        const ssize_t got = read(fd, bytes, len);
        if (got > 0) {
            s_amy_pos[handle] += (uint32_t)got;
            return (uint32_t)got;
        }
        return 0;
    }
    uint32_t total = 0;
    while (total < len) {
        uint32_t want = len - total;
        if (want > AMY_SD_STREAM_BUFFER_BYTES) {
            want = AMY_SD_STREAM_BUFFER_BYTES;
        }
        const uint32_t pos = s_amy_pos[handle];
        const uint32_t mis = pos & 511U;
        if (mis != 0) {
            const uint32_t to_boundary = 512U - mis;
            if (want > to_boundary) want = to_boundary;
        } else if (want >= 512U) {
            want &= ~511U;
        }
        xSemaphoreTake(s_amy_sd_bounce_mutex, portMAX_DELAY);
        const ssize_t got = read(fd, s_amy_sd_bounce, want);
        if (got > 0) {
            memcpy(bytes + total, s_amy_sd_bounce, (size_t)got);
        }
        xSemaphoreGive(s_amy_sd_bounce_mutex);
        if (got <= 0) break;
        total += (uint32_t)got;
        s_amy_pos[handle] += (uint32_t)got;
        if ((uint32_t)got < want) break;
    }
    return total;
}

static void amy_sd_seek(uint32_t handle, uint32_t pos)
{
    if (handle == 0 || handle >= AMY_SD_MAX_OPEN_FILES ||
        s_amy_fds[handle] < 0) {
        return;
    }
    if (lseek(s_amy_fds[handle], (off_t)pos, SEEK_SET) >= 0) {
        s_amy_pos[handle] = pos;
    }
}

static void amy_sd_close(uint32_t handle)
{
    if (handle > 0 && handle < AMY_SD_MAX_OPEN_FILES && s_amy_fds[handle] >= 0) {
        close(s_amy_fds[handle]);
        s_amy_fds[handle] = -1;
        s_amy_pos[handle] = 0;
    }
}


/* ── Mount-failure diagnostics ───────────────────────────────────────
 * "failed to mount card (13)" (FR_NO_FILESYSTEM) says FatFs did not
 * recognise sector 0, but not why: a blank read, an MBR with no FAT
 * partition and an exFAT volume whose logical sector size differs from the
 * card's all look identical from the outside.  Re-initialise the card and
 * dump what is actually there so a bad/oddly formatted card can be
 * identified without a PC. */
static void sd_probe_boot_sectors(void)
{
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.flags = SDMMC_HOST_FLAG_4BIT;
    host.slot  = SDMMC_HOST_SLOT_1;

    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 4;
    slot.clk = (gpio_num_t)PIN_SD_CLK;
    slot.cmd = (gpio_num_t)PIN_SD_MOSI;
    slot.d0  = (gpio_num_t)PIN_SD_MISO;
    slot.d1  = (gpio_num_t)PIN_SD_DAT1;
    slot.d2  = (gpio_num_t)PIN_SD_DAT2;
    slot.d3  = (gpio_num_t)PIN_SD_CS;

    sdmmc_card_t *card = (sdmmc_card_t *)calloc(1, sizeof(sdmmc_card_t));
    if (!card) return;
    if (host.init() != ESP_OK) {
        ESP_LOGE(SD_TAG, "probe: host init failed");
        free(card);
        return;
    }
    if (sdmmc_host_init_slot(host.slot, &slot) != ESP_OK) {
        ESP_LOGE(SD_TAG, "probe: slot init failed");
        host.deinit();
        return;
    }
    esp_err_t err = sdmmc_card_init(&host, card);
    if (err != ESP_OK) {
        ESP_LOGE(SD_TAG, "probe: card init failed: %s", esp_err_to_name(err));
        free(card);
        host.deinit();
        return;
    }

    static uint8_t sec[512] __attribute__((aligned(4)));
    auto dump = [](uint32_t lba, const uint8_t *b) {
        uint16_t sig = (uint16_t)(b[510] | (b[511] << 8));
        const char *kind = "unknown";
        if (memcmp(b + 3, "EXFAT   ", 8) == 0)      kind = "exFAT VBR";
        else if (memcmp(b + 82, "FAT32   ", 8) == 0) kind = "FAT32 VBR";
        else if (memcmp(b + 54, "FAT", 3) == 0)      kind = "FAT12/16 VBR";
        else if (sig == 0xAA55)                      kind = "MBR/partition table";
        if (lba) {
            ESP_LOGW(SD_TAG, "  LBA %u: %s (sig 0x%04x) type=0x%02x",
                     (unsigned)lba, kind, sig, b[0x1BE + 4]);
        } else {
            ESP_LOGW(SD_TAG, "  LBA 0: %s (sig 0x%04x) bps=%u spc=%u",
                     kind, sig, (unsigned)(b[11] | (b[12] << 8)),
                     (unsigned)b[13]);
        }
        ESP_LOGW(SD_TAG, "    %02x %02x %02x %02x %02x %02x %02x %02x  "
                 "%02x %02x %02x %02x %02x %02x %02x %02x",
                 b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
                 b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]);
    };

    ESP_LOGW(SD_TAG, "probe: card %u-byte sectors, %u sectors",
             (unsigned)card->csd.sector_size,
             (unsigned)card->csd.capacity);
    if (sdmmc_read_sectors(card, sec, 0, 1) != ESP_OK) {
        ESP_LOGE(SD_TAG, "probe: sector 0 read failed");
    } else {
        dump(0, sec);
        /* MBR? Follow the first four partition entries. */
        if (sec[510] == 0x55 && sec[511] == 0xAA && sec[0] != 0xEB &&
            sec[0] != 0xE9 && memcmp(sec + 3, "EXFAT   ", 8) != 0) {
            for (int i = 0; i < 4; i++) {
                const uint8_t *e = sec + 0x1BE + i * 16;
                uint32_t lba = (uint32_t)e[8] | ((uint32_t)e[9] << 8) |
                               ((uint32_t)e[10] << 16) | ((uint32_t)e[11] << 24);
                if (!lba) continue;
                if (sdmmc_read_sectors(card, sec, lba, 1) == ESP_OK) dump(lba, sec);
            }
        }
    }
    free(card);
    host.deinit();
}

/* ── SD INIT ───────────────────────────────────── */
esp_err_t sd_card_init(void)
{
    if (s_sd_mounted) return ESP_OK;
    ESP_LOGI(SD_TAG, "Initialising SD card (SDMMC 4-bit)...");

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.flags = SDMMC_HOST_FLAG_4BIT;
    host.slot = SDMMC_HOST_SLOT_1;
    host.max_freq_khz = SD_CARD_CLK_KHZ;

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
        .max_files = 24,               /* 20 AMY stream handles + listing/ops */
        .allocation_unit_size = 16 * 1024,
    };

    esp_err_t ret = esp_vfs_fat_sdmmc_mount("/sdcard", &host, &slot,
                                             &mount, &s_card);
    if (ret != ESP_OK && host.max_freq_khz > SDMMC_FREQ_DEFAULT) {
        /* High-speed timing can fail on long/loose wiring — fall back to the
         * SD default-speed clock rather than leaving the card unmounted. */
        ESP_LOGW(SD_TAG, "mount at %d kHz failed (%s) — retrying at %d kHz",
                 (int)host.max_freq_khz, esp_err_to_name(ret),
                 (int)SDMMC_FREQ_DEFAULT);
        host.max_freq_khz = SDMMC_FREQ_DEFAULT;
        ret = esp_vfs_fat_sdmmc_mount("/sdcard", &host, &slot, &mount, &s_card);
    }
    if (ret != ESP_OK) {
        ESP_LOGE(SD_TAG, "SD mount failed: %s", esp_err_to_name(ret));
        sd_probe_boot_sectors();
        return ret;
    }

    ESP_LOGI(SD_TAG, "SD clock: %d kHz requested (%s mode, 4-bit)",
             (int)host.max_freq_khz,
             host.max_freq_khz >= SDMMC_FREQ_HIGHSPEED ? "high speed"
                                                       : "default speed");
    if (host.get_real_freq) {
        int real_khz = 0;
        if (host.get_real_freq(host.slot, &real_khz) == ESP_OK) {
            ESP_LOGI(SD_TAG, "SD clock in use: %d kHz", real_khz);
        }
    }
    sdmmc_card_print_info(stdout, s_card);

    if (!s_amy_sd_bounce_mutex) {
        s_amy_sd_bounce_mutex = xSemaphoreCreateMutex();
    }
    for (uint32_t h = 0; h < AMY_SD_MAX_OPEN_FILES; h++) {
        s_amy_fds[h] = -1;
        s_amy_pos[h] = 0;
    }
    if (!s_amy_sd_bounce) {
        s_amy_sd_bounce = (uint8_t *)heap_caps_aligned_alloc(
            512, AMY_SD_STREAM_BUFFER_BYTES,
            MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
        if (!s_amy_sd_bounce) {
            s_amy_sd_bounce = (uint8_t *)heap_caps_aligned_alloc(
                512, AMY_SD_STREAM_BUFFER_BYTES,
                MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        }
        if (s_amy_sd_bounce) {
            ESP_LOGI(SD_TAG, "AMY stream bounce buffer: %u KB internal DMA",
                     (unsigned)(AMY_SD_STREAM_BUFFER_BYTES / 1024));
        } else {
            ESP_LOGW(SD_TAG, "AMY stream bounce buffer allocation failed; SD reads will be slow");
        }
    }

    ESP_LOGI(SD_TAG, "SD mounted: %llu MB",
             (uint64_t)((uint64_t)s_card->csd.capacity * s_card->csd.sector_size)
             / (1024 * 1024));
    s_sd_mounted = true;
    amy_global.config.amy_external_fopen_hook = amy_sd_open;
    amy_global.config.amy_external_fread_hook = amy_sd_read;
    amy_global.config.amy_external_fseek_hook = amy_sd_seek;
    amy_global.config.amy_external_fclose_hook = amy_sd_close;
    return ESP_OK;
}

bool sd_card_is_mounted(void) { return s_sd_mounted; }

/* Called when the card-detect switch says the card was pulled out (also
 * safe directly): stop anything that streams from the card, close every
 * open FILE, then unmount so a new card can be mounted cleanly. */
esp_err_t sd_card_unmount(void)
{
    if (!s_sd_mounted) return ESP_OK;

    /* The audio task may be mid-read from a stream: stop playback first and
     * let it act before pulling the files out from under it. */
    amy_bridge_stop_samples();
    vTaskDelay(pdMS_TO_TICKS(50));

    for (uint8_t bank = 0; bank < SD_WAV_BANKS; bank++) {
        pcm_unload_preset(sd_card_get_wav_preset(bank));
        s_loaded_name[bank][0] = '\0';
        s_reopen[bank][0] = '\0';
    }
    /* Close any AMY stream handle the presets did not own. */
    for (uint32_t h = 1; h < AMY_SD_MAX_OPEN_FILES; h++) amy_sd_close(h);
    s_loaded_bank = 0;

    /* Down before the unmount so other tasks' list/load calls bail out
     * instead of walking a filesystem that is going away. */
    s_sd_mounted = false;
    esp_err_t err = esp_vfs_fat_sdcard_unmount("/sdcard", s_card);
    s_card = NULL;
    ESP_LOGI(SD_TAG, "SD unmounted (%s)", esp_err_to_name(err));
    return err;
}

sdmmc_card_t *sd_card_handle(void) { return s_sd_mounted ? s_card : NULL; }

/* ── FILE LISTING ──────────────────────────────── */
static bool is_wav_ext(const char *name) {
    const char *e = strrchr(name, '.');
    return e && (strcasecmp(e, ".wav") == 0);
}
static bool is_sf2_ext(const char *name) {
    const char *e = strrchr(name, '.');
    return e && (strcasecmp(e, ".sf2") == 0);
}
static bool is_mp3_ext(const char *name) {
    const char *e = strrchr(name, '.');
    return e && (strcasecmp(e, ".mp3") == 0);
}

/* Relative SD path validation: "" = root, else "dir/sub/file.wav".
 * Rejects absolute paths, "..", drive markers and over-long names so a
 * path from Board A can never escape /sdcard. */
static bool rel_path_ok(const char *p)
{
    if (!p) return true;
    if (p[0] == '/') return false;
    if (strstr(p, "..")) return false;
    if (strchr(p, ':')) return false;
    return strlen(p) < 96;
}

esp_err_t sd_card_list_dir(const char *rel_path, int start,
                           sd_file_entry_t *entries, int max_entries,
                           int *out_count, int *out_total)
{
    if (!s_sd_mounted || !out_count) return ESP_FAIL;
    *out_count = 0;
    if (out_total) *out_total = 0;
    if (start < 0) start = 0;

    /* Build the directory path: "" = card root, else /sdcard/<rel>. */
    char base[128];
    if (rel_path && rel_path[0]) {
        if (!rel_path_ok(rel_path)) return ESP_ERR_INVALID_ARG;
        snprintf(base, sizeof(base), "/sdcard/%s", rel_path);
        size_t bl = strlen(base);
        if (bl && base[bl - 1] == '/') base[bl - 1] = '\0';
    } else {
        snprintf(base, sizeof(base), "/sdcard");
    }

    DIR *dir = opendir(base);
    if (!dir) return ESP_FAIL;

    /* Every page reads the whole folder, so that the total is known and the
     * same filter numbers the entries the same way on every page. Only the
     * entries returned are stat()ed; the rest use the directory entry's type,
     * as stat() on FAT is slow. */
    int index = 0;
    struct dirent *de;
    while ((de = readdir(dir))) {
        const char *name = de->d_name;
        if (name[0] == '.') continue;  /* ._ AppleDouble and other hidden metadata */
        if (strlen(name) >= SD_MAX_FILENAME) {
            ESP_LOGW(SD_TAG, "Skipping filename over 120 bytes: %s", name);
            continue;
        }

        char full[256];
        snprintf(full, sizeof(full), "%s/%s", base, name);
        struct stat st;
        bool have_stat = false;
        bool isdir;
        if (de->d_type == DT_DIR || de->d_type == DT_REG) {
            isdir = de->d_type == DT_DIR;
        } else {
            if (stat(full, &st) != 0) continue;
            have_stat = true;
            isdir = S_ISDIR(st.st_mode);
        }
        /* Directories always list; files only when WAV/SF2/MP3 */
        if (!isdir && !is_wav_ext(name) && !is_sf2_ext(name) &&
            !is_mp3_ext(name)) continue;

        if (index >= start && *out_count < max_entries) {
            if (!isdir && !have_stat && stat(full, &st) == 0) have_stat = true;
            sd_file_entry_t *e = &entries[*out_count];
            strncpy(e->name, name, SD_MAX_FILENAME - 1);
            e->name[SD_MAX_FILENAME - 1] = '\0';
            e->size = (isdir || !have_stat) ? 0 : st.st_size;
            e->is_dir = isdir;
            e->is_wav = !isdir && is_wav_ext(name);
            e->is_sf2 = !isdir && is_sf2_ext(name);
            e->is_mp3 = !isdir && is_mp3_ext(name);
            (*out_count)++;
        }
        index++;
    }
    closedir(dir);
    if (out_total) *out_total = index;
    return ESP_OK;
}

/* ── Debug: SD test content (directory-browser testing) ── */
static esp_err_t write_test_wav(const char *path, uint32_t rate,
                                uint16_t freq, float secs)
{
    FILE *f = fopen(path, "wb");
    if (!f) {
        ESP_LOGE(SD_TAG, "test wav: open %s failed (%s)", path, strerror(errno));
        return ESP_FAIL;
    }
    uint32_t frames = (uint32_t)((float)rate * secs);
    uint32_t data_bytes = frames * 2u;
    uint8_t h[44];
    memcpy(h, "RIFF", 4);
    uint32_t riff = 36u + data_bytes;
    memcpy(h + 4, &riff, 4);
    memcpy(h + 8, "WAVEfmt ", 8);
    uint32_t fmtsz = 16;
    memcpy(h + 16, &fmtsz, 4);
    uint16_t pcm = 1, ch = 1, ba = 2, bits = 16;
    memcpy(h + 20, &pcm, 2);
    memcpy(h + 22, &ch, 2);
    memcpy(h + 24, &rate, 4);
    uint32_t br = rate * 2u;
    memcpy(h + 28, &br, 4);
    memcpy(h + 32, &ba, 2);
    memcpy(h + 34, &bits, 2);
    memcpy(h + 36, "data", 4);
    memcpy(h + 40, &data_bytes, 4);
    bool ok = fwrite(h, 1, 44, f) == 44;
    for (uint32_t i = 0; ok && i < frames; i++) {
        float t = (float)i / (float)rate;
        int16_t s = (int16_t)(12000.0f * sinf(6.2831853f * (float)freq * t));
        if (fwrite(&s, 1, 2, f) != 2) ok = false;
    }
    fclose(f);
    if (ok) ESP_LOGI(SD_TAG, "test wav: wrote %s (%u frames)", path, frames);
    return ok ? ESP_OK : ESP_FAIL;
}

esp_err_t sd_card_make_test_files(void)
{
    if (!s_sd_mounted) return ESP_FAIL;
    mkdir("/sdcard/testdir", 0777);          /* exists = fine */
    mkdir("/sdcard/testdir/empty", 0777);    /* shows an empty folder */
    esp_err_t r1 = write_test_wav("/sdcard/root_tone.wav", 48000, 440, 0.6f);
    esp_err_t r2 = write_test_wav("/sdcard/testdir/sub_tone.wav", 48000, 660, 0.6f);
    ESP_LOGI(SD_TAG, "Test files: root=%d sub=%d", (int)r1, (int)r2);
    midi_in_card_changed("");
    return (r1 == ESP_OK && r2 == ESP_OK) ? ESP_OK : ESP_FAIL;
}

/* ── STREAMED AUDIO FILE PRESETS ── */
static esp_err_t sd_card_load_audio_file(const char *filename, uint8_t bank,
                                         bool allow_mp3)
{
    if (!s_sd_mounted || !filename || bank >= SD_WAV_BANKS) return ESP_ERR_INVALID_ARG;
    if (s_syncing) return ESP_ERR_INVALID_STATE;   /* no streaming during a sync */
    if (!filename[0] || !rel_path_ok(filename)) return ESP_ERR_INVALID_ARG;
    const bool wav = is_wav_ext(filename);
    const bool mp3 = is_mp3_ext(filename);
    if (!wav && !(allow_mp3 && mp3)) return ESP_ERR_NOT_SUPPORTED;

    char path[sizeof(amy_global.transfer_filename)];
    int written = snprintf(path, sizeof(path), "/sdcard/%s", filename);
    if (written < 0 || written >= (int)sizeof(path)) return ESP_ERR_INVALID_SIZE;

    struct stat st;
    if (stat(path, &st) != 0 || !S_ISREG(st.st_mode)) {
        ESP_LOGE(SD_TAG, "Audio file not found: %s (%s)", path, strerror(errno));
        return ESP_ERR_NOT_FOUND;
    }

    amy_global.transfer_stored_bytes = 60;
    amy_global.transfer_file_handle = sd_card_get_wav_preset(bank);
    strncpy(amy_global.transfer_filename, path,
            sizeof(amy_global.transfer_filename) - 1);
    amy_global.transfer_filename[sizeof(amy_global.transfer_filename) - 1] = '\0';
    if (!pcm_load_file()) {
        ESP_LOGE(SD_TAG, "%s open/parse failed: %s", wav ? "WAV" : "MP3", path);
        return ESP_FAIL;
    }

    strncpy(s_loaded_name[bank], filename, SD_MAX_FILENAME - 1);
    s_loaded_name[bank][SD_MAX_FILENAME - 1] = '\0';
    s_loaded_bank = bank;
    ESP_LOGI(SD_TAG, "%s bank %u preset %u: %s", wav ? "WAV" : "MP3", bank,
             sd_card_get_wav_preset(bank), filename);
    return ESP_OK;
}

esp_err_t sd_card_load_dj_wav(const char *filename, uint8_t bank)
{
    return sd_card_load_audio_file(filename, bank, true);
}

esp_err_t sd_card_load_wav(const char *filename, uint8_t bank)
{
    /* The AMY sampler path keeps WAV-only: MP3 decoding is a single-stream
     * Turntable feature, not a polyphonic sampler bank resource. */
    return sd_card_load_audio_file(filename, bank, false);
}

esp_err_t sd_card_unload_wav(uint8_t bank)
{
    if (!s_sd_mounted || bank >= SD_WAV_BANKS) return ESP_ERR_INVALID_ARG;
    /* pcm_unload_preset closes the stream FILE and frees its buffers
     * (no-op when the bank is already empty). */
    pcm_unload_preset(sd_card_get_wav_preset(bank));
    s_loaded_name[bank][0] = '\0';
    s_reopen[bank][0] = '\0';
    ESP_LOGI(SD_TAG, "WAV bank %u unloaded", bank);
    return ESP_OK;
}

void sd_card_sync_begin(void)
{
    s_syncing = true;
    for (uint8_t bank = 0; bank < SD_WAV_BANKS; bank++) {
        if (!s_loaded_name[bank][0]) continue;
        char name[SD_MAX_FILENAME];
        strlcpy(name, s_loaded_name[bank], sizeof(name));
        sd_card_unload_wav(bank);
        strlcpy(s_reopen[bank], name, SD_MAX_FILENAME);
    }
}

void sd_card_sync_end(void)
{
    s_syncing = false;
    for (uint8_t bank = 0; bank < SD_WAV_BANKS; bank++) {
        if (!s_reopen[bank][0]) continue;
        /* A file the sync removed leaves its bank empty. */
        if (bank < 2) sd_card_load_dj_wav(s_reopen[bank], bank);
        else sd_card_load_wav(s_reopen[bank], bank);
        s_reopen[bank][0] = '\0';
    }
}

bool sd_card_syncing(void) { return s_syncing; }

uint16_t sd_card_get_wav_preset(uint8_t bank)
{
    return (uint16_t)(SD_WAV_PRESET_BASE + bank);
}

esp_err_t sd_card_get_wav_info(uint8_t bank, uint32_t *sample_rate_hz,
                               uint8_t *channels, uint32_t *total_frames)
{
    if (bank >= SD_WAV_BANKS || s_loaded_name[bank][0] == '\0') return ESP_ERR_NOT_FOUND;
    if (!pcm_get_file_info(sd_card_get_wav_preset(bank), sample_rate_hz,
                           channels, total_frames)) return ESP_ERR_NOT_FOUND;
    return ESP_OK;
}

/* ── WAV header parse (shared by probe + waveform) ──
 * Walks RIFF chunks on an open FILE, returning the data chunk location
 * plus sample rate / channel count / sample width.  Accepts 16-, 24- and
 * 32-bit integer PCM (AMY narrows wider samples to 16 bits as they stream). */
static esp_err_t wav_parse_stream(FILE *f, uint32_t *data_off, uint32_t *data_size,
                                  uint32_t *rate, uint8_t *channels,
                                  uint8_t *bytes_per_sample)
{
    char hdr[12];
    if (fread(hdr, 1, 12, f) != 12 || memcmp(hdr, "RIFF", 4) != 0 ||
        memcmp(hdr + 8, "WAVE", 4) != 0) {
        return ESP_FAIL;
    }
    *data_off = 0;
    *data_size = 0;
    *rate = 0;
    *channels = 0;
    if (bytes_per_sample) *bytes_per_sample = 0;
    uint8_t bps = 0;
    for (;;) {
        uint8_t ck[8];
        if (fread(ck, 1, 8, f) != 8) break;
        uint32_t csz = (uint32_t)ck[4] | ((uint32_t)ck[5] << 8) |
                       ((uint32_t)ck[6] << 16) | ((uint32_t)ck[7] << 24);
        if (memcmp(ck, "fmt ", 4) == 0) {
            uint8_t fmt[40];
            uint32_t want = csz < sizeof(fmt) ? csz : (uint32_t)sizeof(fmt);
            if (want < 16 || fread(fmt, 1, want, f) != want) break;
            uint16_t format = (uint16_t)(fmt[0] | (fmt[1] << 8));
            *channels = fmt[2];
            *rate = (uint32_t)fmt[4] | ((uint32_t)fmt[5] << 8) |
                    ((uint32_t)fmt[6] << 16) | ((uint32_t)fmt[7] << 24);
            uint16_t bits = (uint16_t)(fmt[14] | (fmt[15] << 8));
            if (format == 0xFFFE && want >= 40) {
                /* WAVE_FORMAT_EXTENSIBLE: the real format tag is the first
                 * two bytes of the SubFormat GUID at offset 24. */
                format = (uint16_t)(fmt[24] | (fmt[25] << 8));
            }
            if (format == 1 && (bits == 16 || bits == 24 || bits == 32)) {
                bps = (uint8_t)(bits / 8);
            }
            if (csz > want) {
                fseek(f, (long)(csz - want + (csz & 1)), SEEK_CUR);
            } else if (csz & 1) {
                fseek(f, 1, SEEK_CUR);
            }
        } else if (memcmp(ck, "data", 4) == 0) {
            *data_off = (uint32_t)ftell(f);
            *data_size = csz;
            break;
        } else {
            fseek(f, (long)(csz + (csz & 1)), SEEK_CUR);
        }
    }
    if (*data_off == 0 || *data_size == 0 || bps == 0 || *channels == 0) {
        return ESP_FAIL;
    }
    if (bytes_per_sample) *bytes_per_sample = bps;
    return ESP_OK;
}

static bool wav_name_ok(const char *filename)
{
    return filename && filename[0] && rel_path_ok(filename) &&
           is_wav_ext(filename);
}

/* Probe a root-directory WAV: parse its header only (no bank, no stream
 * kept open).  Used by CMD_SLOT_SET (board A's slot file records). */
esp_err_t sd_card_probe_wav(const char *filename, uint32_t *sample_rate_hz,
                            uint8_t *channels, uint32_t *total_frames)
{
    if (!s_sd_mounted || !wav_name_ok(filename)) return ESP_ERR_INVALID_ARG;
    char path[sizeof(amy_global.transfer_filename)];
    snprintf(path, sizeof(path), "/sdcard/%s", filename);
    FILE *f = fopen(path, "r");
    if (!f) return ESP_ERR_NOT_FOUND;
    uint32_t off = 0, size = 0, rate = 0;
    uint8_t ch = 0, bps = 0;
    esp_err_t e = wav_parse_stream(f, &off, &size, &rate, &ch, &bps);
    fclose(f);
    if (e != ESP_OK) return e;
    if (sample_rate_hz) *sample_rate_hz = rate;
    if (channels) *channels = ch;
    if (total_frames) *total_frames = size / ((uint32_t)ch * bps);
    return ESP_OK;
}

/* ── Waveform envelope (trim editor) ───────────────
 * Parses the WAV header, then decimates the PCM data into min/max
 * pairs.  Short files are read whole; long files are sampled with
 * strided 32 KB windows so the total read stays around 2-3 MB.
 * Mixdown = interleaved samples treated as one stream (display only). */
#define WF_WINDOW_BYTES   32768
#define WF_MAX_WINDOWS    96
#define WF_FULL_READ_LIMIT (2u * 1024u * 1024u)

esp_err_t sd_card_build_waveform(const char *filename, int8_t *out_min,
                                 int8_t *out_max, uint16_t buckets)
{
    if (!s_sd_mounted || !wav_name_ok(filename) || !out_min || !out_max ||
        buckets == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    char path[sizeof(amy_global.transfer_filename)];
    snprintf(path, sizeof(path), "/sdcard/%s", filename);
    FILE *f = fopen(path, "r");
    if (!f) return ESP_ERR_NOT_FOUND;

    uint32_t data_off = 0, data_size = 0, rate = 0;
    uint8_t ch = 0, bps = 0;
    if (wav_parse_stream(f, &data_off, &data_size, &rate, &ch, &bps) != ESP_OK) {
        fclose(f);
        return ESP_FAIL;
    }

    static int16_t wf_min[240];
    static int16_t wf_max[240];
    memset(wf_min, 0x7F, sizeof(wf_min));        /* +32767 */
    for (int i = 0; i < 240; i++) wf_max[i] = (int16_t)-32768;

    uint32_t total_samples = data_size / bps;
    if (total_samples == 0) {
        fclose(f);
        return ESP_FAIL;
    }

    /* Window width in whole samples so every window starts on a sample
     * boundary for 24-bit files too (32768 is not a multiple of 3). */
    uint32_t window_bytes = (WF_WINDOW_BYTES / bps) * bps;
    bool full_read = data_size <= WF_FULL_READ_LIMIT;
    uint32_t stride_bytes = full_read ? 0 : (data_size / WF_MAX_WINDOWS);
    stride_bytes -= stride_bytes % bps;
    if (stride_bytes == 0) stride_bytes = window_bytes;
    uint32_t n_windows = full_read
                             ? (data_size + window_bytes - 1) / window_bytes
                             : WF_MAX_WINDOWS;
    if (n_windows == 0) n_windows = 1;

    static uint8_t wraw[WF_WINDOW_BYTES] EXT_RAM_BSS_ATTR;
    for (uint32_t w = 0; w < n_windows; w++) {
        /* Yield between windows: a 5-minute WAV takes seconds to scan and
         * this runs in the UART task — without the yield the heartbeat
         * stops and Board A thinks we rebooted (and other commands stall
         * behind the scan). */
        if ((w & 3U) == 0U) vTaskDelay(1);
        uint32_t pos = full_read ? (w * window_bytes) : (w * stride_bytes);
        if (pos >= data_size) break;
        /* Region this window REPRESENTS: the whole stride up to the next
         * window (full read: just its own bytes).  Spreading each
         * window's samples across its full region keeps every bucket
         * covered — otherwise a 5-minute file renders as a comb with
         * gaps between the sampled windows. */
        uint32_t region_end = full_read
                                  ? (pos + window_bytes)
                                  : ((w + 1 < WF_MAX_WINDOWS)
                                         ? ((w + 1) * stride_bytes)
                                         : data_size);
        if (region_end > data_size) region_end = data_size;
        if (region_end <= pos) region_end = pos + bps;

        fseek(f, (long)(data_off + pos), SEEK_SET);
        uint32_t want = data_size - pos;
        if (want > window_bytes) want = window_bytes;
        size_t rd = fread(wraw, 1, want, f);
        uint32_t samples = (uint32_t)(rd / bps);
        uint32_t b0 = (uint32_t)(((uint64_t)(pos / bps) * buckets) / total_samples);
        uint32_t b1 = (uint32_t)(((uint64_t)(region_end / bps) * buckets) / total_samples);
        if (b0 >= buckets) b0 = buckets - 1;
        if (b1 <= b0) b1 = b0 + 1;
        if (b1 > buckets) b1 = buckets;
        uint32_t span = b1 - b0;
        for (uint32_t i = 0; i < samples; i++) {
            uint32_t b = b0 + (uint32_t)(((uint64_t)i * span) / samples);
            if (b >= buckets) b = buckets - 1;
            /* Keep the top 16 bits of the sample (little-endian PCM). */
            const uint8_t *s = wraw + (size_t)i * bps;
            int16_t v = (int16_t)((uint16_t)s[bps - 2] |
                                  ((uint16_t)s[bps - 1] << 8));
            if (v < wf_min[b]) wf_min[b] = v;
            if (v > wf_max[b]) wf_max[b] = v;
        }
    }
    fclose(f);

    for (uint16_t b = 0; b < buckets; b++) {
        if (wf_max[b] == (int16_t)-32768) {       /* window never hit it */
            out_min[b] = 0;
            out_max[b] = 0;
        } else {
            out_min[b] = (int8_t)(wf_min[b] >> 8);
            out_max[b] = (int8_t)(wf_max[b] >> 8);
        }
    }
    return ESP_OK;
}

const char *sd_card_get_loaded_name(uint8_t bank)
{
    return bank < SD_WAV_BANKS ? s_loaded_name[bank] : "";
}

uint8_t sd_card_get_loaded_bank(void) { return s_loaded_bank; }
uint8_t sd_card_get_loaded_program(void) { return 0; }
uint8_t sd_card_get_preset_count(void) { return 0; }
const char *sd_card_get_preset_name(uint8_t idx) { (void)idx; return ""; }
uint8_t sd_card_get_slot_program(uint8_t slot) { (void)slot; return 0; }
esp_err_t sd_card_load_sf2(const char *filename, uint8_t bank, uint8_t idx) {
    (void)filename; (void)bank; (void)idx; return ESP_FAIL;
}
esp_err_t sd_card_list_presets(const char *filename, uint8_t *out_count,
                               char (*out_names)[21], uint8_t *out_idx) {
    (void)filename; *out_count = 0;
    if (out_idx) *out_idx = 0;
    return ESP_FAIL;
}
