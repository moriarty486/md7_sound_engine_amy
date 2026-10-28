/*
 * sd_speed_loop.c — TEMPORARY bench tool
 *
 * Keeps writing and reading a 1 MB file on the SD card and prints the
 * throughput of every pass to the USB serial terminal, so the SD bus lines
 * (CLK / CMD / DAT0) can be probed with a scope while the transfer runs.
 *
 * Enable/disable with SD_SPEED_LOOP below (0 = start() does nothing).
 * Output looks like:
 *   SDLOOP it=3 WRITE 1 MB in 3120 ms = 328 KB/s (0.32 MB/s)
 *   SDLOOP it=3 READ  1 MB in 1180 ms = 867 KB/s (0.85 MB/s)
 */
#include "sd_speed_loop.h"

#include "sd_card_bridge.h"
#include "sdmmc_cmd.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdio.h>
#include <string.h>

#define SD_SPEED_LOOP 1     /* ← set to 0 to disable the test */

#define LOOP_PATH       "/sdcard/sdloop.tmp"
#define LOOP_TOTAL      (1024u * 1024u)          /* 1 MB per pass */
#define LOOP_CHUNK      (16u * 1024u)            /* 16 KB I/O chunk */
#define LOOP_DELAY_MS   200                      /* pause between passes */
#define RAW_BYTES       (1024u * 1024u)     /* raw bus probe size */
/* Set to 1 to deliberately corrupt one byte before the CRC compare, so the
 * mismatch path can be proven to work.  Must be 0 for normal use. */
#define LOOP_CORRUPT_TEST 0
#define LOOP_START_MS   5000                     /* let the console settle */

static const char *TAG = "SDLOOP";

static uint32_t s_errors = 0;

static volatile bool s_running = false;
static volatile bool s_stop    = false;

/* Fill the buffer so the card really receives varying data (not a hole). */
static void fill_chunk(uint8_t *buf, uint32_t offset)
{
    for (size_t i = 0; i < LOOP_CHUNK; i++) buf[i] = (uint8_t)(offset + i);
}

static void report(uint32_t iter, const char *what, uint32_t bytes, int64_t us)
{
    if (us <= 0) us = 1;
    const uint32_t kbps = (uint32_t)((uint64_t)bytes * 1000000u / (uint64_t)us / 1024u);
    const uint32_t hundredths = (uint32_t)((uint64_t)kbps * 100u / 1024u); /* MB/s ×100 */
    printf("SDLOOP it=%u %s %u KB in %u ms = %u KB/s (%u.%02u MB/s)\n",
           (unsigned)iter, what, (unsigned)(bytes / 1024u), (unsigned)(us / 1000),
           (unsigned)kbps, (unsigned)(hundredths / 100u),
           (unsigned)(hundredths % 100u));
}

/* One 1 MB write; returns bytes written (0 on error) and the elapsed time.
 * *out_crc is the CRC32 of the bytes handed to the filesystem — the reference
 * the read-back has to match. */
static uint32_t write_pass(uint8_t *buf, int64_t *out_us, uint32_t *out_crc)
{
    FILE *f = fopen(LOOP_PATH, "wb");
    if (!f) {
        printf("SDLOOP write: cannot open %s\n", LOOP_PATH);
        return 0;
    }
    const int64_t t0 = esp_timer_get_time();
    uint32_t done = 0;
    uint32_t crc = 0;                       /* CRC over the source bytes */
    while (done < LOOP_TOTAL) {
        fill_chunk(buf, done);
        if (fwrite(buf, 1, LOOP_CHUNK, f) != LOOP_CHUNK) {
            printf("SDLOOP write: short fwrite at %u\n", (unsigned)done);
            break;
        }
        crc = esp_rom_crc32_le(crc, buf, LOOP_CHUNK);
        done += LOOP_CHUNK;
    }
    if (fclose(f) != 0) {          /* flushes stdio + FAT metadata */
        printf("SDLOOP write: fclose failed\n");
        return 0;
    }
    *out_us  = esp_timer_get_time() - t0;
    *out_crc = crc;
    return done;
}

/* One full read-back of the 1 MB file. */
/* Raw sector read straight off the bus (no FAT, no stdio).  This is the
 * card/bus ceiling — compare it with the READ line to see the filesystem
 * overhead.  Read-only: the sectors are never written, so the volume is
 * untouched. */
static uint32_t raw_read_pass(uint8_t *buf, int64_t *out_us)
{
    sdmmc_card_t *card = sd_card_handle();
    if (!card) return 0;
    /* Start well past the FAT area; reading (never writing) is harmless. */
    const uint32_t first_sector = 4096;
    const size_t   nsec = RAW_BYTES / 512u;
    const int64_t t0 = esp_timer_get_time();
    esp_err_t err = sdmmc_read_sectors(card, buf, first_sector, nsec);
    *out_us = esp_timer_get_time() - t0;
    if (err != ESP_OK) {
        printf("SDLOOP raw read error: %s\n", esp_err_to_name(err));
        return 0;
    }
    return (uint32_t)(nsec * 512u);
}

static uint32_t read_pass(uint8_t *buf, int64_t *out_us, uint32_t *out_crc)
{
    FILE *f = fopen(LOOP_PATH, "rb");
    if (!f) {
        printf("SDLOOP read: cannot open %s\n", LOOP_PATH);
        return 0;
    }
    const int64_t t0 = esp_timer_get_time();
    uint32_t done = 0;
    uint32_t crc = 0;
    while (done < LOOP_TOTAL) {
        size_t n = fread(buf, 1, LOOP_CHUNK, f);
        if (n == 0) break;
#if LOOP_CORRUPT_TEST
        if (done == 0 && n > 16) buf[16] ^= 0x5A;   /* break the payload */
#endif
        crc = esp_rom_crc32_le(crc, buf, (uint32_t)n);
        done += (uint32_t)n;
    }
    fclose(f);
    *out_us  = esp_timer_get_time() - t0;
    *out_crc = crc;
    return done;
}

static void sd_speed_loop_task(void *arg)
{
    (void)arg;

    vTaskDelay(pdMS_TO_TICKS(LOOP_START_MS));

    if (!sd_card_is_mounted()) {
        ESP_LOGI(TAG, "card not mounted yet — retrying");
        sd_card_init();
    }
    if (!sd_card_is_mounted()) {
        printf("SDLOOP: no SD card mounted, test not started\n");
        s_running = false;
        vTaskDelete(NULL);
        return;
    }

    /* PSRAM first (plenty free), internal heap as the fallback. */
    uint8_t *buf = (uint8_t *)heap_caps_malloc(LOOP_CHUNK, MALLOC_CAP_SPIRAM);
    if (!buf) buf = (uint8_t *)malloc(LOOP_CHUNK);
    /* One-shot 1 MB buffer for the raw (no-FAT) bus benchmark. */
    uint8_t *raw = (uint8_t *)heap_caps_malloc(RAW_BYTES, MALLOC_CAP_SPIRAM);
    if (!buf) {
        printf("SDLOOP: %u-byte buffer allocation failed\n", (unsigned)LOOP_CHUNK);
        s_running = false;
        vTaskDelete(NULL);
        return;
    }

    /* Sanity-check the CRC primitive once: CRC32-Ethernet of "123456789"
     * is 0xCBF43926.  If this ever prints BAD the verify lines are void. */
    {
        const uint32_t v = esp_rom_crc32_le(0, (const uint8_t *)"123456789", 9);
        printf("SDLOOP crc self-test = 0x%08X %s\n", (unsigned)v,
               v == 0xCBF43926u ? "OK" : "BAD");
    }

    remove(LOOP_PATH);            /* start from a clean file */
    printf("SDLOOP start: %s, %u KB per pass, %u KB chunks\n",
           LOOP_PATH, (unsigned)(LOOP_TOTAL / 1024u),
           (unsigned)(LOOP_CHUNK / 1024u));

    uint32_t it = 0;
    while (!s_stop) {
        it++;
        int64_t us_w = 0, us_r = 0;
        uint32_t crc_w = 0, crc_r = 0;
        uint32_t w = write_pass(buf, &us_w, &crc_w);
        uint32_t r = read_pass(buf, &us_r, &crc_r);

        if (w) report(it, "WRITE", w, us_w);
        else   printf("SDLOOP it=%u WRITE failed\n", (unsigned)it);
        if (r) report(it, "READ ", r, us_r);
        else   printf("SDLOOP it=%u READ  failed\n", (unsigned)it);

        /* Integrity: the CRC of the bytes written must come back unchanged,
         * and the file must hold exactly the bytes we asked for. */
        if (w && r) {
            const bool size_ok = (w == r) && (r == LOOP_TOTAL);
            const bool crc_ok  = (crc_w == crc_r);
            printf("SDLOOP it=%u VERIFY %s size=%u/%u crc 0x%08X/%s0x%08X\n",
                   (unsigned)it,
                   (size_ok && crc_ok) ? "OK  " : "FAIL",
                   (unsigned)r, (unsigned)LOOP_TOTAL,
                   (unsigned)crc_w,
                   crc_ok ? "=" : "!=",
                   (unsigned)crc_r);
            if (!(size_ok && crc_ok)) s_errors++;
        }

        /* Every pass also measures the raw-bus ceiling once. */
        if (raw) {
            int64_t us_raw = 0;
            uint32_t rw = raw_read_pass(raw, &us_raw);
            if (rw) report(it, "RAW  ", rw, us_raw);
        }

        vTaskDelay(pdMS_TO_TICKS(LOOP_DELAY_MS));
    }

    free(buf);
    free(raw);
    printf("SDLOOP stopped after %u passes, %u integrity error(s)\n",
           (unsigned)it, (unsigned)s_errors);
    s_running = false;
    vTaskDelete(NULL);
}

void sd_speed_loop_start(void)
{
#if SD_SPEED_LOOP
    if (s_running) return;
    s_running = true;
    s_stop    = false;
    xTaskCreate(sd_speed_loop_task, "sd_speed_loop", 6144, NULL, 6, NULL);
#endif
}

void sd_speed_loop_stop(void)
{
    s_stop = true;
}

bool sd_speed_loop_active(void)
{
    return s_running;
}
