/*
 * md7_card_esp.c — the SD card commands' hooks into Board C: card
 * information from FatFs, SHA-256 on the hardware, and what stops and
 * resumes around a sync (spec §6.3).
 */
#include "md7_card_esp.h"
#include "midi_in.h"

#include <string.h>

#include "esp_vfs_fat.h"
#include "ff.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mbedtls/sha256.h"

#include "amy_bridge.h"
#include "load_info.h"
#include "md7_protocol.h"
#include "mic_recorder.h"
#include "patch_edits.h"
#include "sd_card_bridge.h"

_Static_assert(sizeof(mbedtls_sha256_context) <= sizeof(md7_sha256_t),
               "md7_sha256_t is too small for mbedtls");

static bool mounted(void *ctx)
{
    (void)ctx;
    return sd_card_is_mounted();
}

static bool info(void *ctx, uint32_t *total_kib, uint32_t *free_kib,
                 uint32_t *serial, char label[MD7_STR_MAX + 1])
{
    (void)ctx;
    uint64_t total = 0, free_bytes = 0;
    if (esp_vfs_fat_info("/sdcard", &total, &free_bytes) != ESP_OK) return false;
    *total_kib = (uint32_t)(total / 1024);
    *free_kib = (uint32_t)(free_bytes / 1024);

    /* The card is the only FatFs volume, so drive 0. */
    char name[64] = "";
    DWORD vsn = 0;
    if (f_getlabel("0:", name, &vsn) != FR_OK) return false;
    *serial = vsn;
    strlcpy(label, name, MD7_STR_MAX + 1);
    return true;
}

static void sha_start(md7_sha256_t *sha)
{
    mbedtls_sha256_context *c = (mbedtls_sha256_context *)sha;
    mbedtls_sha256_init(c);
    mbedtls_sha256_starts(c, 0);
}

static void sha_update(md7_sha256_t *sha, const uint8_t *data, size_t n)
{
    mbedtls_sha256_update((mbedtls_sha256_context *)sha, data, n);
}

static void sha_finish(md7_sha256_t *sha, uint8_t out[32])
{
    mbedtls_sha256_context *c = (mbedtls_sha256_context *)sha;
    mbedtls_sha256_finish(c, out);
    mbedtls_sha256_free(c);
}

static bool sync_begin(void *ctx)
{
    (void)ctx;
    uint8_t mic = MIC_ST_IDLE;
    mic_recorder_get_state(&mic, NULL, NULL, NULL, NULL, 0);
    if (mic == MIC_ST_REC || mic == MIC_ST_SAVING) return false;

    amy_bridge_stop_samples();
    vTaskDelay(pdMS_TO_TICKS(50));     /* let the audio task act on it */
    sd_card_sync_begin();
    md7_host_sync(true);               /* Board A shows "Syncing…" */
    return true;
}

static void sync_end(void *ctx)
{
    (void)ctx;
    load_info_restore();               /* before writes to it are allowed again */
    sd_card_sync_end();
    patch_edits_restore();
    md7_card_board_a_reload();
}

/* Board A leaves "Syncing…" and reloads the slots and kit; load_info.json
 * has been re-read by now, as md7_host_sync() requires. */
void md7_card_board_a_reload(void)
{
    md7_host_sync(false);
}

const md7_card_ops_t md7_card_esp_ops = {
    .root = "/sdcard",
    .mounted = mounted,
    .info = info,
    .sha_start = sha_start,
    .sha_update = sha_update,
    .sha_finish = sha_finish,
    .sync_begin = sync_begin,
    .sync_end = sync_end,
};
