/*
 * mic_recorder.c — USB mic take recorder (Board C)
 *
 * Tap point: amy_bridge_update() already drains the USB mic ring every
 * audio block (it feeds AMY's external input); mic_recorder_push() gets
 * the same frames.  A PSRAM ring (~4 s) decouples the high-priority
 * audio task from SD writes; mic_rec_task() drains it to the WAV file.
 */
#include "mic_recorder.h"
#include "esp_attr.h"
#include "midi_in.h"
#include "sd_card_bridge.h"
#include "usb_audio_host.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <dirent.h>
#include <errno.h>

static const char *TAG = "MIC_REC";

#define MIC_DIR        "/sdcard"
#define RING_SECONDS   4
#define RING_FRAMES    (MIC_REC_RATE * RING_SECONDS)

/* ── capture state (audio → rec task) ── */
static int16_t       *s_ring;                  /* int16 frames, PSRAM */
static uint32_t       s_ring_cap;
static _Atomic uint32_t s_head, s_tail;        /* monotonic frame counters */
static _Atomic uint8_t  s_level;               /* fast level 0-100 */
static _Atomic uint8_t  s_peak;                /* peak-hold 0-100 */

/* ── recording state (rec task owns the file) ── */
static volatile bool s_recording;              /* capture armed */
static volatile bool s_stop_req;
static volatile bool s_cancel_req;
static uint8_t  s_state = MIC_ST_IDLE;         /* MIC_ST_* when not recording */
static char     s_name[MIC_NAME_MAX];
static uint32_t s_total_frames;                /* frames written to the file */
static FILE    *s_file;

/* ── WAV (48 kHz 16-bit mono) ── */
static void wav_write_header(FILE *f, uint32_t data_bytes)
{
    uint8_t h[44];
    uint32_t u;
    memcpy(h, "RIFF", 4);
    u = 36 + data_bytes; memcpy(h + 4, &u, 4);
    memcpy(h + 8, "WAVE", 4);
    memcpy(h + 12, "fmt ", 4);
    u = 16; memcpy(h + 16, &u, 4);
    h[20] = 1; h[21] = 0;                  /* PCM */
    h[22] = 1; h[23] = 0;                  /* mono */
    u = MIC_REC_RATE; memcpy(h + 24, &u, 4);
    u = MIC_REC_RATE * 2U; memcpy(h + 28, &u, 4);
    h[32] = 2; h[33] = 0;                  /* block align */
    h[34] = 16; h[35] = 0;                 /* bits per sample */
    memcpy(h + 36, "data", 4);
    u = data_bytes; memcpy(h + 40, &u, 4);
    fwrite(h, 1, 44, f);
}

/* Rewrite the two size fields (safe mid-file: fseek flushes stdio). */
static void wav_patch(FILE *f)
{
    uint32_t data_bytes = s_total_frames * 2U;
    uint32_t u = 36U + data_bytes;
    fseek(f, 4, SEEK_SET);  fwrite(&u, 1, 4, f);
    u = data_bytes;
    fseek(f, 40, SEEK_SET); fwrite(&u, 1, 4, f);
    fseek(f, 0, SEEK_END);
}

/* Highest existing MIC_TAKE_NN number on the card (0 = none). */
static int scan_max_take(void)
{
    DIR *d = opendir(MIC_DIR);
    if (!d) return 0;
    int max = 0;
    struct dirent *e;
    while ((e = readdir(d)) != NULL) {
        int n = 0;
        if (sscanf(e->d_name, "MIC_TAKE_%d", &n) == 1 && n > max) max = n;
    }
    closedir(d);
    return max;
}

esp_err_t mic_recorder_start(void)
{
    if (s_recording || s_state == MIC_ST_SAVING || sd_card_syncing()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_ring) return ESP_ERR_NO_MEM;
    if (!usb_audio_host_mic_is_streaming()) {
        s_state = MIC_ST_NO_MIC;
        ESP_LOGW(TAG, "start refused: no usb mic streaming");
        return ESP_ERR_INVALID_STATE;
    }

    snprintf(s_name, sizeof(s_name), "MIC_TAKE_%02d.WAV", scan_max_take() + 1);
    char path[64];
    snprintf(path, sizeof(path), "%s/%s", MIC_DIR, s_name);
    FILE *f = fopen(path, "wb");
    if (!f) {
        ESP_LOGE(TAG, "open %s failed (%s)", path, strerror(errno));
        s_state = MIC_ST_ERROR;
        return ESP_FAIL;
    }
    static char io_buf[16384] EXT_RAM_BSS_ATTR;  /* one take at a time */
    setvbuf(f, io_buf, _IOFBF, sizeof(io_buf));
    s_file = f;
    s_total_frames = 0;
    wav_write_header(f, 0);

    atomic_store_explicit(&s_head, 0, memory_order_relaxed);
    atomic_store_explicit(&s_tail, 0, memory_order_relaxed);
    atomic_store_explicit(&s_level, 0, memory_order_relaxed);
    atomic_store_explicit(&s_peak, 0, memory_order_relaxed);
    s_stop_req = false;
    s_cancel_req = false;
    s_recording = true;
    s_state = MIC_ST_REC;
    ESP_LOGI(TAG, "recording -> %s", s_name);
    return ESP_OK;
}

void mic_recorder_stop(void)
{
    if (s_recording) {
        s_stop_req = true;
        ESP_LOGI(TAG, "stop -> saving %s", s_name);
    }
}

void mic_recorder_cancel(void)
{
    if (s_recording) {
        s_cancel_req = true;
        s_stop_req = true;
        ESP_LOGI(TAG, "cancel -> discarding %s", s_name);
    }
}

void mic_recorder_clear_result(void)
{
    if (s_state == MIC_ST_SAVED || s_state == MIC_ST_ERROR) {
        s_state = MIC_ST_IDLE;
    }
}

void mic_recorder_get_state(uint8_t *state, uint8_t *level, uint8_t *peak,
                            uint16_t *secs, char *name, size_t name_len)
{
    uint8_t st;
    if (s_recording) {
        st = s_stop_req ? MIC_ST_SAVING : MIC_ST_REC;
    } else if (s_state == MIC_ST_SAVED) {
        st = MIC_ST_SAVED;
    } else if (s_state == MIC_ST_ERROR) {
        st = MIC_ST_ERROR;
    } else if (s_state == MIC_ST_SAVING) {
        st = MIC_ST_SAVING;
    } else if (!usb_audio_host_mic_is_streaming()) {
        st = MIC_ST_NO_MIC;
    } else {
        st = MIC_ST_IDLE;
    }

    if (state) *state = st;
    if (level) *level = atomic_load_explicit(&s_level, memory_order_relaxed);
    if (peak)  *peak  = atomic_load_explicit(&s_peak, memory_order_relaxed);
    if (secs) {
        uint32_t frames = (st == MIC_ST_REC || st == MIC_ST_SAVING)
                              ? atomic_load_explicit(&s_head,
                                                     memory_order_relaxed)
                              : s_total_frames;
        *secs = (uint16_t)(frames / MIC_REC_RATE);
    }
    if (name) {
        bool show = (st == MIC_ST_REC || st == MIC_ST_SAVING ||
                     st == MIC_ST_SAVED);
        snprintf(name, name_len, "%s", show ? s_name : "");
    }
}

/* Audio-task tap — meter always, ring only while recording. */
void mic_recorder_push(const int16_t *frames, size_t n)
{
    uint32_t peak = 0;
    for (size_t i = 0; i < n; i++) {
        int32_t v = frames[i];
        if (v < 0) v = -v;
        if ((uint32_t)v > peak) peak = (uint32_t)v;
    }
    uint8_t lv = (uint8_t)((peak * 100U) / 32768U);

    uint8_t cur = atomic_load_explicit(&s_level, memory_order_relaxed);
    if (lv >= cur)      cur = lv;
    else if (cur > 0)   cur = (uint8_t)(cur - cur / 8 - 1);   /* ~0.3 s fall */
    atomic_store_explicit(&s_level, cur, memory_order_relaxed);

    static uint8_t peak_tick;
    uint8_t pk = atomic_load_explicit(&s_peak, memory_order_relaxed);
    if (lv >= pk) {
        pk = lv;
        peak_tick = 0;
    } else if (++peak_tick >= 40 && pk > 0) {   /* slow hold fall */
        peak_tick = 0;
        pk--;
    }
    atomic_store_explicit(&s_peak, pk, memory_order_relaxed);

    if (!s_recording || !s_ring) return;

    uint32_t head = atomic_load_explicit(&s_head, memory_order_relaxed);
    uint32_t tail = atomic_load_explicit(&s_tail, memory_order_acquire);
    for (size_t i = 0; i < n; i++) {
        if (head - tail >= s_ring_cap) break;   /* overrun -> drop */
        s_ring[head % s_ring_cap] = frames[i];
        head++;
    }
    atomic_store_explicit(&s_head, head, memory_order_release);
}

static void mic_rec_task(void *arg)
{
    (void)arg;
    static int16_t chunk[4096] EXT_RAM_BSS_ATTR;
    uint32_t patch_tick = 0;

    for (;;) {
        if (!s_recording) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        uint32_t tail = atomic_load_explicit(&s_tail, memory_order_relaxed);
        uint32_t head = atomic_load_explicit(&s_head, memory_order_acquire);
        if (head != tail) {
            size_t got = 0;
            while (got < 4096 && tail != head) {
                chunk[got++] = s_ring[tail % s_ring_cap];
                tail++;
            }
            atomic_store_explicit(&s_tail, tail, memory_order_release);
            fwrite(chunk, 2, got, s_file);
            s_total_frames += (uint32_t)got;
            if ((++patch_tick & 255U) == 0) wav_patch(s_file);  /* ~2 s */
            if (s_total_frames >= MIC_REC_MAX_FRAMES) s_stop_req = true;
            continue;
        }

        if (s_stop_req) {
            s_recording = false;
            wav_patch(s_file);
            fclose(s_file);
            s_file = NULL;
            if (s_cancel_req) {
                char path[64];
                snprintf(path, sizeof(path), "%s/%s", MIC_DIR, s_name);
                remove(path);
                s_state = MIC_ST_IDLE;
                ESP_LOGI(TAG, "cancelled (file removed)");
            } else {
                s_state = MIC_ST_SAVED;
                ESP_LOGI(TAG, "saved %s (%u frames)",
                         s_name, (unsigned)s_total_frames);
                midi_in_card_changed(s_name);
            }
            s_stop_req = false;
            s_cancel_req = false;
            atomic_store_explicit(&s_head, 0, memory_order_relaxed);
            atomic_store_explicit(&s_tail, 0, memory_order_relaxed);
        } else {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}

void mic_recorder_init(void)
{
    s_ring_cap = RING_FRAMES;
    s_ring = heap_caps_malloc((size_t)s_ring_cap * sizeof(int16_t),
                              MALLOC_CAP_SPIRAM);
    if (!s_ring) {
        ESP_LOGE(TAG, "ring alloc failed — recording disabled");
        s_ring_cap = 0;
    }
    xTaskCreate(mic_rec_task, "mic_rec", 4096, NULL, 2, NULL);
    ESP_LOGI(TAG, "mic recorder ready (ring %u frames%s)",
             (unsigned)s_ring_cap, s_ring ? "" : " ALLOC FAILED");
}
