/*
 * load_info.c — SD load-info JSON (Board C)
 *
 * The RAM WAV banks are volatile (each loaded bank = open FILE + PSRAM
 * stream buffers), so every reboot used to require re-loading each WAV
 * from Board A's loader.  This module keeps a JSON manifest on the SD card
 * that records slot -> file (+ future trim range) and replays it at boot.
 *
 * See load_info.h for the schema and slot<->bank mapping.
 */
#include "load_info.h"
#include "esp_attr.h"
#include "midi_in.h"
#include "sd_card_bridge.h"
#include "esp_log.h"
#include "cJSON.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

static const char *TAG = "LOAD_INFO";

#define LOAD_INFO_PATH "/sdcard/load_info.json"
#define LOAD_INFO_TMP  "/sdcard/load_info.json.tmp"
#define LOAD_INFO_MAX_BYTES 65536

typedef struct {
    char     file[SD_MAX_FILENAME];  /* empty = slot untracked */
    uint32_t start;                  /* first frame of playback range      */
    uint32_t end;                    /* one-past-last frame; 0 = to EOF    */
    /* Sample format — refreshed from the file on every load/restore. */
    uint32_t sample_rate_hz;
    uint8_t  channels;               /* 1 = mono, 2 = stereo */
    uint32_t total_frames;           /* whole-file length in frames */
    uint32_t duration_ms;            /* whole-file length in ms */
    /* SAMPLE PITCH (future feature — stored only, playback ignores it). */
    uint8_t  pitch_mode;             /* LOAD_INFO_PITCH_ORIGINAL / _KEY_TRACK */
    int16_t  base_note;              /* MIDI note (60 = C4) */
    int16_t  fine_cents;             /* -100..+100 */
} load_info_entry_t;

/* User slots: the loader/picker browse range on Board A (SFX_NUM_FX..).
 * Each slot is a FILE RECORD (name + trim + format) — independent of the
 * 16 WAV banks, which are playback resources allocated on key assignment. */
/* User slots 258..359 (LI_SLOT_BASE / LI_SLOT_COUNT live in load_info.h). */

/* Indexed by (slot - LI_SLOT_BASE); RAM mirror of the JSON file. */
static load_info_entry_t s_ent[LI_SLOT_COUNT] EXT_RAM_BSS_ATTR;

/* True once the boot restore has finished — the UART task starts before
 * load_info_restore() runs, so pre-restore queries must not answer
 * "0 records" and pre-restore writes must not clobber the JSON. */
static bool s_ready = false;

/* Key→slot kit (part of the same JSON; 0xFFFF = unassigned). */
static uint16_t s_kit[LI_KIT_KEYS];

static int slot_to_index(int slot)
{
    return (slot >= LI_SLOT_BASE && slot < LI_SLOT_BASE + LI_SLOT_COUNT)
               ? slot - LI_SLOT_BASE : -1;
}

/* Pitch defaults for a fresh entry: play as recorded, base C4, no detune. */
static void entry_set_pitch_defaults(load_info_entry_t *e)
{
    e->pitch_mode = LOAD_INFO_PITCH_ORIGINAL;
    e->base_note = 60;
    e->fine_cents = 0;
}

void load_info_init(void)
{
    memset(s_ent, 0, sizeof(s_ent));
    for (int i = 0; i < LI_KIT_KEYS; i++) s_kit[i] = 0xFFFF;
    s_ready = false;
}

void load_info_clear(void)
{
    load_info_init();
    s_ready = true;          /* empty is a valid answer: the card is gone */
    ESP_LOGI(TAG, "card removed — slot table cleared");
}

bool load_info_ready(void)
{
    return s_ready;
}

/* ── JSON → RAM ───────────────────────────────────── */
static esp_err_t load_info_read_json(void)
{
    FILE *f = fopen(LOAD_INFO_PATH, "r");
    if (!f) return ESP_ERR_NOT_FOUND;

    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 0 || sz > LOAD_INFO_MAX_BYTES) {
        fclose(f);
        ESP_LOGW(TAG, "load_info.json has bad size (%ld)", sz);
        return ESP_ERR_INVALID_SIZE;
    }

    char *buf = malloc(sz + 1);
    if (!buf) { fclose(f); return ESP_ERR_NO_MEM; }
    size_t rd = fread(buf, 1, sz, f);
    fclose(f);
    buf[rd] = '\0';

    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) {
        ESP_LOGW(TAG, "load_info.json parse error");
        return ESP_ERR_INVALID_ARG;
    }

    memset(s_ent, 0, sizeof(s_ent));
    const cJSON *slots = cJSON_GetObjectItemCaseSensitive(root, "slots");
    if (cJSON_IsArray(slots)) {
        for (const cJSON *it = slots->child; it; it = it->next) {
            const cJSON *slot_j  = cJSON_GetObjectItemCaseSensitive(it, "slot");
            const cJSON *file_j  = cJSON_GetObjectItemCaseSensitive(it, "file");
            const cJSON *start_j = cJSON_GetObjectItemCaseSensitive(it, "start");
            const cJSON *end_j   = cJSON_GetObjectItemCaseSensitive(it, "end");
            if (!cJSON_IsNumber(slot_j) || !cJSON_IsString(file_j)) continue;
            int idx = slot_to_index((int)slot_j->valuedouble);
            if (idx < 0) {
                ESP_LOGW(TAG, "slot %d out of range, skipped",
                         (int)slot_j->valuedouble);
                continue;
            }
            load_info_entry_t *e = &s_ent[idx];
            strncpy(e->file, file_j->valuestring, SD_MAX_FILENAME - 1);
            e->file[SD_MAX_FILENAME - 1] = '\0';
            e->start = cJSON_IsNumber(start_j) ? (uint32_t)start_j->valuedouble : 0;
            e->end   = cJSON_IsNumber(end_j)   ? (uint32_t)end_j->valuedouble   : 0;
            /* Format fields (v2).  Absent in v1 manifests -> 0; they are
             * refreshed from the file itself during restore. */
            const cJSON *rate_j   = cJSON_GetObjectItemCaseSensitive(it, "sample_rate_hz");
            const cJSON *ch_j     = cJSON_GetObjectItemCaseSensitive(it, "channels");
            const cJSON *frames_j = cJSON_GetObjectItemCaseSensitive(it, "frames");
            const cJSON *dur_j    = cJSON_GetObjectItemCaseSensitive(it, "duration_ms");
            e->sample_rate_hz = cJSON_IsNumber(rate_j)   ? (uint32_t)rate_j->valuedouble   : 0;
            e->channels       = cJSON_IsNumber(ch_j)     ? (uint8_t)ch_j->valuedouble     : 0;
            e->total_frames   = cJSON_IsNumber(frames_j) ? (uint32_t)frames_j->valuedouble : 0;
            e->duration_ms    = cJSON_IsNumber(dur_j)    ? (uint32_t)dur_j->valuedouble    : 0;
            /* Pitch section (v2): defaults = original / C4 / 0 cents. */
            entry_set_pitch_defaults(e);
            const cJSON *pitch_j = cJSON_GetObjectItemCaseSensitive(it, "pitch");
            if (cJSON_IsObject(pitch_j)) {
                const cJSON *mode_j = cJSON_GetObjectItemCaseSensitive(pitch_j, "mode");
                const cJSON *base_j = cJSON_GetObjectItemCaseSensitive(pitch_j, "base_note");
                const cJSON *fine_j = cJSON_GetObjectItemCaseSensitive(pitch_j, "fine_cents");
                if (cJSON_IsString(mode_j) && strcmp(mode_j->valuestring, "key-track") == 0)
                    e->pitch_mode = LOAD_INFO_PITCH_KEY_TRACK;
                if (cJSON_IsNumber(base_j)) e->base_note = (int16_t)base_j->valuedouble;
                if (cJSON_IsNumber(fine_j)) e->fine_cents = (int16_t)fine_j->valuedouble;
            }
        }
    }

    /* Key→slot kit (v3).  Absent in older manifests → all unassigned. */
    const cJSON *kit_j = cJSON_GetObjectItemCaseSensitive(root, "kit");
    if (cJSON_IsArray(kit_j)) {
        int i = 0;
        for (const cJSON *it = kit_j->child; it && i < LI_KIT_KEYS;
             it = it->next, i++) {
            if (!cJSON_IsNumber(it)) { i--;  continue; }
            int v = (int)it->valuedouble;
            s_kit[i] = (v >= LI_SLOT_BASE && v < LI_SLOT_BASE + LI_SLOT_COUNT)
                           ? (uint16_t)v : 0xFFFF;
        }
    }
    cJSON_Delete(root);
    return ESP_OK;
}

/* ── RAM → JSON ───────────────────────────────────── */
/* Write to a temp file, then rename over the original so a power cut can
 * never leave a half-written manifest behind. */
static esp_err_t load_info_write_json(void)
{
    /* The host owns the manifest during a sync: don't overwrite its copy
     * with our table, which is re-read when the sync ends. */
    if (sd_card_syncing()) return ESP_ERR_INVALID_STATE;

    cJSON *root = cJSON_CreateObject();
    if (!root) return ESP_ERR_NO_MEM;
    cJSON_AddNumberToObject(root, "version", 3);
    cJSON_AddStringToObject(root, "trim_unit", "frames");
    cJSON *kit = cJSON_AddArrayToObject(root, "kit");
    if (!kit) { cJSON_Delete(root); return ESP_ERR_NO_MEM; }
    for (int i = 0; i < LI_KIT_KEYS; i++) {
        cJSON_AddItemToArray(kit, cJSON_CreateNumber(s_kit[i]));
    }
    cJSON *slots = cJSON_AddArrayToObject(root, "slots");
    if (!slots) { cJSON_Delete(root); return ESP_ERR_NO_MEM; }
    for (int i = 0; i < LI_SLOT_COUNT; i++) {
        if (!s_ent[i].file[0]) continue;
        cJSON *it = cJSON_CreateObject();
        if (!it) { cJSON_Delete(root); return ESP_ERR_NO_MEM; }
        cJSON_AddNumberToObject(it, "slot", LI_SLOT_BASE + i);
        cJSON_AddStringToObject(it, "file", s_ent[i].file);
        cJSON_AddNumberToObject(it, "start", s_ent[i].start);
        cJSON_AddNumberToObject(it, "end", s_ent[i].end);
        cJSON_AddNumberToObject(it, "sample_rate_hz", s_ent[i].sample_rate_hz);
        cJSON_AddNumberToObject(it, "channels", s_ent[i].channels);
        cJSON_AddNumberToObject(it, "frames", s_ent[i].total_frames);
        cJSON_AddNumberToObject(it, "duration_ms", s_ent[i].duration_ms);
        cJSON *pitch = cJSON_AddObjectToObject(it, "pitch");
        if (pitch) {
            cJSON_AddStringToObject(pitch, "mode",
                s_ent[i].pitch_mode == LOAD_INFO_PITCH_KEY_TRACK
                    ? "key-track" : "original");
            cJSON_AddNumberToObject(pitch, "base_note", s_ent[i].base_note);
            cJSON_AddNumberToObject(pitch, "fine_cents", s_ent[i].fine_cents);
        }
        cJSON_AddItemToArray(slots, it);
    }

    char *txt = cJSON_Print(root);
    cJSON_Delete(root);
    if (!txt) return ESP_ERR_NO_MEM;

    esp_err_t ret = ESP_FAIL;
    FILE *f = fopen(LOAD_INFO_TMP, "w");
    if (f) {
        size_t n = strlen(txt);
        if (fwrite(txt, 1, n, f) == n) ret = ESP_OK;
        fclose(f);
        if (ret == ESP_OK) {
            /* FatFs rename overwrites an existing file on recent versions;
             * retry once after an explicit remove for older ones. */
            if (rename(LOAD_INFO_TMP, LOAD_INFO_PATH) != 0) {
                remove(LOAD_INFO_PATH);
                if (rename(LOAD_INFO_TMP, LOAD_INFO_PATH) != 0) {
                    ESP_LOGW(TAG, "rename %s failed", LOAD_INFO_TMP);
                    ret = ESP_FAIL;
                }
            }
        }
        if (ret != ESP_OK) remove(LOAD_INFO_TMP);
        else midi_in_card_changed("load_info.json");
    } else {
        ESP_LOGW(TAG, "cannot open %s for write", LOAD_INFO_TMP);
    }
    free(txt);
    return ret;
}

/* ── Public API ───────────────────────────────────── */
static uint32_t frames_to_ms(uint32_t frames, uint32_t rate)
{
    return rate ? (uint32_t)(((uint64_t)frames * 1000ULL) / rate) : 0;
}

void load_info_restore(void)
{
    load_info_init();

    esp_err_t rd = load_info_read_json();
    if (rd == ESP_ERR_NOT_FOUND) {
        ESP_LOGI(TAG, "no load_info.json yet — slots start empty");
        s_ready = true;
        return;
    }
    if (rd != ESP_OK) {
        ESP_LOGW(TAG, "load_info.json unreadable (%s) — skipping restore",
                 esp_err_to_name(rd));
        s_ready = true;
        return;
    }

    /* Parse-only: slot records are Board A's file bookkeeping.  WAV banks
     * are playback resources — Board A opens them on key assignment
     * (CMD_SD_LOAD), so nothing is opened here at boot. */
    int count = 0;
    for (int i = 0; i < LI_SLOT_COUNT; i++) {
        if (!s_ent[i].file[0]) continue;
        count++;
        ESP_LOGI(TAG, "slot %d: \"%s\" %u Hz %uch %uf %ums pitch=%s/%d/%dc trim=%u-%u",
                 LI_SLOT_BASE + i, s_ent[i].file,
                 (unsigned)s_ent[i].sample_rate_hz,
                 (unsigned)s_ent[i].channels, (unsigned)s_ent[i].total_frames,
                 (unsigned)s_ent[i].duration_ms,
                 s_ent[i].pitch_mode == LOAD_INFO_PITCH_KEY_TRACK ? "key-track" : "original",
                 (int)s_ent[i].base_note, (int)s_ent[i].fine_cents,
                 (unsigned)s_ent[i].start, (unsigned)s_ent[i].end);
    }
    ESP_LOGI(TAG, "load_info: %d slot record(s) — banks load on assignment",
             count);
    char kbuf[LI_KIT_KEYS * 6 + 1];
    int off = 0;
    for (int i = 0; i < LI_KIT_KEYS; i++) {
        off += snprintf(kbuf + off, sizeof(kbuf) - (size_t)off, "%s%u",
                        i ? " " : "", (unsigned)s_kit[i]);
    }
    ESP_LOGI(TAG, "kit: %s", kbuf);
    s_ready = true;
}

bool load_info_set_slot_file(uint16_t slot, const char *file,
                             uint32_t sample_rate_hz, uint8_t channels,
                             uint32_t total_frames)
{
    int idx = slot_to_index((int)slot);
    if (idx < 0 || !file || !file[0]) return false;

    load_info_entry_t *e = &s_ent[idx];
    if (strcmp(e->file, file) != 0) {
        /* New file in this slot: trim + pitch settings no longer apply. */
        e->start = 0;
        e->end = 0;
        entry_set_pitch_defaults(e);
    }
    strncpy(e->file, file, SD_MAX_FILENAME - 1);
    e->file[SD_MAX_FILENAME - 1] = '\0';
    e->sample_rate_hz = sample_rate_hz;
    e->channels = channels;
    e->total_frames = total_frames;
    e->duration_ms = frames_to_ms(total_frames, sample_rate_hz);

    bool ok = (load_info_write_json() == ESP_OK);
    if (ok) {
        ESP_LOGI(TAG, "slot %u <- %s (%u Hz, %uch, %u frames)",
                 (unsigned)slot, file, (unsigned)sample_rate_hz,
                 (unsigned)channels, (unsigned)total_frames);
    } else {
        ESP_LOGW(TAG, "save failed for slot %u", (unsigned)slot);
    }
    return ok;
}

void load_info_note_unload(uint16_t slot)
{
    int idx = slot_to_index((int)slot);
    if (idx < 0 || !s_ent[idx].file[0]) return;

    ESP_LOGI(TAG, "removing slot %u (%s) from load_info",
             (unsigned)slot, s_ent[idx].file);
    memset(&s_ent[idx], 0, sizeof(s_ent[idx]));
    load_info_write_json();
}

bool load_info_set_trim(uint16_t slot, uint32_t start, uint32_t end)
{
    int idx = slot_to_index((int)slot);
    if (idx < 0 || !s_ent[idx].file[0]) return false;
    s_ent[idx].start = start;
    s_ent[idx].end = end;
    return load_info_write_json() == ESP_OK;
}

bool load_info_get_trim(uint16_t slot, uint32_t *start, uint32_t *end)
{
    int idx = slot_to_index((int)slot);
    if (idx < 0 || !s_ent[idx].file[0]) return false;
    if (start) *start = s_ent[idx].start;
    if (end)   *end   = s_ent[idx].end;
    return true;
}

bool load_info_get_file(uint16_t slot, char *out, size_t out_size)
{
    int idx = slot_to_index((int)slot);
    if (idx < 0 || !s_ent[idx].file[0] || !out || out_size == 0) return false;
    strncpy(out, s_ent[idx].file, out_size - 1);
    out[out_size - 1] = '\0';
    return true;
}

int load_info_list_slots(uint16_t *slots, int max_slots)
{
    int n = 0;
    for (int i = 0; i < LI_SLOT_COUNT && n < max_slots; i++) {
        if (!s_ent[i].file[0]) continue;
        slots[n++] = (uint16_t)(LI_SLOT_BASE + i);
    }
    return n;
}

void load_info_get_kit(uint16_t slot[LI_KIT_KEYS])
{
    memcpy(slot, s_kit, sizeof(s_kit));
}

bool load_info_set_kit(const uint16_t slot[LI_KIT_KEYS])
{
    if (!s_ready) return false;
    for (int i = 0; i < LI_KIT_KEYS; i++) {
        uint16_t v = slot[i];
        if (v != 0xFFFF &&
            (v < LI_SLOT_BASE || v >= LI_SLOT_BASE + LI_SLOT_COUNT)) {
            v = 0xFFFF;                   /* sanitize */
        }
        s_kit[i] = v;
    }
    return load_info_write_json() == ESP_OK;
}

bool load_info_set_pitch(uint16_t slot, uint8_t mode, int16_t base_note,
                         int16_t fine_cents)
{
    int idx = slot_to_index((int)slot);
    if (idx < 0 || !s_ent[idx].file[0]) return false;
    s_ent[idx].pitch_mode = (mode == LOAD_INFO_PITCH_KEY_TRACK)
                              ? LOAD_INFO_PITCH_KEY_TRACK
                              : LOAD_INFO_PITCH_ORIGINAL;
    s_ent[idx].base_note = base_note;
    s_ent[idx].fine_cents = fine_cents;
    return load_info_write_json() == ESP_OK;
}

bool load_info_get_pitch(uint16_t slot, uint8_t *mode, int16_t *base_note,
                         int16_t *fine_cents)
{
    int idx = slot_to_index((int)slot);
    if (idx < 0 || !s_ent[idx].file[0]) return false;
    if (mode)       *mode = s_ent[idx].pitch_mode;
    if (base_note)  *base_note = s_ent[idx].base_note;
    if (fine_cents) *fine_cents = s_ent[idx].fine_cents;
    return true;
}

bool load_info_get_format(uint16_t slot, uint32_t *sample_rate_hz,
                          uint8_t *channels, uint32_t *total_frames,
                          uint32_t *duration_ms)
{
    int idx = slot_to_index((int)slot);
    if (idx < 0 || !s_ent[idx].file[0]) return false;
    if (sample_rate_hz) *sample_rate_hz = s_ent[idx].sample_rate_hz;
    if (channels)       *channels = s_ent[idx].channels;
    if (total_frames)   *total_frames = s_ent[idx].total_frames;
    if (duration_ms)    *duration_ms = s_ent[idx].duration_ms;
    return true;
}
