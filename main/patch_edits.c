/* patch_edits.c — see patch_edits.h. */
#include "patch_edits.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "amy_bridge.h"
#include "patch_text.h"

static const char *TAG = "PATCH_EDITS";

#define PATCHES_PATH "/sdcard/patches.txt"

/* Patches are loaded from several tasks while the card detect or MIDI task
 * may be replacing the table, so both go through s_lock. */
static SemaphoreHandle_t s_lock;
static char             *s_buf;                        /* PSRAM; table points into it */
static const char       *s_table[PATCH_TEXT_COUNT];
/* The one an editor is changing now: heard, but not on the card. */
#define NO_PATCH 0xFFFF
static uint16_t          s_live_patch = NO_PATCH;
static EXT_RAM_BSS_ATTR char s_live_text[PATCH_TEXT_MAX + 1];

void patch_edits_init(void)
{
    s_lock = xSemaphoreCreateMutex();
}

/* What plays as patch n, or NULL for the factory's. Call with s_lock held. */
static const char *text_of(uint16_t n)
{
    if (n >= PATCH_TEXT_COUNT) return NULL;
    return n == s_live_patch ? s_live_text : s_table[n];
}

char *patch_edits_dup(uint16_t n)
{
    if (!s_lock) return NULL;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const char *text = text_of(n);
    char *copy = text ? strdup(text) : NULL;
    xSemaphoreGive(s_lock);
    return copy;
}

static bool same_text(const char *a, const char *b)
{
    return a == b || (a && b && strcmp(a, b) == 0);
}

/* Takes over buf (NULL for none) and the table into it.  The card then has
 * the say again, so a live version goes. */
static void replace(char *buf, const char *const *table)
{
    uint16_t playing = amy_bridge_get_sound_fx();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool changed = playing < PATCH_TEXT_COUNT &&
                   !same_text(text_of(playing), table ? table[playing] : NULL);
    s_live_patch = NO_PATCH;
    char *old = s_buf;
    s_buf = buf;
    if (table) memcpy(s_table, table, sizeof(s_table));
    else       memset(s_table, 0, sizeof(s_table));
    xSemaphoreGive(s_lock);
    heap_caps_free(old);
    if (changed) amy_bridge_reload_sound_fx();
}

void patch_edits_play(uint16_t n, const char *text)
{
    if (!s_lock || n >= PATCH_TEXT_COUNT) return;
    uint16_t playing = amy_bridge_get_sound_fx();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool changed = false;
    if (text) {
        /* Also when another patch's live version ends here. */
        changed = playing == n ? !same_text(text_of(n), text)
                               : playing == s_live_patch &&
                                 !same_text(s_live_text, s_table[playing]);
        strlcpy(s_live_text, text, sizeof(s_live_text));
        s_live_patch = n;
    } else if (n == s_live_patch) {
        changed = playing == n && !same_text(s_live_text, s_table[n]);
        s_live_patch = NO_PATCH;
    }
    xSemaphoreGive(s_lock);
    if (changed) amy_bridge_reload_sound_fx();
}

void patch_edits_clear(void)
{
    if (s_lock) replace(NULL, NULL);
}

void patch_edits_restore(void)
{
    if (!s_lock) return;
    FILE *f = fopen(PATCHES_PATH, "rb");
    if (!f) {
        replace(NULL, NULL);
        return;
    }
    fseek(f, 0, SEEK_END);
    long size = ftell(f);
    fseek(f, 0, SEEK_SET);

    /* The table is 1 KB: too much for the callers' stacks. */
    const char **table = malloc(sizeof(s_table));
    char *buf = NULL;
    if (size > 0 && size <= PATCH_FILE_MAX_BYTES) {
        buf = heap_caps_malloc((size_t)size + 1, MALLOC_CAP_SPIRAM);
    }
    bool ok = table && buf && fread(buf, 1, (size_t)size, f) == (size_t)size;
    fclose(f);

    int skipped = 0;
    int count = ok ? patch_file_index(buf, (size_t)size, table, &skipped) : -1;
    if (count < 0) {
        ESP_LOGW(TAG, "patches.txt ignored (%ld bytes)", size);
    } else {
        ESP_LOGI(TAG, "patches.txt: %d edited patch(es), %d line(s) skipped", count, skipped);
    }
    if (count > 0) {
        replace(buf, table);
    } else {
        heap_caps_free(buf);
        replace(NULL, NULL);
    }
    free(table);
}
