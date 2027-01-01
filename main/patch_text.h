/*
 * patch_text.h — checks edited patches read from the SD card.
 *
 * patches.txt holds the user's own versions of factory patches 0–255, as the
 * wire text AMY builds a voice from (doc/patches_file.md).  AMY's parser
 * trusts its input: some letters restart the synth or start file transfers,
 * lists are copied into fixed buffers, and oscillators that feed each other
 * would never finish rendering.  So nothing reaches AMY without passing
 * patch_text_ok().  No ESP-IDF dependencies; host-tested in test/host.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PATCH_TEXT_HEADER    "MD7-PATCHES 1"
#define PATCH_TEXT_COUNT     256          /* Juno-106 0–127, DX7 128–255 */
#define PATCH_TEXT_MAX       1024         /* longest text for one patch */
#define PATCH_FILE_MAX_BYTES (256 * 1024) /* a larger file is ignored */

/** Whether text[0..len) is a patch of the same kind as factory patch n. */
bool patch_text_ok(uint16_t n, const char *text, size_t len);

/**
 * Indexes a whole patches.txt in place.  buf holds len bytes and has room for
 * one more; line ends become NULs.  table[n] points into buf at patch n's
 * text, or is NULL.  A line that isn't a valid patch is left out and counted
 * in *skipped; when a patch is listed twice the last valid line wins.
 *
 * Returns the number of patches, or -1 (and an empty table) when the first
 * line isn't PATCH_TEXT_HEADER.
 */
int patch_file_index(char *buf, size_t len, const char *table[PATCH_TEXT_COUNT],
                     int *skipped);

#ifdef __cplusplus
}
#endif
