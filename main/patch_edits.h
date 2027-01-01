/*
 * patch_edits.h — the user's own versions of factory patches, from
 * /sdcard/patches.txt (doc/patches_file.md).
 *
 * Each stands in for the factory patch with its number wherever AMY loads
 * that patch: Free Play, the sequencer's tracks and previews alike.
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Call once, before AMY starts. */
void patch_edits_init(void);

/** Reads the file again: at boot, when a card goes in and after a sync.  If
 *  the patch now on the keyboard changed, it is loaded again. */
void patch_edits_restore(void);

/** Plays text as patch n, in place of the card's version and the factory's,
 *  until another is played, a card goes in or out, or a sync ends.  text must
 *  have passed patch_text_ok(); NULL ends it for patch n. */
void patch_edits_play(uint16_t n, const char *text);

/** The card is gone, so every patch is the factory's again. */
void patch_edits_clear(void);

/** A copy of patch n's edited text for the caller to free(), or NULL when the
 *  factory's own should be used. */
char *patch_edits_dup(uint16_t n);

#ifdef __cplusplus
}
#endif
