/*
 * patch_live.h — takes one edited patch from the host in pieces.
 *
 * An editor sends PATCH_EDIT (spec §5.1) as the user turns a control, so the
 * keys play the edit before it is saved to the card.  The text can be longer
 * than one message.  Nothing here is trusted: a whole text is passed on only
 * once patch_text_ok() has accepted it.  No ESP-IDF dependencies; host-tested
 * in test/host.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "patch_text.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct patch_live {
    bool     open;                   /* pieces taken, more to come */
    uint8_t  host;                   /* the connection they come from */
    uint16_t patch;
    uint16_t total;
    uint16_t have;
    char     text[PATCH_TEXT_MAX + 1];
} patch_live_t;

typedef enum {
    PATCH_LIVE_MORE,                 /* taken; the text isn't whole yet */
    PATCH_LIVE_DONE,                 /* text holds the whole, checked patch */
    PATCH_LIVE_DROP,                 /* total 0: no live version any more */
    PATCH_LIVE_BAD,                  /* not a patch, or more than was said */
    PATCH_LIVE_ORDER,                /* not the piece that comes next */
} patch_live_result_t;

/** Takes a piece: n characters of a text of total, from offset on. */
patch_live_result_t patch_live_piece(patch_live_t *p, uint8_t host, uint16_t patch,
                                     uint16_t total, uint16_t offset,
                                     const uint8_t *data, size_t n);

#ifdef __cplusplus
}
#endif
