/* patch_live.c — see patch_live.h. */
#include "patch_live.h"

#include <string.h>

patch_live_result_t patch_live_piece(patch_live_t *p, uint8_t host, uint16_t patch,
                                     uint16_t total, uint16_t offset,
                                     const uint8_t *data, size_t n)
{
    if (patch >= PATCH_TEXT_COUNT || total > PATCH_TEXT_MAX) return PATCH_LIVE_BAD;
    if (total == 0) {
        if (offset || n) return PATCH_LIVE_BAD;
        p->open = false;
        return PATCH_LIVE_DROP;
    }
    if (n == 0 || offset > total || n > (size_t)(total - offset)) return PATCH_LIVE_BAD;

    if (offset == 0) {                    /* a new text replaces an unfinished one */
        p->open = true;
        p->host = host;
        p->patch = patch;
        p->total = total;
        p->have = 0;
    } else if (!p->open || p->host != host || p->patch != patch ||
               p->total != total || p->have != offset) {
        return PATCH_LIVE_ORDER;
    }
    memcpy(p->text + offset, data, n);
    p->have = (uint16_t)(offset + n);
    if (p->have < total) return PATCH_LIVE_MORE;

    p->open = false;
    p->text[total] = '\0';
    return patch_text_ok(patch, p->text, total) ? PATCH_LIVE_DONE : PATCH_LIVE_BAD;
}
