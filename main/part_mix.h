/*
 * part_mix.h — how a MIDI host's volume, expression and pan (CC7, CC11, CC10)
 * become a gain and a pan position.  Pure arithmetic, no ESP-IDF: see
 * test/host/test_part_mix.c.
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Gain 0..1 for a CC7 volume and a CC11 expression, each 0..127.  Each is a
 *  squared law, as General MIDI asks, and the two multiply: 127 and 127 is
 *  exactly 1, so a unit nobody has told anything plays at the same level as
 *  before.  Values above 127 count as 127. */
float part_mix_gain(uint8_t volume, uint8_t expression);

/** Pan position 0..1 for a CC10 value (0 = hard left, 64 = centre exactly,
 *  127 = hard right).  Values above 127 count as 127. */
float part_mix_pan(uint8_t pan);

#ifdef __cplusplus
}
#endif
