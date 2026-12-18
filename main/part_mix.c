/*
 * part_mix.c — see part_mix.h.
 */
#include "part_mix.h"

static float clamp7(uint8_t v)
{
    return (float)(v > 127 ? 127 : v);
}

float part_mix_gain(uint8_t volume, uint8_t expression)
{
    float v = clamp7(volume) / 127.0f;
    float e = clamp7(expression) / 127.0f;
    return v * v * e * e;
}

float part_mix_pan(uint8_t pan)
{
    float p = clamp7(pan);
    return p <= 64.0f ? 0.5f * p / 64.0f : 0.5f + 0.5f * (p - 64.0f) / 63.0f;
}
