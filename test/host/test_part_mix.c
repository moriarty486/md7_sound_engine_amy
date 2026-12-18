/*
 * Host tests for main/part_mix.c. Build and run with `make -C test/host`.
 */
#include <math.h>
#include <stdio.h>

#include "part_mix.h"

static int failures;
static int checks;

#define CHECK(cond)                                                        \
    do {                                                                   \
        checks++;                                                          \
        if (!(cond)) {                                                     \
            failures++;                                                    \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__,         \
                    __LINE__, #cond);                                      \
        }                                                                  \
    } while (0)

static int near(float a, float b)
{
    return fabsf(a - b) < 1e-6f;
}

int main(void)
{
    /* A host that has said nothing leaves the level alone. */
    CHECK(part_mix_gain(127, 127) == 1.0f);
    CHECK(part_mix_gain(0, 127) == 0.0f);
    CHECK(part_mix_gain(127, 0) == 0.0f);
    /* Squared law: half the value is a quarter of the gain; the two multiply. */
    CHECK(near(part_mix_gain(127, 127), 1.0f));
    CHECK(near(part_mix_gain(64, 127), (64.0f / 127.0f) * (64.0f / 127.0f)));
    CHECK(near(part_mix_gain(64, 64), powf(64.0f / 127.0f, 4.0f)));
    /* Never above 1, and rising with each control, for every pair. */
    for (int v = 0; v < 128; v++) {
        for (int e = 0; e < 128; e++) {
            float g = part_mix_gain((uint8_t)v, (uint8_t)e);
            CHECK(g >= 0.0f && g <= 1.0f);
            if (v) CHECK(g >= part_mix_gain((uint8_t)(v - 1), (uint8_t)e));
            if (e) CHECK(g >= part_mix_gain((uint8_t)v, (uint8_t)(e - 1)));
        }
    }
    /* Out-of-range input (a byte over 127) cannot raise the gain past 1. */
    for (int v = 128; v < 256; v++) {
        CHECK(part_mix_gain((uint8_t)v, 255) == 1.0f);
        CHECK(part_mix_pan((uint8_t)v) == 1.0f);
    }

    CHECK(part_mix_pan(0) == 0.0f);
    CHECK(part_mix_pan(64) == 0.5f);
    CHECK(part_mix_pan(127) == 1.0f);
    for (int p = 1; p < 256; p++) {
        CHECK(part_mix_pan((uint8_t)p) >= part_mix_pan((uint8_t)(p - 1)));
        CHECK(part_mix_pan((uint8_t)p) <= 1.0f);
    }

    if (failures) {
        fprintf(stderr, "part_mix: %d of %d checks failed\n", failures, checks);
        return 1;
    }
    printf("part_mix: all %d checks passed\n", checks);
    return 0;
}
