/*
 * raw_pwr_test.h — RAW output-power test that bypasses AMY entirely
 * (see raw_pwr_test.c).  TEMPORARY bench tool.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Start the one-shot raw test (~55 s, starts 6 s after boot). */
void raw_pwr_test_start(void);

/** True while the test owns the I2S output.  The audio pump asks this before
 *  writing, so no AMY-rendered sample can reach the codec during a test. */
bool raw_pwr_test_owns_output(void);

/** Fill one I2S block with the raw test signal and return it.  Called from
 *  the audio pump only while raw_pwr_test_owns_output() is true. */
int16_t *raw_pwr_test_fill_block(void);

#ifdef __cplusplus
}
#endif
