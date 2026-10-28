/*
 * outpwr_test.h — ES8388 / NS4150C output-power characterisation (see
 * outpwr_test.c).  TEMPORARY bench tool.
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/** Start the one-shot output-power test (runs ~45 s after a delay). */
void outpwr_test_start(void);

#ifdef __cplusplus
}
#endif
