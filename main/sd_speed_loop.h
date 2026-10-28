/*
 * sd_speed_loop.h — TEMPORARY bench tool (see sd_speed_loop.c).
 * Continuously writes/reads a 1 MB file on the SD card and prints the
 * throughput to the serial terminal so the SD lines can be scoped.
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Start the loop task (no-op when SD_SPEED_LOOP is 0 in the .c file). */
void sd_speed_loop_start(void);

/** Ask the task to stop after the pass in flight. */
void sd_speed_loop_stop(void);

/** True while the loop task is alive. */
bool sd_speed_loop_active(void);

#ifdef __cplusplus
}
#endif
