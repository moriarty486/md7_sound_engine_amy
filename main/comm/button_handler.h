/*
 * button_handler.h — Board C onboard button handler
 *
 * Runs on core 1 FreeRTOS task.  Polls AUX1/2/3, C_HIGH, FN
 * and sends CMD_BTN_EVENT to Board A on every state change.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Initialise button GPIOs and launch the polling task on core 1. */
void button_handler_init(void);

/**
 * Poll for a pending button event (non-blocking).
 * Called by uart_slave main loop. Returns true if an event was dequeued.
 */
bool button_handler_poll_event(uint8_t *id, bool *pressed);

#ifdef __cplusplus
}
#endif
