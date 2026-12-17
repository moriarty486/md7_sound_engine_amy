/*
 * midi_clock_esp.h — MIDI clock and transport on Board C (see midi_clock.h)
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Start the task that writes clock bytes to the hosts. Call after
 *  midi_out_init(). Until then clock out is silently dropped. */
esp_err_t midi_clock_init(void);

/** CMD_MIDI_CLOCK_MODE from Board A. */
void midi_clock_set_mode(uint8_t mode);
/** CMD_MIDI_TRANSPORT from Board A. */
void midi_clock_transport(uint8_t action, uint8_t align);

/** A real-time byte from a host, on the MIDI input task. Returns true when
 *  it was handled here and is not to be forwarded to Board A as it is. */
bool midi_clock_rt_in(uint8_t source, uint8_t byte);
/** Notice a clock that stopped. Call from the MIDI input task at least
 *  every 250 ms. */
void midi_clock_poll(void);

/** AMY's sequencer tick (PPQ 48), from its hook, in the timer task. Does
 *  nothing but a load and a compare unless this unit is sending clock. */
void midi_clock_on_tick(uint32_t tick_count);

/** The mode is "external", whether or not a clock has arrived. While it is,
 *  the sequencer's own run/stop commands and tempo are the host's to set. */
bool midi_clock_following(void);
/** Following and the host's clock is arriving. */
bool midi_clock_locked(void);

#ifdef __cplusplus
}
#endif
