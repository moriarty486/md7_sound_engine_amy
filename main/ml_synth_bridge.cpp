/*
 * ml_synth_bridge.cpp — C++ bridge implementation
 *
 * Implements the C-callable functions declared in ml_synth_bridge.h.
 * Forwards all calls to the Sampler_* API from ML_SynthTools.
 */
#include "ml_synth_bridge.h"
#include "uart_protocol_slave.h"
#include <ml_sampler.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── Local state ───────────────────────────────── */
static uint8_t s_cpu_load_pct = 0;
static bool    s_underrun     = false;

/* ── C-callable API ────────────────────────────── */

void ml_synth_note_on(uint8_t note, uint8_t velocity)
{
    Sampler_NoteOn(0, note, velocity);
}

void ml_synth_note_off(uint8_t note, uint8_t velocity)
{
    // Two-argument overload: channel + note (velocity ignored)
    Sampler_NoteOff(0, note);
}

void ml_synth_set_param(uint8_t param_id, uint8_t value)
{
    switch (param_id) {
    case PARAM_VOLUME:
        // MIDI CC 07: channel volume coarse
        Sampler_SetChannelVolume(0, 0x07, value);
        break;
    // Add other parameter mappings as needed
    default:
        break;
    }
}

void ml_synth_all_notes_off(void)
{
    Sampler_AllNotesOff();
}

uint8_t ml_synth_get_cpu_load_pct(void)
{
    return s_cpu_load_pct;
}

bool ml_synth_get_underrun(void)
{
    bool ret = s_underrun;
    s_underrun = false;  // clear after reading
    return ret;
}

#ifdef __cplusplus
}
#endif