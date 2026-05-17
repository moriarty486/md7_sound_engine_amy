/*
 * ml_synth_bridge.cpp — C++ bridge implementation
 *
 * Implements the C-callable functions declared in ml_synth_bridge.h.
 * Forwards all calls to the ML_EPiano instance (self-generated epiano synthesis).
 *
 * Based on the ml_epiano_example approach — no SF2/sampler loading required.
 */
#include "ml_synth_bridge.h"
#include "uart_protocol_slave.h"
#include <ml_epiano.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── Global epiano instance ────────────────────── */
static ML_EPiano s_epiano;

/* ── Local state ───────────────────────────────── */
static uint8_t s_cpu_load_pct = 0;
static bool    s_underrun     = false;

/* ── C-callable API ────────────────────────────── */

void ml_synth_note_on(uint8_t note, uint8_t velocity)
{
    float vel = (float)velocity / 127.0f;
    s_epiano.NoteOn(0, note, vel);
}

void ml_synth_note_off(uint8_t note, uint8_t velocity)
{
    (void)velocity;
    s_epiano.NoteOff(0, note);
}

void ml_synth_set_param(uint8_t param_id, uint8_t value)
{
    float val = (float)value / 127.0f;
    switch (param_id) {
    case PARAM_VOLUME:
        // Master volume (0.0 .. 1.0)
        // handled in audio processing loop
        break;
    case PARAM_QUICK_DAMP_VALUE:
        s_epiano.SetQuickDamping(val);
        break;
    case PARAM_QUICK_DAMP_THRES:
        s_epiano.SetQuickDampingThr(val);
        break;
    case PARAM_MODULATION_DEPTH:
        s_epiano.SetModulationDepth(val);
        break;
    case PARAM_SOUND_C1:
        s_epiano.SetCurve(val);
        break;
    case PARAM_SOUND_C2:
        s_epiano.SetCurve2(val);
        break;
    default:
        break;
    }
}

void ml_synth_all_notes_off(void)
{
    /* Panic: stop all voices by sending NoteOff for full range */
    for (int note = 0; note < 128; note++) {
        s_epiano.NoteOff(0, note);
    }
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

/* ── Accessor for audio processing loop ────────── */
ML_EPiano *ml_synth_get_epiano(void)
{
    return &s_epiano;
}

#ifdef __cplusplus
}
#endif
