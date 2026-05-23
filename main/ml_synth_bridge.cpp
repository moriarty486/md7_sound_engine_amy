/*
 * ml_synth_bridge.cpp — C++ bridge to synthesis engines
 *
 * Implements the pure-C API declared in ml_synth_bridge.h.
 * Uses the real ML_SynthTools APIs:
 *   - MultiSawSynth  (C-style API, ml_multi_saw.h)
 *   - ML_EPiano      (class, ml_epiano.h)
 *   - EasySynth      (custom polyphonic wavetable synth)
 *   - Organ          (tonewheel organ with drawbar control)
 */
#include "ml_synth_bridge.h"
#include "uart_protocol_slave.h"

#include <easySynth.h>
#include <ml_epiano.h>
#include <ml_multi_saw.h>
#include <ml_fm.h>
#include <ml_organ.h>
#include <ml_types.h>

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── Sample rate from project config ──────────────── */
#define SAMPLE_RATE 48000.0f

/* ── MIDI channel assignments per engine ───────── */
#define MIDI_CH_EPIANO       0
#define MIDI_CH_MULTISAW     1

/* ═══════════════════════════════════════════════════
 *  POLYPHONY GAIN NORMALIZATION
 *
 *  When multiple notes play simultaneously the summed
 *  float samples exceed ±1.0f → integer overflow in Q1_14
 *  conversion → cracking noise.  We track active notes and
 *  apply constant power scaling (1/√n) plus a tanh soft‑clip.
 * ═══════════════════════════════════════════════════ */
#define MAX_NOTES 24
static uint8_t s_active_notes[MAX_NOTES];  /* ring buffer of held notes */
static uint8_t s_active_count = 0;

/* ── Fast tanh approximation (no libm on every sample) ── */
static inline float fast_tanh(float x)
{
    if (x >  3.0f) return  1.0f;
    if (x < -3.0f) return -1.0f;
    float x2 = x * x;
    /* Padé [3/2] approximant — max error < 0.4 % over [-3,3] */
    float num = x * (27.0f + x2);
    float den = 27.0f + 9.0f * x2;
    return num / den;
}

/* ── Global engine instances ───────────────────── */
static ML_EPiano     s_epiano;
static uint8_t       s_multisaw_initialised = 0;

/* ── Local state ───────────────────────────────── */
static synth_engine_t s_active_engine = ENGINE_EPIANO;
static uint8_t        s_cpu_load_pct  = 0;
static bool           s_underrun      = false;
static uint8_t        s_current_fx    = 0;

/* ── Forward declarations ──────────────────────── */
static void apply_sound_fx_preset(uint8_t fx_id);
static void engine_all_notes_off(synth_engine_t eng);
static void multisaw_process_to_float(float *left, float *right, int len);
static void apply_easysynth_preset(uint8_t fx_id);
static void apply_fmsynth_preset(uint8_t fx_id);
static void apply_organ_preset(uint8_t fx_id);

/* ── Note‑count helpers ────────────────────────── */
static void note_add(uint8_t note)
{
    /* Don't double‑count the same note */
    for (int i = 0; i < s_active_count; i++) {
        if (s_active_notes[i] == note) return;
    }
    if (s_active_count < MAX_NOTES) {
        s_active_notes[s_active_count++] = note;
    }
}

static void note_remove(uint8_t note)
{
    for (int i = 0; i < s_active_count; i++) {
        if (s_active_notes[i] == note) {
            /* Compact by moving last into the slot */
            s_active_notes[i] = s_active_notes[s_active_count - 1];
            s_active_count--;
            return;
        }
    }
}

static void note_clear(void)
{
    s_active_count = 0;
}

/* ═══════════════════════════════════════════════════
 *  INITIALISATION
 * ═══════════════════════════════════════════════════ */

void ml_synth_init(void)
{
    /* MultiSawSynth — one-time C-style init with sample rate */
    if (!s_multisaw_initialised) {
        MultiSawSynth_Init(SAMPLE_RATE);
        s_multisaw_initialised = 1;
        printf("[BRIDGE] MultiSawSynth init done @ %.0f Hz\n", (double)SAMPLE_RATE);
    }

    /* EasySynth — polyphonic wavetable synth (multi-waveform, per-voice
     * filter, stereo main filter, LFO, pitch bend, noise) */
    EasySynth_Init(SAMPLE_RATE);
    printf("[BRIDGE] EasySynth init done @ %.0f Hz\n", (double)SAMPLE_RATE);

    /* FmSynth — 4-operator YM2612-style FM synth */
    FmSynth_Init(SAMPLE_RATE);
    FmSynth_ToggleMono(0, 0);      /* polyphonic */
    FmSynth_ToggleLegato(0, 0);    /* no legato */
    printf("[BRIDGE] FmSynth init done @ %.0f Hz\n", (double)SAMPLE_RATE);

    /* Organ — tonewheel organ engine with drawbar control */
    Organ_Setup(SAMPLE_RATE);
    printf("[BRIDGE] Organ init done @ %.0f Hz\n", (double)SAMPLE_RATE);

    /* ML_EPiano — Init required before use */
    s_epiano.setSampleRate(SAMPLE_RATE);
    printf("[BRIDGE] ML_EPiano init done @ %.0f Hz\n", (double)SAMPLE_RATE);

    /* Apply hardcoded default sound effect */
    apply_sound_fx_preset(SOUND_FX_FM_EPIANO);
    s_current_fx = SOUND_FX_FM_EPIANO;
    printf("[BRIDGE] Init — default sound FX:  (ID=%d)\n",
           SOUND_FX_FM_EPIANO);
}

/* ═══════════════════════════════════════════════════
 *  NOTE EVENTS — dispatched to active engine only
 * ═══════════════════════════════════════════════════ */

void ml_synth_note_on(uint8_t note, uint8_t velocity)
{
    note_add(note);

    switch (s_active_engine) {
    case ENGINE_EPIANO: {
        float vel = (float)velocity / 127.0f;
        s_epiano.NoteOn(MIDI_CH_EPIANO, note, vel);
        break;
    }
    case ENGINE_MULTISAW:
        MultiSawSynth_NoteOn(MIDI_CH_MULTISAW, note, velocity);
        break;
    case ENGINE_EASYSYNTH:
        EasySynth_NoteOn(0, note, (float)velocity / 127.0f);
        break;
    case ENGINE_ORGAN:
        Organ_NoteOn(0, note, velocity);
        break;
    case ENGINE_FMSYNTH: {
        float vel = (float)velocity / 127.0f;
        FmSynth_NoteOn(0, note, vel);
        break;
    }
    default:
        break;
    }
}

void ml_synth_note_off(uint8_t note, uint8_t velocity)
{
    (void)velocity;
    note_remove(note);

    switch (s_active_engine) {
    case ENGINE_EPIANO:
        s_epiano.NoteOff(MIDI_CH_EPIANO, note);
        break;
    case ENGINE_MULTISAW:
        MultiSawSynth_NoteOff(MIDI_CH_MULTISAW, note);
        break;
    case ENGINE_EASYSYNTH:
        EasySynth_NoteOff(0, note);
        break;
    case ENGINE_ORGAN:
        Organ_NoteOff(0, note);
        break;
    case ENGINE_FMSYNTH:
        FmSynth_NoteOff(0, note);
        break;
    default:
        break;
    }
}

/* ═══════════════════════════════════════════════════
 *  PARAMETER CONTROL — forwarded to active engine
 * ═══════════════════════════════════════════════════ */

void ml_synth_set_param(uint8_t param_id, uint8_t value)
{
    float val = (float)value / 127.0f;

    switch (param_id) {
    case PARAM_VOLUME:
        /* Master volume — handled in audio processing loop */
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

/* ═══════════════════════════════════════════════════
 *  SOUND-FX ENGINE SWITCHING + PRESETS
 * ═══════════════════════════════════════════════════ */

/*
 * Engine assignment table:
 *
 * MultiSawSynth → Analog oscillators and aggressive/hybrid sounds
 * ML_EPiano     → Physical-model timbres (including FM-style tones)
 * EasySynth     → Wavetable-based polyphonic synth
 * Organ         → Tonewheel drawbar engine
 */
static synth_engine_t engine_for_fx(uint8_t fx_id)
{
    switch (fx_id) {
    /* ── Analog — MultiSawSynth ────────────────── */
    case SOUND_FX_ANALOG_SAW:
    case SOUND_FX_ANALOG_SINE:
    case SOUND_FX_ANALOG_TRIANGLE:
    case SOUND_FX_ANALOG_SQUARE:
    case SOUND_FX_HYBRID_JUNO_POLY:
    case SOUND_FX_SAMPLE_ROBBO:
    case SOUND_FX_HYBRID_SAWSQUARE:
    case SOUND_FX_SAMPLE_SHUTTER:
        return ENGINE_MULTISAW;

    /* ── EasySynth wavetable timbres ────────────── */
    case SOUND_FX_SAMPLE_VIBRAPHONE:
    case SOUND_FX_SAMPLE_BRASS:
    case SOUND_FX_SAMPLE_CLARINET:
    case SOUND_FX_SAMPLE_HARP:
        return ENGINE_EASYSYNTH;

    /* ── ML_EPiano physical model ───────────────── */
    case SOUND_FX_SAMPLE_PIANO:
    case SOUND_FX_SAMPLE_STRINGS:
    case SOUND_FX_SAMPLE_FLUTE:
    case SOUND_FX_SAMPLE_WURLI:
    case SOUND_FX_SAMPLE_VOX_AHH:
    case SOUND_FX_SAMPLE_ACOUSTIC:
    case SOUND_FX_SAMPLE_HUMMING:
    case SOUND_FX_HYBRID_OCEAN_PAD:
        return ENGINE_EPIANO;

    /* ── FmSynth — 4-op YM2612-style FM ───────── */
    case SOUND_FX_FM_EPIANO:
    case SOUND_FX_FM_BELL:
        return ENGINE_FMSYNTH;

    /* ── Organ — tonewheel drawbar engine ──────── */
    case SOUND_FX_ORGAN_JAZZ:
    case SOUND_FX_ORGAN_FULL:
    case SOUND_FX_ORGAN_SOFT:
        return ENGINE_ORGAN;

    default:
        return ENGINE_EPIANO;
    }
}

/*
 * MultiSawSynth engine-specific presets.
 *
 * API (all uint8_t except Shift which is uint16_t):
 *   MultiSawSynth_SetDetune(uint8_t value)   — detune amount, 0..255
 *   MultiSawSynth_SetCount(uint8_t value)     — number of oscillators
 *   MultiSawSynth_SetShift(uint16_t value)    — sub-octave shift (0=off, >0=on)
 *   MultiSawSynth_SetProfile(uint8_t value)   — timbre profile / harmonic spread
 */
static void apply_multisaw_preset(uint8_t fx_id)
{
    uint8_t detune, count, profile;

    switch (fx_id) {
    case SOUND_FX_ANALOG_SAW:
        /* Bright, buzzy, harmonically rich */
        detune = 20;   count = 3;   profile = 25;
        printf("[BRIDGE] MultiSawSynth → Analog Saw\n");
        break;

    case SOUND_FX_ANALOG_SINE:
        /* Pure, clean fundamental tone */
        detune = 2;    count = 1;   profile = 5;
        printf("[BRIDGE] MultiSawSynth → Analog Sine\n");
        break;

    case SOUND_FX_ANALOG_TRIANGLE:
        /* Soft, mellow, flute-like */
        detune = 10;   count = 2;   profile = 12;
        printf("[BRIDGE] MultiSawSynth → Analog Triangle\n");
        break;

    case SOUND_FX_ANALOG_SQUARE:
        /* Hollow, retro, 8-bit character */
        detune = 30;   count = 3;   profile = 102;
        printf("[BRIDGE] MultiSawSynth → Analog Square\n");
        break;

    case SOUND_FX_HYBRID_JUNO_POLY:
        /* Classic Juno-106 polysynth pad — wide + chorus-like */
        detune = 38;   count = 4;   profile = 115;
        printf("[BRIDGE] MultiSawSynth → Juno Poly\n");
        break;

    case SOUND_FX_SAMPLE_ROBBO:
        /* Punchy synth bass — tight detune, heavy low end with sub-octave */
        detune = 12;   count = 2;   profile = 20;
        printf("[BRIDGE] MultiSawSynth → Robbo Bass\n");
        break;

    case SOUND_FX_HYBRID_SAWSQUARE:
        /* Layered saw + square — wide detune mimics layering */
        detune = 51;   count = 4;   profile = 76;
        printf("[BRIDGE] MultiSawSynth → SawSquare\n");
        break;

    case SOUND_FX_SAMPLE_SHUTTER:
        /* Percussive, clicky hit — tight transient, wide detune for
         * noise-like spread */
        detune = 76;   count = 3;   profile = 5;
        printf("[BRIDGE] MultiSawSynth → Shutter\n");
        break;

    default:
        /* Safe default */
        detune = 15;   count = 3;   profile = 25;
        printf("[BRIDGE] MultiSawSynth → Default (ID=%d)\n", fx_id);
        break;
    }

    MultiSawSynth_SetDetune(detune);
    MultiSawSynth_SetCount(count);
    MultiSawSynth_SetProfile(profile);
}

/*
 * ML_EPiano engine-specific presets.
 *
 * Five parameters shape the timbre:
 *   SetQuickDamping(value)     — 0.0..1.0, low = more sustain
 *   SetQuickDampingThr(value)  — 0.0..1.0, high = higher velocity needed
 *   SetModulationDepth(value)  — 0.0..1.0, tremolo/modulation amount
 *   SetCurve(value)            — 0.0..1.0, primary timbre curve
 *   SetCurve2(value)           — 0.0..1.0, secondary timbre curve
 */
static void apply_epiano_preset(uint8_t fx_id)
{
    float damp, dampThr, mod, curve, curve2;

    switch (fx_id) {
    case SOUND_FX_SAMPLE_PIANO:
        /* Upright piano */
        damp = 0.12f; dampThr = 0.50f; mod = 0.02f;
        curve = 0.45f; curve2 = 0.08f;
        printf("[BRIDGE] ML_EPiano → Piano\n");
        break;
    case SOUND_FX_SAMPLE_STRINGS:
        /* Orchestral string ensemble */
        damp = 0.50f; dampThr = 0.18f; mod = 0.25f;
        curve = 0.20f; curve2 = 0.25f;
        printf("[BRIDGE] ML_EPiano → Strings\n");
        break;
    case SOUND_FX_SAMPLE_FLUTE:
        /* Airy, breathy woodwind */
        damp = 0.30f; dampThr = 0.12f; mod = 0.04f;
        curve = 0.10f; curve2 = 0.15f;
        printf("[BRIDGE] ML_EPiano → Flute\n");
        break;
    case SOUND_FX_SAMPLE_WURLI:
        /* Wurlitzer electric piano */
        damp = 0.08f; dampThr = 0.60f; mod = 0.30f;
        curve = 0.75f; curve2 = 0.10f;
        printf("[BRIDGE] ML_EPiano → Wurli\n");
        break;
    case SOUND_FX_SAMPLE_VOX_AHH:
        /* Choir vocal pad */
        damp = 0.55f; dampThr = 0.20f; mod = 0.35f;
        curve = 0.12f; curve2 = 0.35f;
        printf("[BRIDGE] ML_EPiano → Vox Ahh\n");
        break;
    case SOUND_FX_SAMPLE_ACOUSTIC:
        /* Acoustic guitar */
        damp = 0.07f; dampThr = 0.55f; mod = 0.03f;
        curve = 0.50f; curve2 = 0.15f;
        printf("[BRIDGE] ML_EPiano → Acoustic\n");
        break;
    case SOUND_FX_SAMPLE_HUMMING:
        /* Soft human humming */
        damp = 0.55f; dampThr = 0.08f; mod = 0.14f;
        curve = 0.06f; curve2 = 0.22f;
        printf("[BRIDGE] ML_EPiano → Humming\n");
        break;
    case SOUND_FX_HYBRID_OCEAN_PAD:
        /* Ambient noise + FM wash — soft slow swell, wide modulation */
        damp = 0.70f; dampThr = 0.05f; mod = 0.55f;
        curve = 0.08f; curve2 = 0.42f;
        printf("[BRIDGE] ML_EPiano → Ocean Pad\n");
        break;
    default:
        /* Generic warm tone */
        damp = 0.22f; dampThr = 0.55f; mod = 0.20f;
        curve = 0.40f; curve2 = 0.10f;
        printf("[BRIDGE] ML_EPiano → Default (ID=%d)\n", fx_id);
        break;
    }

    s_epiano.SetQuickDamping(damp);
    s_epiano.SetQuickDampingThr(dampThr);
    s_epiano.SetModulationDepth(mod);
    s_epiano.SetCurve(curve);
    s_epiano.SetCurve2(curve2);
}

/*
 * EasySynth engine-specific presets.
 *
 * API:
 *   EasySynth_SetWaveForm(uint8_t, float)  — waveform (0=sine,1=tri,2=saw,3=rev_saw,4=square,5=noise,6=pulse)
 *   EasySynth_SetParam(param_id, float)    — parameter (see easySynth.h defines)
 */
static void apply_easysynth_preset(uint8_t fx_id)
{
    switch (fx_id) {
    case SOUND_FX_SAMPLE_VIBRAPHONE:
        /* Bell-like mallet: triangle wave, long release, bright filter */
        EasySynth_SetWaveForm(0, 1.0f);   /* triangle */
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_ATTACK,  0.01f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_DECAY,   0.05f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_SUSTAIN,  0.3f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_RELEASE, 1.5f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_CUTOFF, 0.7f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_RESO,  0.15f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MODULATION_SPEED, 0.3f);
        printf("[BRIDGE] EasySynth → Vibraphone\n");
        break;

    case SOUND_FX_SAMPLE_BRASS:
        /* Bright brass: saw wave, fast attack, medium release */
        EasySynth_SetWaveForm(0, 2.0f);   /* saw */
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_ATTACK,  0.03f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_DECAY,   0.15f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_SUSTAIN,  0.75f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_RELEASE, 0.4f);
        EasySynth_SetParam(EASYSYNTH_PARAM_FIL_ENV_ATTACK,  0.02f);
        EasySynth_SetParam(EASYSYNTH_PARAM_FIL_ENV_DECAY,   0.2f);
        EasySynth_SetParam(EASYSYNTH_PARAM_FIL_ENV_SUSTAIN,  0.1f);
        EasySynth_SetParam(EASYSYNTH_PARAM_FIL_ENV_RELEASE, 0.3f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_CUTOFF, 0.55f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_RESO,  0.08f);
        printf("[BRIDGE] EasySynth → Brass\n");
        break;

    case SOUND_FX_SAMPLE_CLARINET:
        /* Warm woodwind: pulse wave, soft attack, medium resonance */
        EasySynth_SetWaveForm(0, 6.0f);   /* pulse */
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_ATTACK,  0.06f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_DECAY,   0.1f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_SUSTAIN,  0.7f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_RELEASE, 0.5f);
        EasySynth_SetParam(EASYSYNTH_PARAM_FIL_ENV_ATTACK,  0.04f);
        EasySynth_SetParam(EASYSYNTH_PARAM_FIL_ENV_DECAY,   0.3f);
        EasySynth_SetParam(EASYSYNTH_PARAM_FIL_ENV_SUSTAIN,  0.05f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_CUTOFF, 0.4f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_RESO,  0.12f);
        printf("[BRIDGE] EasySynth → Clarinet\n");
        break;

    case SOUND_FX_SAMPLE_HARP:
        /* Plucked strings: square wave, zero sustain, bright filter */
        EasySynth_SetWaveForm(0, 4.0f);   /* square */
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_ATTACK,  0.005f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_DECAY,   0.08f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_SUSTAIN,  0.0f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_RELEASE, 0.8f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_CUTOFF, 0.65f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_RESO,  0.05f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VOICE_NOISE_LEVEL, 0.1f);
        printf("[BRIDGE] EasySynth → Harp\n");
        break;

    default:
        /* Saw wave, moderate defaults */
        EasySynth_SetWaveForm(0, 2.0f);   /* saw */
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_ATTACK,  0.01f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_DECAY,   0.2f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_SUSTAIN,  0.6f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_RELEASE, 0.5f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_CUTOFF, 0.5f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_RESO,  0.1f);
        printf("[BRIDGE] EasySynth → Default (ID=%d)\n", fx_id);
        break;
    }
}

/*
 * FmSynth engine-specific presets.
 *
 * API:
 *   FmSynth_SetAlgorithm(uint8_t param, float value)  — algorithm 0..7
 *   FmSynth_Feedback(uint8_t param, float value)       — feedback 0..1
 *   FmSynth_Attack(uint8_t param, float value)         — envelope attack rate
 *   FmSynth_Decay1(uint8_t param, float value)         — envelope decay 1 rate
 *   FmSynth_DecayL(uint8_t param, float value)         — envelope decay level
 *   FmSynth_Decay2(uint8_t param, float value)         — envelope decay 2 rate
 *   FmSynth_Release(uint8_t param, float value)        — envelope release rate
 *   FmSynth_LfoAM(uint8_t param, float value)          — LFO amplitude modulation
 *   FmSynth_LfoFM(uint8_t param, float value)          — LFO frequency modulation
 */
static void apply_fmsynth_preset(uint8_t fx_id)
{
    /*
     * IMPORTANT: FmSynth_SetAlgorithm(ALGO, TRIGGER)
     *   ALGO = algorithm number (0..7, see ml_fm.cpp case-swtich)
     *   TRIGGER = non-zero to apply (>0)
     *
     * FmSynth_SelectOp(OP, TRIGGER) selects which operator (0=OP4..3=OP1)
     * receives the following param calls.
     *
     * Per-operator envelope settings follow the classic DX7 EG model:
     *   Attack → Decay1 → DecayL(sustain) → Decay2 → Release
     */

    switch (fx_id) {
    case SOUND_FX_FM_EPIANO:
        /* Bright, percussive FM electric piano — algorithm 5 (classic DX7
         * E.Piano architecture: two stacks OP1→OP2→Out + OP3→OP4→Out),
         * moderate feedback, percussive envelope across all operators. */

        FmSynth_SetAlgorithm(4, 1.0f);   /* alg 5 (DX7 E.Piano 1) */
        FmSynth_Feedback(0, 0.35f);
        FmSynth_LfoAM(0, 0.0f);
        FmSynth_LfoFM(0, 0.02f);

        /* OP4 — high carrier, bright percussive hit, moderate decay */
        FmSynth_SelectOp(0, 1.0f);
        FmSynth_Attack(0,  0.07f);
        FmSynth_Decay1(0,  0.45f);
        FmSynth_DecayL(0,  0.60f);
        FmSynth_Decay2(0,  0.20f);
        FmSynth_Release(0,  0.55f);

        /* OP3 — modulator into OP4, similar percussive shape */
        FmSynth_SelectOp(1, 1.0f);
        FmSynth_Attack(0,  0.06f);
        FmSynth_Decay1(0,  0.40f);
        FmSynth_DecayL(0,  0.55f);
        FmSynth_Decay2(0,  0.18f);
        FmSynth_Release(0,  0.50f);

        /* OP2 — high carrier, woody body tone, softer attack */
        FmSynth_SelectOp(2, 1.0f);
        FmSynth_Attack(0,  0.10f);
        FmSynth_Decay1(0,  0.35f);
        FmSynth_DecayL(0,  0.70f);
        FmSynth_Decay2(0,  0.22f);
        FmSynth_Release(0,  0.60f);

        /* OP1 — modulator into OP2, adds harmonic complexity */
        FmSynth_SelectOp(3, 1.0f);
        FmSynth_Attack(0,  0.05f);
        FmSynth_Decay1(0,  0.30f);
        FmSynth_DecayL(0,  0.50f);
        FmSynth_Decay2(0,  0.12f);
        FmSynth_Release(0,  0.45f);

        printf("[BRIDGE] FmSynth → FM E.Piano (alg 5)\n");
        break;

    case SOUND_FX_FM_BELL:
        /* Bright, long-ringing bell — algorithm 4 (stack: OP1→OP2→OP4,
         * OP3→OP4, OP4→Out), high feedback, sharp attack with long
         * release tail. */

        FmSynth_SetAlgorithm(3, 1.0f);   /* alg 4 (strings/chimes) */
        FmSynth_Feedback(0, 0.70f);
        FmSynth_LfoAM(0, 0.0f);
        FmSynth_LfoFM(0, 0.10f);

        /* OP4 — carrier, bright metallic hit, long gentle release */
        FmSynth_SelectOp(0, 1.0f);
        FmSynth_Attack(0,  0.04f);
        FmSynth_Decay1(0,  0.30f);
        FmSynth_DecayL(0,  0.15f);
        FmSynth_Decay2(0,  0.10f);
        FmSynth_Release(0,  0.80f);

        /* OP3 — modulator into OP4, percussive transient */
        FmSynth_SelectOp(1, 1.0f);
        FmSynth_Attack(0,  0.03f);
        FmSynth_Decay1(0,  0.25f);
        FmSynth_DecayL(0,  0.10f);
        FmSynth_Decay2(0,  0.08f);
        FmSynth_Release(0,  0.70f);

        /* OP2 — modulator into OP4 via OP1, adds body */
        FmSynth_SelectOp(2, 1.0f);
        FmSynth_Attack(0,  0.06f);
        FmSynth_Decay1(0,  0.35f);
        FmSynth_DecayL(0,  0.20f);
        FmSynth_Decay2(0,  0.15f);
        FmSynth_Release(0,  0.75f);

        /* OP1 — modulates OP2, enhances harmonic content */
        FmSynth_SelectOp(3, 1.0f);
        FmSynth_Attack(0,  0.03f);
        FmSynth_Decay1(0,  0.20f);
        FmSynth_DecayL(0,  0.08f);
        FmSynth_Decay2(0,  0.05f);
        FmSynth_Release(0,  0.60f);

        printf("[BRIDGE] FmSynth → FM Bell (alg 4)\n");
        break;

    default:
        /* Generic FM tone — algorithm 0 (all-series: OP1→OP2→OP3→OP4→Out),
         * gentle feedback, moderate envelope on all operators. */
        FmSynth_SetAlgorithm(0, 1.0f);
        FmSynth_Feedback(0, 0.20f);
        FmSynth_LfoAM(0, 0.0f);
        FmSynth_LfoFM(0, 0.0f);

        FmSynth_SelectOp(0, 1.0f);
        FmSynth_Attack(0,  0.10f);
        FmSynth_Decay1(0,  0.30f);
        FmSynth_DecayL(0,  0.50f);
        FmSynth_Decay2(0,  0.15f);
        FmSynth_Release(0,  0.40f);

        FmSynth_SelectOp(1, 1.0f);
        FmSynth_Attack(0,  0.10f);
        FmSynth_Decay1(0,  0.25f);
        FmSynth_DecayL(0,  0.45f);
        FmSynth_Decay2(0,  0.12f);
        FmSynth_Release(0,  0.35f);

        FmSynth_SelectOp(2, 1.0f);
        FmSynth_Attack(0,  0.10f);
        FmSynth_Decay1(0,  0.30f);
        FmSynth_DecayL(0,  0.50f);
        FmSynth_Decay2(0,  0.15f);
        FmSynth_Release(0,  0.40f);

        FmSynth_SelectOp(3, 1.0f);
        FmSynth_Attack(0,  0.10f);
        FmSynth_Decay1(0,  0.30f);
        FmSynth_DecayL(0,  0.50f);
        FmSynth_Decay2(0,  0.15f);
        FmSynth_Release(0,  0.40f);

        printf("[BRIDGE] FmSynth → Default (ID=%d)\n", fx_id);
        break;
    }
}

/*
 * Organ engine-specific presets.
 *
 * Drawbar API (9 drawbars, 0–127 each):
 *   Organ_SetDrawbar(uint8_t idx, uint8_t value)
 *
 *   idx 0 = 16'  (sub-octave)
 *   idx 1 = 5⅓'  (fifth)
 *   idx 2 = 8'   (fundamental)
 *   idx 3 = 4'   (octave)
 *   idx 4 = 2⅔'  (twelfth)
 *   idx 5 = 2'   (2nd octave)
 *   idx 6 = 1⅗'  (tierce, 17th)
 *   idx 7 = 1⅓'  (19th)
 *   idx 8 = 1'   (3rd octave)
 *
 * Percussion:
 *   Organ_PercussionSet(uint8_t setting) — bitfield
 *
 * Leslie:
 *   Organ_SetLeslCtrl(uint8_t val) — 0–127 for rotary speed
 */
static void apply_organ_preset(uint8_t fx_id)
{
    switch (fx_id) {
    case SOUND_FX_ORGAN_JAZZ:
        /* Classic 888000000 jazz registration */
        Organ_SetDrawbar(0, 80);   /* 16'  */
        Organ_SetDrawbar(1,  0);   /* 5⅓' */
        Organ_SetDrawbar(2, 127);  /* 8'   */
        Organ_SetDrawbar(3, 110);  /* 4'   */
        Organ_SetDrawbar(4,  0);   /* 2⅔' */
        Organ_SetDrawbar(5,  0);   /* 2'   */
        Organ_SetDrawbar(6,  0);   /* 1⅗' */
        Organ_SetDrawbar(7,  0);   /* 1⅓' */
        Organ_SetDrawbar(8,  0);   /* 1'   */
        /* Percussion: off for classic jazz */
        Organ_PercussionSet(0);
        Organ_SetLeslCtrl(64);     /* medium rotary speed */
        printf("[BRIDGE] Organ → Jazz\n");
        break;

    case SOUND_FX_ORGAN_FULL:
        /* Full organ: all lower drawbars out */
        Organ_SetDrawbar(0, 80);   /* 16'  */
        Organ_SetDrawbar(1, 60);   /* 5⅓' */
        Organ_SetDrawbar(2, 127);  /* 8'   */
        Organ_SetDrawbar(3, 110);  /* 4'   */
        Organ_SetDrawbar(4, 70);   /* 2⅔' */
        Organ_SetDrawbar(5, 90);   /* 2'   */
        Organ_SetDrawbar(6, 50);   /* 1⅗' */
        Organ_SetDrawbar(7, 40);   /* 1⅓' */
        Organ_SetDrawbar(8, 60);   /* 1'   */
        Organ_PercussionSet(0);
        Organ_SetLeslCtrl(96);     /* fast rotary */
        printf("[BRIDGE] Organ → Full\n");
        break;

    case SOUND_FX_ORGAN_SOFT:
        /* Soft gospel: flutes + strings */
        Organ_SetDrawbar(0, 30);   /* 16'  */
        Organ_SetDrawbar(1,  0);   /* 5⅓' */
        Organ_SetDrawbar(2, 90);   /* 8'   */
        Organ_SetDrawbar(3,  0);   /* 4'   */
        Organ_SetDrawbar(4,  0);   /* 2⅔' */
        Organ_SetDrawbar(5,  0);   /* 2'   */
        Organ_SetDrawbar(6,  0);   /* 1⅗' */
        Organ_SetDrawbar(7,  0);   /* 1⅓' */
        Organ_SetDrawbar(8,  0);   /* 1'   */
        Organ_PercussionSet(0);
        Organ_SetLeslCtrl(32);     /* slow rotary */
        printf("[BRIDGE] Organ → Soft\n");
        break;

    default:
        /* Default: 888000000 */
        Organ_SetDrawbar(0, 80);
        Organ_SetDrawbar(1,  0);
        Organ_SetDrawbar(2, 127);
        Organ_SetDrawbar(3, 110);
        Organ_SetDrawbar(4,  0);
        Organ_SetDrawbar(5,  0);
        Organ_SetDrawbar(6,  0);
        Organ_SetDrawbar(7,  0);
        Organ_SetDrawbar(8,  0);
        Organ_PercussionSet(0);
        Organ_SetLeslCtrl(64);
        printf("[BRIDGE] Organ → Default (ID=%d)\n", fx_id);
        break;
    }
}

/*
 * Top-level preset dispatcher.
 * Silences old engine, switches, and applies the new preset.
 */
static void apply_sound_fx_preset(uint8_t fx_id)
{
    synth_engine_t new_eng = engine_for_fx(fx_id);

    /* Silently stop all notes on the OLD engine */
    engine_all_notes_off(s_active_engine);
    note_clear();

    /* Switch active engine */
    s_active_engine = new_eng;
    s_current_fx = fx_id;

    /* Apply the new engine's preset */
    switch (new_eng) {
    case ENGINE_MULTISAW:
        apply_multisaw_preset(fx_id);
        break;
    case ENGINE_EPIANO:
        apply_epiano_preset(fx_id);
        break;
    case ENGINE_EASYSYNTH:
        apply_easysynth_preset(fx_id);
        break;
    case ENGINE_ORGAN:
        apply_organ_preset(fx_id);
        break;
    case ENGINE_FMSYNTH:
        apply_fmsynth_preset(fx_id);
        break;
    default:
        break;
    }
}

void ml_synth_set_sound_fx(uint8_t fx_id)
{
    if (fx_id >= SOUND_FX_COUNT) return;

    apply_sound_fx_preset(fx_id);
    printf("[BRIDGE] Sound FX set to ID=%d\n", fx_id);
}

/* ═══════════════════════════════════════════════════
 *  UTILITIES
 * ═══════════════════════════════════════════════════ */

static void engine_all_notes_off(synth_engine_t eng)
{
    int i;

    switch (eng) {
    case ENGINE_EPIANO:
        for (i = 0; i < 128; i++) {
            s_epiano.NoteOff(MIDI_CH_EPIANO, (uint8_t)i);
        }
        break;
    case ENGINE_MULTISAW:
        for (i = 0; i < 128; i++) {
            MultiSawSynth_NoteOff(MIDI_CH_MULTISAW, (uint8_t)i);
        }
        break;
    case ENGINE_EASYSYNTH:
        EasySynth_AllNotesOff();
        break;
    case ENGINE_ORGAN:
        for (int i = 0; i < 128; i++) {
            Organ_NoteOff(0, (uint8_t)i);
        }
        break;
    case ENGINE_FMSYNTH:
        for (int i = 0; i < 128; i++) {
            FmSynth_NoteOff(0, (uint8_t)i);
        }
        break;
    default:
        break;
    }
}

void ml_synth_all_notes_off(void)
{
    int i;

    for (i = 0; i < 128; i++) s_epiano.NoteOff(MIDI_CH_EPIANO, (uint8_t)i);
    for (i = 0; i < 128; i++) MultiSawSynth_NoteOff(MIDI_CH_MULTISAW, (uint8_t)i);
    EasySynth_AllNotesOff();
    for (i = 0; i < 128; i++) Organ_NoteOff(0, (uint8_t)i);
    for (i = 0; i < 128; i++) FmSynth_NoteOff(0, (uint8_t)i);

    note_clear();
}

/* ═══════════════════════════════════════════════════
 *  AUDIO RENDERING — dispatch to active engine
 * ═══════════════════════════════════════════════════ */

/*
 * MultiSawSynth uses Q1_14 fixed-point (int16_t range -1.0..+1.0).
 * Convert to float after processing.
 */
static void multisaw_process_to_float(float *left, float *right, int len)
{
    /* Use VLA for Q1_14 buffers — SAMPLE_BUFFER_SIZE is typically 48 */
    Q1_14 buf_l[256];
    Q1_14 buf_r[256];
    int n;

    if (len <= 0 || len > 256) return;

    /* Zero buffers before processing — MultiSawSynth_Process *adds* to
     * the buffer (accumulate style), so uninitialised stack data would
     * introduce noise / DC offset. */
    memset(buf_l, 0, (size_t)len * sizeof(Q1_14));
    memset(buf_r, 0, (size_t)len * sizeof(Q1_14));

    MultiSawSynth_Process(buf_l, buf_r, len);

    /* Q1_14 → float: divide by 16384.0 (2^14) */
    for (n = 0; n < len; n++) {
        left[n]  = (float)buf_l[n].s16 / 16384.0f;
        right[n] = (float)buf_r[n].s16 / 16384.0f;
    }
}

synth_engine_t ml_synth_get_active_engine(void)
{
    return s_active_engine;
}

void ml_synth_process(float *left, float *right, int len)
{
    switch (s_active_engine) {

    case ENGINE_EPIANO:
        /* ML_EPiano::Process writes mono float; duplicate to stereo */
        s_epiano.Process(left, len);
        for (int n = 0; n < len; n++) {
            right[n] = left[n];
        }
        break;

    case ENGINE_MULTISAW:
        /* MultiSawSynth uses Q1_14 internally; convert to float */
        multisaw_process_to_float(left, right, len);
        break;

    case ENGINE_EASYSYNTH:
        /* EasySynth natively writes float stereo */
        EasySynth_Process(left, right, (uint32_t)len);
        break;

    case ENGINE_ORGAN:
        /* Organ_Process returns int16_t per sample; convert to float stereo */
        for (int n = 0; n < len; n++) {
            int16_t s = Organ_Process();
            left[n]  = (float)s / 32768.0f;
            right[n] = left[n];
        }
        break;

    case ENGINE_FMSYNTH: {
        /* FmSynth_Process writes mono float in → mono float out */
        float mono_out[256];
        memset(mono_out, 0, (size_t)len * sizeof(float));
        FmSynth_Process(left, mono_out, len);
        for (int n = 0; n < len; n++) {
            left[n]  = mono_out[n];
            right[n] = mono_out[n];
        }
        break;
    }

    default:
        break;
    }

    /* ═══════════════════════════════════════════════
     *  Polyphony gain normalization + soft‑clip
     *
     *  N active notes  →  per‑sample gain = 1 / √N
     *  (constant‑power assumption; maintains perceptual
     *   loudness while preventing integer overflow in
     *   Q1_14 conversion downstream.)
     *
     *  After gain, a fast‑tanh soft‑clipper catches any
     *  remaining transients above ±1.0.
     * ═══════════════════════════════════════════════ */
    if (s_active_count > 0) {
        float gain = 1.0f / sqrtf((float)s_active_count);
        for (int n = 0; n < len; n++) {
            left[n]  = fast_tanh(left[n]  * gain);
            right[n] = fast_tanh(right[n] * gain);
        }
    }
}

/* ═══════════════════════════════════════════════════
 *  STATUS / ACCESSORS
 * ═══════════════════════════════════════════════════ */

uint8_t ml_synth_get_cpu_load_pct(void)
{
    return s_cpu_load_pct;
}

bool ml_synth_get_underrun(void)
{
    bool ret = s_underrun;
    s_underrun = false;
    return ret;
}

ML_EPiano *ml_synth_get_epiano(void)
{
    return &s_epiano;
}

/* ═══════════════════════════════════════════════════
 *  GENERIC ENGINE PARAMETER CONTROL
 * ═══════════════════════════════════════════════════ */

void ml_synth_set_engine_param(uint8_t slider, uint8_t value)
{
    if (s_active_engine != ENGINE_EASYSYNTH) return;

    float val = (float)value / 127.0f;

    /* Map slider 0-5 to EasySynth parameters */
    switch (slider) {
    case 0: EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_CUTOFF, val);   break;
    case 1: EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_RESO,  val);   break;
    case 2: EasySynth_SetParam(EASYSYNTH_PARAM_MODULATION_PITCH, val);  break;
    case 3: EasySynth_SetParam(EASYSYNTH_PARAM_MODULATION_SPEED, val);  break;
    case 4: EasySynth_SetParam(EASYSYNTH_PARAM_VOICE_NOISE_LEVEL, val); break;
    case 5: EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_RELEASE, val);   break;
    default: break;
    }
}

#ifdef __cplusplus
}
#endif