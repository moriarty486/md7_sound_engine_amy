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
#include "sd_card_bridge.h"
#include "esp_log.h"

static const char *BRIDGE_TAG = "ML_BRIDGE";

/* ── U7 (0-127) → float (0.0–1.0) ─────────────── */
static inline float u7_to_float(uint8_t v) {
    return (float)v / 127.0f;
}

#include <easySynth.h>
#include <ml_epiano.h>
#include <ml_multi_saw.h>
#include <ml_fm.h>
#include <ml_organ.h>
#include <ml_sampler.h>
#include <ml_types.h>

#include <esp_heap_caps.h>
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
 *  Synthesis engines sum voices without internal gain
 *  scaling → N voices can reach ±N before the limiter.
 *  We track unique held notes and apply per‑sample gain
 *  scaling followed by a fast‑tanh soft‑clipper.
 *
 *  Engine‑specific voice‑pile‑up countermeasures:
 *  • EasySynth: pre‑NoteOff before every NoteOn prevents
 *    duplicate voices on retriggers (see note_on case).
 * ═══════════════════════════════════════════════════ */
#define MAX_NOTES 24
static uint8_t s_active_notes[MAX_NOTES];   /* original (unshifted) notes  */
static uint8_t s_active_shifted[MAX_NOTES]; /* shifted note sent to engine */
static volatile uint8_t s_active_count = 0;

/* ── Sustain pedal (CC64) ─────────────────────── */
static bool    s_sustain_on = false;
static uint8_t s_sustained_notes[128];   /* shifted notes waiting for sustain release */
static uint8_t s_sustained_vels[128];    /* velocity at NoteOn time */
static uint8_t s_sustained_count = 0;

/* ── Deferred NoteOff for fade-out ── */
static uint8_t s_pending_off[128];
static uint8_t s_pending_off_count = 0;

/* ── Octave shift (from Board A CMD_SET_OCTAVE) ── */
static int8_t s_octave_shift = 0;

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
static uint8_t       s_sampler_initialised  = 0;

/* ── Local state ───────────────────────────────── */
static synth_engine_t s_active_engine = ENGINE_EPIANO;
static uint8_t        s_cpu_load_pct  = 0;
static bool           s_underrun      = false;
static uint8_t        s_current_fx    = 0;
static float          s_master_volume = 0.88f;  /* -1 dB headroom */

/* ── Forward declarations ──────────────────────── */
static void apply_sound_fx_preset(uint8_t fx_id);
static void engine_all_notes_off(synth_engine_t eng);
static void engine_note_off_direct(uint8_t n);
static void multisaw_process_to_float(float *left, float *right, int len);
static void apply_easysynth_preset(uint8_t fx_id);
static void apply_fmsynth_preset(uint8_t fx_id);
static void apply_organ_preset(uint8_t fx_id);
static void apply_sampler_preset(uint8_t fx_id);

/* ── Note‑count helpers ────────────────────────── */
static void note_add(uint8_t orig_note, uint8_t shifted_note)
{
    for (int i = 0; i < s_active_count; i++) {
        if (s_active_notes[i] == orig_note) {
            s_active_shifted[i] = shifted_note;
            return;
        }
    }
    if (s_active_count < MAX_NOTES) {
        s_active_notes[s_active_count]   = orig_note;
        s_active_shifted[s_active_count] = shifted_note;
        s_active_count++;
    }
}

/* Remove an original note and return the shifted note that was
 * sent to the engine at NoteOn time.  Returns 0 if not found. */
static uint8_t note_remove_get_shifted(uint8_t orig_note)
{
    for (int i = 0; i < s_active_count; i++) {
        if (s_active_notes[i] == orig_note) {
            uint8_t shifted = s_active_shifted[i];
            /* Compact by moving last into the slot */
            s_active_notes[i]   = s_active_notes[s_active_count - 1];
            s_active_shifted[i] = s_active_shifted[s_active_count - 1];
            s_active_count--;
            return shifted;
        }
    }
    return 0;
}

static void note_clear(void)
{
    s_active_count = 0;
    /* No need to explicitly zero the arrays — count=0 means they're empty */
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

    /* Sampler — multi-sample playback engine.
     * Sampler_Init internally resets the buffer config, so
     * Sampler_SetSampleBuffer MUST be called AFTER Init. */
    if (!s_sampler_initialised) {
        s_sampler_initialised = 1;

        Sampler_Init(SAMPLE_RATE);

        /* Register the buffer that was allocated in setup().
         * Must happen AFTER Sampler_Init because Init resets
         * the internal buffer config to zero. */
        {
            extern int16_t *sample_buffer;
            if (sample_buffer != NULL) {
                /* sample_buffer points to ps_calloc'd memory
                 * from setup().  Size is all free PSRAM (~8 MB). */
                Sampler_SetSampleBuffer((uint8_t *)sample_buffer,
                                        8 * 1024 * 1024);
                printf("[BRIDGE] Sampler buffer registered (from setup())\n");
            } else {
                printf("[BRIDGE] WARNING: sample_buffer is NULL — "
                       "SF2/WAV loading will fail\n");
            }
        }

        printf("[BRIDGE] Sampler init done @ %.0f Hz\n", (double)SAMPLE_RATE);
        printf("[BRIDGE] Sampler status: max=%" PRIu32
               " free=%" PRIu32 " used=%" PRIu32 "\n",
               Sampler_GetMaxSpace(), Sampler_GetFreeSpace(),
               Sampler_GetUsedSpace());

        /* NOTE: The precompiled libML_SynthTools.a has a hardcoded
         * limit of 239 samples (movi a8, 239 in Sampler_NewSample).
         * We do NOT load a built-in sine — every slot is reserved
         * for SD-card SF2/WAV samples.  If no samples are loaded,
         * the sampler will be silent until the user loads one. */
    }

    /* ML_EPiano — Init required before use */
    s_epiano.setSampleRate(SAMPLE_RATE);
    printf("[BRIDGE] ML_EPiano init done @ %.0f Hz\n", (double)SAMPLE_RATE);

    /* Apply hardcoded default sound effect */
    apply_sound_fx_preset(SOUND_FX_MULTISAW_SAW);
    s_current_fx = SOUND_FX_MULTISAW_SAW;
    printf("[BRIDGE] Init — default sound FX:  (ID=%d)\n",
           SOUND_FX_MULTISAW_SAW);
}

/* ═══════════════════════════════════════════════════
 *  NOTE EVENTS — dispatched to active engine only
 * ═══════════════════════════════════════════════════ */

void ml_synth_note_on(uint8_t note, uint8_t velocity)
{
    printf("[NOTE_DBG] → ml_synth_note_on  raw_note=%d  vel=%d  eng=%d  oct=%d\n",
           note, velocity, s_active_engine, s_octave_shift);

    /* Apply octave shift (Board A knob → CMD_SET_OCTAVE) */
    int shifted = (int)note + (int)s_octave_shift * 12;
    if (shifted < 0)   shifted = 0;
    if (shifted > 127) shifted = 127;
    uint8_t n = (uint8_t)shifted;

    /* Save count before tracking — used below to detect retrigger */
    uint8_t active_before = s_active_count;

    /* Track the original note + store its shifted pitch so
     * NoteOff always targets the exact note that was started,
     * even if the octave changes mid‑hold (per‑note lock). */
    note_add(note, n);

    /* Kill all fading voices — new note starts clean */
    if (s_pending_off_count > 0) {
        printf("[FADE_DBG] NoteOn flush: killing %d pending\n", s_pending_off_count);
        for (uint8_t i = 0; i < s_pending_off_count; i++) {
            engine_note_off_direct(s_pending_off[i]);
        }
        s_pending_off_count = 0;
    }

    switch (s_active_engine) {
    case ENGINE_EPIANO: {
        float vel = (float)velocity / 127.0f;
        s_epiano.NoteOn(MIDI_CH_EPIANO, n, vel);
        break;
    }
    case ENGINE_MULTISAW:
        MultiSawSynth_NoteOn(MIDI_CH_MULTISAW, n, velocity);
        break;
    case ENGINE_EASYSYNTH:
        EasySynth_NoteOff(0, n);
        EasySynth_NoteOn(0, n, (float)velocity / 127.0f);
        break;
    case ENGINE_ORGAN:
        Organ_NoteOn(0, n, velocity);
        break;
    case ENGINE_FMSYNTH: {
        float vel = (float)velocity / 127.0f;
        FmSynth_NoteOn(0, n, vel);
        break;
    }
    case ENGINE_SAMPLER:
        Sampler_NoteOn(0, n, velocity);
        break;
    default:
        break;
    }
}

void ml_synth_note_off(uint8_t note, uint8_t velocity)
{
    (void)velocity;
    uint8_t n = note_remove_get_shifted(note);
    if (n == 0) return;

    if (s_sustain_on) {
        if (s_sustained_count < 128) s_sustained_notes[s_sustained_count++] = n;
        return;
    }

    /* Defer all NoteOffs — envelope fades the playing voices */
    if (s_pending_off_count < 128) {
        s_pending_off[s_pending_off_count++] = n;
        printf("[FADE_DBG] deferred NoteOff n=%d  pending=%d  active=%d\n",
               n, s_pending_off_count, s_active_count);
    }
}

static void engine_note_off_direct(uint8_t n)
{
    switch (s_active_engine) {
    case ENGINE_EPIANO:
        s_epiano.NoteOff(MIDI_CH_EPIANO, n);
        break;
    case ENGINE_MULTISAW:
        MultiSawSynth_NoteOff(MIDI_CH_MULTISAW, n);
        break;
    case ENGINE_EASYSYNTH:
        EasySynth_NoteOff(0, n);
        break;
    case ENGINE_ORGAN:
        Organ_NoteOff(0, n);
        break;
    case ENGINE_FMSYNTH:
        FmSynth_NoteOff(0, n);
        break;
    case ENGINE_SAMPLER:
        Sampler_NoteOn(0, n, 0);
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
        s_master_volume = val;  /* applied in ml_synth_process */
        ESP_LOGI(BRIDGE_TAG, "Master volume: %d (%.2f)", value, (double)val);
        break;

    /* ── ML_EPiano engine parameters ──────────── */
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

    /* ── Effects chain parameters (Phase 0.2) ────
     *  ML_SynthTools library is precompiled without REVERB_ENABLED.
     *  These parameters are received and routed, but audio effect
     *  processing is a no-op until the library is recompiled with
     *  reverb/delay support.  The logging below confirms UART→param
     *  round-trip works end-to-end. */
    case PARAM_FX_TYPE:
        ESP_LOGI(BRIDGE_TAG, "FX_TYPE: %d (no-op — library lacks effect support)", value);
        break;
    case PARAM_FX_MIX:
        /* Delay wet/dry: 0=off, 127=full (uint8_t API) */
#ifdef MAX_DELAY_Q
        DelayQ_SetOutputLevel((uint8_t)0, value);
#endif
        ESP_LOGI(BRIDGE_TAG, "FX_MIX (delay level): %d", value);
        break;
    case PARAM_FX_TIME:
        /* Delay time: 0=~50ms, 127=~600ms */
#ifdef MAX_DELAY_Q
        {
            uint32_t samples = 2400 + (uint32_t)value * 200;
            DelayQ_SetLength((uint8_t)0, samples);
            ESP_LOGI(BRIDGE_TAG, "FX_TIME (delay): %d → %" PRIu32 " samples",
                     value, samples);
        }
#endif
        break;
    case PARAM_FX_FEEDBACK:
        /* Delay feedback: 0=none, 127=max (uint8_t API) */
#ifdef MAX_DELAY_Q
        DelayQ_SetFeedback((uint8_t)0, value);
#endif
        ESP_LOGI(BRIDGE_TAG, "FX_FEEDBACK (delay): %d", value);
        break;
    case PARAM_FX_RATE:
        ESP_LOGI(BRIDGE_TAG, "FX_RATE (mod rate): %d (no-op)", value);
        break;
    case PARAM_FILTER_CUTOFF:
        ESP_LOGI(BRIDGE_TAG, "FILTER_CUTOFF: %d (no-op)", value);
        break;
    case PARAM_FILTER_RES:
        ESP_LOGI(BRIDGE_TAG, "FILTER_RES: %d (no-op)", value);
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
    /* ── MultiSawSynth (0-4) ── */
    case 0 ... 4:   return ENGINE_MULTISAW;

    /* ── EasySynth (5-12) ── */
    case 5 ... 12:  return ENGINE_EASYSYNTH;

    /* ── ML_EPiano (13-18) ── */
    case 13 ... 18: return ENGINE_EPIANO;

    /* ── FmSynth (19-26) ── */
    case 19 ... 26: return ENGINE_FMSYNTH;

    /* ── Organ (27-30) ── */
    case 27 ... 30: return ENGINE_ORGAN;

    /* ── Sampler (31-34) ── */
    case 31 ... 34: return ENGINE_SAMPLER;

    default:        return ENGINE_EPIANO;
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
    case SOUND_FX_MULTISAW_SAW:   /* 0: bright buzzy saw */
        detune = 25;   count = 4;   profile = 30;
        printf("[BRIDGE] MultiSawSynth → Analog Saw\n"); break;
    case SOUND_FX_MULTISAW_JUNO_POLY: /* 1: ultra-wide chorus */
        detune = 55;   count = 4;   profile = 127;
        printf("[BRIDGE] MultiSawSynth → Juno Poly\n"); break;
    case SOUND_FX_MULTISAW_ROBBO:  /* 2: deep sub bass */
        detune = 8;    count = 1;   profile = 10;
        printf("[BRIDGE] MultiSawSynth → Robbo Bass\n"); break;
    case SOUND_FX_MULTISAW_SAWSQUARE: /* 3: aggressive layered */
        detune = 70;   count = 4;   profile = 90;
        printf("[BRIDGE] MultiSawSynth → SawSquare\n"); break;
    case SOUND_FX_MULTISAW_SHUTTER: /* 4: noise percussion */
        detune = 100;  count = 4;   profile = 2;
        printf("[BRIDGE] MultiSawSynth → Shutter\n"); break;
    default:
        detune = 15;   count = 3;   profile = 25;
        printf("[BRIDGE] MultiSawSynth → Default\n"); break;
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
    case SOUND_FX_EPIANO_PIANO:
        /* Upright piano */
        damp = 0.12f; dampThr = 0.50f; mod = 0.02f;
        curve = 0.45f; curve2 = 0.08f;
        printf("[BRIDGE] ML_EPiano → Piano\n");
        break;
    case SOUND_FX_EPIANO_STRINGS:
        /* Orchestral string ensemble */
        damp = 0.50f; dampThr = 0.18f; mod = 0.25f;
        curve = 0.20f; curve2 = 0.25f;
        printf("[BRIDGE] ML_EPiano → Strings\n");
        break;
    case SOUND_FX_EPIANO_WURLI:
        /* Wurlitzer electric piano */
        damp = 0.08f; dampThr = 0.60f; mod = 0.30f;
        curve = 0.75f; curve2 = 0.10f;
        printf("[BRIDGE] ML_EPiano → Wurli\n");
        break;
    case SOUND_FX_EPIANO_VOX_AHH:
        /* Choir vocal pad */
        damp = 0.55f; dampThr = 0.20f; mod = 0.35f;
        curve = 0.12f; curve2 = 0.35f;
        printf("[BRIDGE] ML_EPiano → Vox Ahh\n");
        break;
    case SOUND_FX_EPIANO_ACOUSTIC:
        /* Acoustic guitar */
        damp = 0.07f; dampThr = 0.55f; mod = 0.03f;
        curve = 0.50f; curve2 = 0.15f;
        printf("[BRIDGE] ML_EPiano → Acoustic\n");
        break;
    case SOUND_FX_EPIANO_OCEAN_PAD:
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
    case SOUND_FX_EASYSYNTH_VIBRAPHONE:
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

    case SOUND_FX_EASYSYNTH_BRASS:
        EasySynth_SetWaveForm(0, 2.0f);   /* saw */
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_ATTACK,  0.02f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_DECAY,   0.12f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_SUSTAIN,  0.70f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_RELEASE, 0.35f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_CUTOFF, 0.70f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_RESO,  0.10f);
        printf("[BRIDGE] EasySynth → Brass\n");
        break;

    case SOUND_FX_EASYSYNTH_CLARINET:
        EasySynth_SetWaveForm(0, 6.0f);   /* pulse */
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_ATTACK,  0.10f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_DECAY,   0.20f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_SUSTAIN,  0.55f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_RELEASE, 0.60f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_CUTOFF, 0.35f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_RESO,  0.20f);
        printf("[BRIDGE] EasySynth → Clarinet\n");
        break;

    case SOUND_FX_EASYSYNTH_HARP:
        EasySynth_SetWaveForm(0, 4.0f);   /* square — bright transient */
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_ATTACK,  0.002f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_DECAY,   0.30f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_SUSTAIN,  0.0f);  /* plucked — no sustain! */
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_RELEASE, 0.05f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_CUTOFF, 0.80f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_RESO,  0.02f);
        printf("[BRIDGE] EasySynth → Harp\n");
        break;

    case SOUND_FX_EASYSYNTH_STRINGS:
        EasySynth_SetWaveForm(0, 2.0f);   /* saw */
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_ATTACK,  0.30f);  /* slow swell */
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_DECAY,   0.40f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_SUSTAIN,  0.60f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_RELEASE, 1.50f);  /* long fade */
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_CUTOFF, 0.35f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_RESO,  0.40f);  /* warm resonance */
        printf("[BRIDGE] EasySynth → Strings\n");
        break;

    case SOUND_FX_EASYSYNTH_LEAD:
        EasySynth_SetWaveForm(0, 3.0f);   /* reverse saw — aggressive */
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_ATTACK,  0.005f); /* instant */
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_DECAY,   0.08f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_SUSTAIN,  0.90f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_RELEASE, 0.15f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_CUTOFF, 0.90f); /* wide open */
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_RESO,  0.25f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MODULATION_SPEED, 0.55f);  /* vibrato */
        printf("[BRIDGE] EasySynth → Lead\n");
        break;

    case SOUND_FX_EASYSYNTH_FLUTE:
        EasySynth_SetWaveForm(0, 0.0f);   /* pure sine */
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_ATTACK,  0.12f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_DECAY,   0.25f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_SUSTAIN,  0.50f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_RELEASE, 0.80f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_CUTOFF, 0.55f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_RESO,  0.03f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VOICE_NOISE_LEVEL, 0.08f); /* breath */
        printf("[BRIDGE] EasySynth → Flute\n");
        break;

    case SOUND_FX_EASYSYNTH_ORGAN:
        EasySynth_SetWaveForm(0, 6.0f);   /* pulse */
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_ATTACK,  0.005f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_DECAY,   0.02f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_SUSTAIN,  0.95f);
        EasySynth_SetParam(EASYSYNTH_PARAM_VEL_ENV_RELEASE, 0.03f);  /* instant off */
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_CUTOFF, 0.55f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MAIN_FILT_RESO,  0.05f);
        EasySynth_SetParam(EASYSYNTH_PARAM_MODULATION_SPEED, 0.60f);
        printf("[BRIDGE] EasySynth → Organ\n");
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
    case SOUND_FX_FMSYNTH_EPIANO:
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

    case SOUND_FX_FMSYNTH_BELL:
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

    case SOUND_FX_FMSYNTH_BRASS:
        FmSynth_SetAlgorithm(4, 1.0f);
        FmSynth_Feedback(0, 0.25f);
        FmSynth_LfoAM(0, 0.0f);
        FmSynth_LfoFM(0, 0.03f);
        FmSynth_SelectOp(0, 1.0f);
        FmSynth_Attack(0, 0.08f); FmSynth_Decay1(0, 0.20f); FmSynth_DecayL(0, 0.70f);
        FmSynth_Decay2(0, 0.15f); FmSynth_Release(0, 0.30f);
        FmSynth_SelectOp(1, 1.0f);
        FmSynth_Attack(0, 0.06f); FmSynth_Decay1(0, 0.22f); FmSynth_DecayL(0, 0.60f);
        FmSynth_Decay2(0, 0.12f); FmSynth_Release(0, 0.28f);
        FmSynth_SelectOp(2, 1.0f);
        FmSynth_Attack(0, 0.10f); FmSynth_Decay1(0, 0.18f); FmSynth_DecayL(0, 0.65f);
        FmSynth_Decay2(0, 0.14f); FmSynth_Release(0, 0.35f);
        FmSynth_SelectOp(3, 1.0f);
        FmSynth_Attack(0, 0.05f); FmSynth_Decay1(0, 0.15f); FmSynth_DecayL(0, 0.50f);
        FmSynth_Decay2(0, 0.10f); FmSynth_Release(0, 0.25f);
        printf("[BRIDGE] FmSynth → FM Brass (alg 5)\n");
        break;

    case SOUND_FX_FMSYNTH_BASS:
        FmSynth_SetAlgorithm(1, 1.0f);
        FmSynth_Feedback(0, 0.60f);
        FmSynth_LfoAM(0, 0.0f);
        FmSynth_LfoFM(0, 0.01f);
        FmSynth_SelectOp(0, 1.0f);
        FmSynth_Attack(0, 0.02f); FmSynth_Decay1(0, 0.15f); FmSynth_DecayL(0, 0.80f);
        FmSynth_Decay2(0, 0.08f); FmSynth_Release(0, 0.15f);
        FmSynth_SelectOp(1, 1.0f);
        FmSynth_Attack(0, 0.02f); FmSynth_Decay1(0, 0.10f); FmSynth_DecayL(0, 0.70f);
        FmSynth_Decay2(0, 0.06f); FmSynth_Release(0, 0.12f);
        printf("[BRIDGE] FmSynth → FM Bass (alg 2)\n");
        break;

    case SOUND_FX_FMSYNTH_STRINGS:
        FmSynth_SetAlgorithm(2, 1.0f);
        FmSynth_Feedback(0, 0.15f);
        FmSynth_LfoAM(0, 0.02f);
        FmSynth_LfoFM(0, 0.04f);
        FmSynth_SelectOp(0, 1.0f);
        FmSynth_Attack(0, 0.20f); FmSynth_Decay1(0, 0.30f); FmSynth_DecayL(0, 0.60f);
        FmSynth_Decay2(0, 0.20f); FmSynth_Release(0, 0.80f);
        FmSynth_SelectOp(1, 1.0f);
        FmSynth_Attack(0, 0.15f); FmSynth_Decay1(0, 0.25f); FmSynth_DecayL(0, 0.55f);
        FmSynth_Decay2(0, 0.15f); FmSynth_Release(0, 0.70f);
        printf("[BRIDGE] FmSynth → FM Strings (alg 3)\n");
        break;

    case SOUND_FX_FMSYNTH_LEAD:
        FmSynth_SetAlgorithm(0, 1.0f);
        FmSynth_Feedback(0, 0.40f);
        FmSynth_LfoAM(0, 0.0f);
        FmSynth_LfoFM(0, 0.06f);
        FmSynth_SelectOp(0, 1.0f);
        FmSynth_Attack(0, 0.03f); FmSynth_Decay1(0, 0.10f); FmSynth_DecayL(0, 0.90f);
        FmSynth_Decay2(0, 0.05f); FmSynth_Release(0, 0.20f);
        FmSynth_SelectOp(1, 1.0f);
        FmSynth_Attack(0, 0.02f); FmSynth_Decay1(0, 0.08f); FmSynth_DecayL(0, 0.85f);
        FmSynth_Decay2(0, 0.04f); FmSynth_Release(0, 0.18f);
        printf("[BRIDGE] FmSynth → FM Lead (alg 1)\n");
        break;

    case SOUND_FX_FMSYNTH_ORGAN:
        FmSynth_SetAlgorithm(6, 1.0f);
        FmSynth_Feedback(0, 0.0f);
        FmSynth_LfoAM(0, 0.03f);
        FmSynth_LfoFM(0, 0.02f);
        FmSynth_SelectOp(0, 1.0f);
        FmSynth_Attack(0, 0.05f); FmSynth_Decay1(0, 0.05f); FmSynth_DecayL(0, 0.95f);
        FmSynth_Decay2(0, 0.03f); FmSynth_Release(0, 0.10f);
        FmSynth_SelectOp(1, 1.0f);
        FmSynth_Attack(0, 0.05f); FmSynth_Decay1(0, 0.05f); FmSynth_DecayL(0, 0.95f);
        FmSynth_Decay2(0, 0.03f); FmSynth_Release(0, 0.10f);
        printf("[BRIDGE] FmSynth → FM Organ (alg 7)\n");
        break;

    case SOUND_FX_FMSYNTH_STEELDRUM:
        FmSynth_SetAlgorithm(5, 1.0f);
        FmSynth_Feedback(0, 0.50f);
        FmSynth_LfoAM(0, 0.0f);
        FmSynth_LfoFM(0, 0.08f);
        FmSynth_SelectOp(0, 1.0f);
        FmSynth_Attack(0, 0.01f); FmSynth_Decay1(0, 0.08f); FmSynth_DecayL(0, 0.10f);
        FmSynth_Decay2(0, 0.05f); FmSynth_Release(0, 0.60f);
        FmSynth_SelectOp(1, 1.0f);
        FmSynth_Attack(0, 0.01f); FmSynth_Decay1(0, 0.06f); FmSynth_DecayL(0, 0.08f);
        FmSynth_Decay2(0, 0.04f); FmSynth_Release(0, 0.50f);
        printf("[BRIDGE] FmSynth → FM Steel Drum (alg 6)\n");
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
        /* ── Match official ml_synth_organ_example init sequence ── */
        Organ_SetLeslCtrl(96);                  /* fast rotary speed */
        Organ_PercussionSet(CTRL_ROTARY_ACTIVE); /* enable leslie (1st call
                                                   * initialises internal state) */
        Organ_PercussionSet(CTRL_ROTARY_ACTIVE); /* enable leslie (2nd call
                                                   * required — documented quirk) */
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
        Organ_SetLeslCtrl(127);                 /* max rotary speed */
        Organ_PercussionSet(CTRL_ROTARY_ACTIVE); /* enable leslie */
        Organ_PercussionSet(CTRL_ROTARY_ACTIVE); /* required 2nd call */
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
        Organ_SetLeslCtrl(64);                  /* slow rotary speed */
        Organ_PercussionSet(CTRL_ROTARY_ACTIVE); /* enable leslie */
        Organ_PercussionSet(CTRL_ROTARY_ACTIVE); /* required 2nd call */
        printf("[BRIDGE] Organ → Soft\n");
        break;

    case SOUND_FX_ORGAN_PERC:
        Organ_SetDrawbar(0, 80);
        Organ_SetDrawbar(1,  0);
        Organ_SetDrawbar(2, 127);
        Organ_SetDrawbar(3, 110);
        Organ_SetDrawbar(4,  0);
        Organ_SetDrawbar(5,  0);
        Organ_SetDrawbar(6,  0);
        Organ_SetDrawbar(7,  0);
        Organ_SetDrawbar(8,  0);
        Organ_SetLeslCtrl(80);
        Organ_PercussionSet(CTRL_ROTARY_ACTIVE);
        Organ_PercussionSet(CTRL_ROTARY_ACTIVE);
        printf("[BRIDGE] Organ → Perc\n");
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
        Organ_SetLeslCtrl(64);
        Organ_PercussionSet(CTRL_ROTARY_ACTIVE);
        Organ_PercussionSet(CTRL_ROTARY_ACTIVE);
        printf("[BRIDGE] Organ → Default (ID=%d)\n", fx_id);
        break;
    }
}

/*
 * Sampler engine presets.
 *
 * Sampler_ProgramChange(ch, program_number) selects a PRESET
 * from the loaded soundfont — NOT a "bank."  The SF2 loader
 * iterates every preset in the file and assigns each to a
 * sequential program number.  Program 0 = first preset in SF2,
 * program 3 = fourth preset, etc.
 *
 * The LVGL "bank" selector (fx_id 31→prog 0, 32→prog 1, …)
 * is really a PROGRAM selector — each slot plays a different
 * instrument from the same soundfont.  This is why they sound
 * different: they ARE different instruments.
 */
static void apply_sampler_preset(uint8_t fx_id)
{
    (void)fx_id;
    uint8_t prog = sd_card_get_loaded_program();
    Sampler_ProgramChange(0, prog);

    /* Long release for musical fade-out */
    Sampler_ChangeParameter((uint8_t)SAMPLER_PARAM_HOLD, (uint8_t)127);
    Sampler_ChangeParameter((uint8_t)SAMPLER_PARAM_RELEASE, (uint8_t)110);
}

/*
 * Top-level preset dispatcher.
 * Silences old engine, switches, and applies the new preset.
 */
static void apply_sound_fx_preset(uint8_t fx_id)
{
    synth_engine_t new_eng = engine_for_fx(fx_id);

    printf("[ENG_DBG] apply_sound_fx_preset  fx_id=%d  old_eng=%d → new_eng=%d\n",
           fx_id, s_active_engine, new_eng);

    /* When switching WITHIN the sampler, just change the program.
     * AllNotesOff resets the program to 0, which defeats ProgramChange.
     * Cross-engine switches still need full cleanup. */
    if (new_eng == ENGINE_SAMPLER && s_active_engine == ENGINE_SAMPLER) {
        note_clear();
        apply_sampler_preset(fx_id);
        s_current_fx = fx_id;
        return;
    }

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
    case ENGINE_SAMPLER:
        apply_sampler_preset(fx_id);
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
    case ENGINE_SAMPLER:
        printf("[ENG_DBG] engine_all_notes_off(SAMPLER)  active_count was %d\n",
               s_active_count);
        Sampler_AllNotesOff();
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
    Sampler_AllNotesOff();

    note_clear();
    s_sustained_count = 0;
}

/* ── Sustain pedal (CC64) ────────────────────────── */

void ml_synth_set_sustain(bool on)
{
    s_sustain_on = on;
    if (!on && s_sustained_count > 0) {
        /* Pedal released — send deferred NoteOffs */
        for (uint8_t i = 0; i < s_sustained_count; i++) {
            engine_note_off_direct(s_sustained_notes[i]);
        }
        s_sustained_count = 0;
    }
}

/* ── Octave shift ────────────────────────────────── */

int8_t ml_synth_set_octave(int8_t octave)
{
    /* Clamp to reasonable range */
    if (octave < -1) octave = -1;
    if (octave >  3) octave =  3;

    /* Per‑note lock: held notes keep their original pitch.
     * Only new notes (via ml_synth_note_on) will use the new octave.
     * No retrigger needed — just store the value. */
    s_octave_shift = octave;
    return s_octave_shift;
}

int8_t ml_synth_get_octave(void)
{
    return s_octave_shift;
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

    case ENGINE_ORGAN: {
        /* Organ_Process_Buf fills an int32_t mono buffer with int16‑range
         * samples.  Audio_OutputMono normalises by INT16_MAX (32767);
         * match that scaling here.
         *
         * The organ runs well below full‑scale to leave headroom for
         * all nine drawbars at maximum.  6× pre‑gain lifts it to
         * parity with the other engines without hitting the limiter.
         *
         * IMPORTANT: the organ is a fully polyphonic tonewheel engine
         * that manages its own voice levels internally.  Do NOT apply
         * the per‑voice polyphony gain normalisation below — it would
         * make chords progressively quieter. */
        int32_t mono_buf[256];
        memset(mono_buf, 0, (size_t)len * sizeof(int32_t));
        Organ_Process_Buf(mono_buf, (uint8_t)len);
        for (int n = 0; n < len; n++) {
            left[n]  = (float)mono_buf[n] * (6.0f / 32768.0f);
            right[n] = left[n];
        }
        break;
    }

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

    case ENGINE_SAMPLER: {
        /* Sampler outputs Q1_14 stereo — convert to float.
         * 4× pre-gain + noise gate + per-block release fade.
         * When no notes are active, fade to zero over ~50 ms
         * to eliminate the DC-offset static on note-off. */
        Q1_14 buf_l[256];
        Q1_14 buf_r[256];
        memset(buf_l, 0, (size_t)len * sizeof(Q1_14));
        memset(buf_r, 0, (size_t)len * sizeof(Q1_14));
        Sampler_Process(buf_l, buf_r, (uint32_t)len);

        /* Release fade: ramp down when no notes held */
        static int   s_samp_silent_blocks = 0;
        #define       SAMP_FADE_BLOCKS    100  /* ~533 ms musical fade-out */
        if (s_active_count == 0) {
            if (s_samp_silent_blocks < SAMP_FADE_BLOCKS)
                s_samp_silent_blocks++;
        } else {
            s_samp_silent_blocks = 0;
        }
        float fade_gain = 1.0f;
        if (s_samp_silent_blocks > 0) {
            fade_gain = 1.0f - (float)s_samp_silent_blocks
                              / (float)SAMP_FADE_BLOCKS;
            if (fade_gain < 0.0f) fade_gain = 0.0f;
        }

        for (int n = 0; n < len; n++) {
            float sl = (float)buf_l[n].s16;
            float sr = (float)buf_r[n].s16;
            /* Noise gate at ~-48 dBFS (16/16384) */
            if (sl > -16.0f && sl < 16.0f) sl = 0.0f;
            if (sr > -16.0f && sr < 16.0f) sr = 0.0f;
            left[n]  = sl * (4.0f / 16384.0f) * fade_gain;
            right[n] = sr * (4.0f / 16384.0f) * fade_gain;
        }
        break;
    }

    default:
        break;
    }

    /* ── 1s fade-out when all notes released ── */
    {
        static float s_env_gain = 0.0f;
        static int   s_env_dbg2 = 0;
        if (s_active_count > 0) {
            if (s_env_gain < 0.5f) {
                s_env_gain = 1.0f;
                if (s_env_dbg2 < 2) { s_env_dbg2++; printf("[ENV] jumped to 1.0\n"); }
            } else {
                s_env_gain += (1.0f - s_env_gain) * 0.1f;
            }
        } else {
            s_env_gain *= 0.996f;
            if (s_env_dbg2 == 2) { s_env_dbg2++; printf("[ENV] decaying start %.3f\n", (double)s_env_gain); }
        }
        for (int n = 0; n < len; n++) {
            left[n]  *= s_env_gain;
            right[n] *= s_env_gain;
        }
        if (s_env_gain < 0.01f && s_pending_off_count > 0) {
            printf("[FADE_DBG] fade complete, flushing %d pending\n", s_pending_off_count);
            for (uint8_t i = 0; i < s_pending_off_count; i++)
                engine_note_off_direct(s_pending_off[i]);
            s_pending_off_count = 0;
        }
    }

    /* ═══════════════════════════════════════════════
     *  Polyphony gain normalization + soft‑clip
     *
     *  Engines that sum raw voices (EasySynth, FmSynth,
     *  MultiSawSynth) need per‑voice gain scaling to prevent
     *  overflow.  The Organ is a tonewheel engine that manages
     *  its own polyphonic headroom — skip it.
     *
     *  Gain formula: 1/(0.6·N + 0.4).  See engine case above
     *  for per‑engine exceptions.
     * ═══════════════════════════════════════════════ */
    if (s_active_count > 0 && s_active_engine != ENGINE_ORGAN
                          && s_active_engine != ENGINE_SAMPLER) {
        float gain = 1.0f / ((float)s_active_count * 0.6f + 0.4f);
        for (int n = 0; n < len; n++) {
            float vl = fast_tanh(left[n]  * gain);
            float vr = fast_tanh(right[n] * gain);
            left[n]  = (vl >  1.0f) ?  1.0f : ((vl < -1.0f) ? -1.0f : vl);
            right[n] = (vr >  1.0f) ?  1.0f : ((vr < -1.0f) ? -1.0f : vr);
        }
    }

    /* Master volume (from Settings → Speaker Vol / HP Vol) */
    if (s_master_volume < 0.999f) {
        for (int n = 0; n < len; n++) {
            left[n]  *= s_master_volume;
            right[n] *= s_master_volume;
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