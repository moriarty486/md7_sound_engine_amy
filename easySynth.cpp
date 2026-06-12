/*
 * Copyright (c) 2022-2023 Marcel Licence
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/**
 * @file easySynth.cpp
 * @author Marcel Licence (ported to ESP-IDF by moriarty486)
 * @date 17.12.2021
 *
 * @brief   Polyphonic synthesizer module — ESP-IDF port
 *
 * Implementation of a simple polyphonic synthesizer module
 * - supports polyphony (configurable max voices & oscillators)
 * - ADSR envelopes for velocity and filter
 * - Per-voice resonant filters
 * - Main stereo filter
 * - LFO modulation and pitch bend
 * - Wavetable-based oscillator with 7 waveforms
 */

#include "easySynth.h"

#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define M_2PI (M_PI * 2.0f)

/* ── Configurable polyphony ──────────────────────── */
#define EASY_VOICE_CNT    8
#define EASY_OSC_PER_VOICE 2

/* Wavetable size (power of two) */
#define EASY_WT_BITS      11
#define EASY_WT_LEN       (1 << EASY_WT_BITS)
#define EASY_WT_MASK      (EASY_WT_LEN - 1)

/* Pitch bend range in semitones */
#define EASY_BEND_RANGE   2.0f

/* ──────────────────────────────────────────────────
 *  WAVETABLE — pre-generated fixed waveforms
 * ────────────────────────────────────────────────── */

typedef float wt16_t[EASY_WT_LEN];

/* 130 partials per waveform for low-aliasing band-limited tables */
#define EASY_WT_PARTIALS 130

static wt16_t wt_sine;
static wt16_t wt_triangle;
static wt16_t wt_saw;
static wt16_t wt_rev_saw;
static wt16_t wt_square;
static wt16_t wt_noise;    /* white-noise table (randomised) */
static wt16_t wt_sample;   /* user-loadable (starts as sine) */
static wt16_t wt_pulse;    /* narrow pulse (25% duty) */

/*
 * Generate a band-limited wavetable.
 * partials controls harmonic count (low = dull, high = bright).
 */
static void wt_generate(float *table, float (*shape_fn)(float, float),
                        float duty, uint32_t partials)
{
    for (uint32_t i = 0; i < EASY_WT_LEN; i++) {
        float phase = (float)i / (float)EASY_WT_LEN;
        float sample = 0;
        for (uint32_t p = 1; p <= partials; p++) {
            sample += shape_fn(phase * (float)p, duty) / (float)p;
        }
        table[i] = sample;
    }
    /* Normalise */
    float peak = 0;
    for (uint32_t i = 0; i < EASY_WT_LEN; i++) {
        float v = fabsf(table[i]);
        if (v > peak) peak = v;
    }
    if (peak > 0.00001f) {
        for (uint32_t i = 0; i < EASY_WT_LEN; i++) {
            table[i] /= peak;
        }
    }
}

static float sine_shape(float phase, float duty) {
    (void)duty;
    return sinf(phase * M_2PI);
}
static float saw_shape(float phase, float duty) {
    (void)duty;
    float p = phase - floorf(phase);
    return 1.0f - 2.0f * p;
}
static float rev_saw_shape(float phase, float duty) {
    (void)duty;
    float p = phase - floorf(phase);
    return 2.0f * p - 1.0f;
}
static float tri_shape(float phase, float duty) {
    (void)duty;
    float p = phase - floorf(phase);
    return (p < 0.5f) ? (4.0f * p - 1.0f) : (3.0f - 4.0f * p);
}
static float square_shape(float phase, float duty) {
    (void)duty;
    float p = phase - floorf(phase);
    return (p < 0.5f) ? 1.0f : -1.0f;
}
static float pulse_shape(float phase, float duty) {
    float p = phase - floorf(phase);
    return (p < duty) ? 1.0f : -1.0f;
}

static void wt_init_all(void)
{
    static int done = 0;
    if (done) return;
    done = 1;

    wt_generate(wt_sine,     sine_shape,     0.5f, EASY_WT_PARTIALS);
    wt_generate(wt_triangle, tri_shape,      0.5f, EASY_WT_PARTIALS);
    wt_generate(wt_saw,      saw_shape,      0.5f, EASY_WT_PARTIALS);
    wt_generate(wt_rev_saw,  rev_saw_shape,  0.5f, EASY_WT_PARTIALS);
    wt_generate(wt_square,   square_shape,   0.5f, EASY_WT_PARTIALS);
    wt_generate(wt_pulse,    pulse_shape,    0.25f, EASY_WT_PARTIALS);

    /* White noise table: random values ±1 */
    for (uint32_t i = 0; i < EASY_WT_LEN; i++) {
        wt_noise[i] = ((float)rand() / (float)RAND_MAX) * 2.0f - 1.0f;
    }

    /* Sample table starts as a sine */
    memcpy(wt_sample, wt_sine, sizeof(wt16_t));
}

/* ──────────────────────────────────────────────────
 *  ENVELOPE — linear segment ADSR
 * ────────────────────────────────────────────────── */

typedef struct {
    float a;    /* attack  time (s) */
    float d;    /* decay   time (s) */
    float s;    /* sustain level (0..1) */
    float r;    /* release time (s) */
} env_params_t;

/* Per-instance state */
typedef struct {
    float out;
    float phase;    /* 0=idle, 1=attack, 2=decay, 3=sustain, 4=release */
    float inc;
    int   state;
    int   note_on;
} env_state_t;

static void env_update(env_state_t *st, const env_params_t *p,
                       float sampleRateInv)
{
    switch (st->state) {
    case 1: /* Attack */
        st->out += st->inc;
        if (st->out >= 1.0f) {
            st->out = 1.0f;
            st->state = 2;
            if (p->d > 0.00001f) {
                st->inc = (1.0f - p->s) / (p->d * (1.0f / sampleRateInv));
            } else {
                st->out = p->s;
                st->state = 3;
            }
        }
        break;
    case 2: /* Decay */
        st->out -= st->inc;
        if (st->out <= p->s) {
            st->out = p->s;
            st->state = 3;
        }
        break;
    case 3: /* Sustain — hold at p->s */ 
        break;
    case 4: /* Release */
        st->out -= st->inc;
        if (st->out <= 0.0f) {
            st->out = 0.0f;
            st->state = 0;
        }
        break;
    default:
        st->out = 0.0f;
        break;
    }
}

static void env_note_on(env_state_t *st, const env_params_t *p,
                        float sampleRate)
{
    st->state = 1;
    st->out   = 0.0f;
    if (p->a > 0.00001f) {
        st->inc = 1.0f / (p->a * sampleRate);
    } else {
        st->out = 1.0f;
        st->state = 2;
        if (p->d > 0.00001f) {
            st->inc = (1.0f - p->s) / (p->d * sampleRate);
        } else {
            st->out = p->s;
            st->state = 3;
        }
    }
    st->note_on = 1;
}

static void env_note_off(env_state_t *st, const env_params_t *p,
                         float sampleRate)
{
    st->state = 4;
    st->note_on = 0;
    if (p->r > 0.00001f) {
        st->inc = st->out / (p->r * sampleRate);
    } else {
        st->out = 0.0f;
        st->state = 0;
    }
}

/* ──────────────────────────────────────────────────
 *  RESONANT LOW-PASS FILTER — 12 dB/oct biquad
 * ────────────────────────────────────────────────── */

typedef struct {
    float b0, b1, b2, a1, a2;
    float z1, z2;   /* delay line */
    float cutoff;
    float reso;
    float sr;
} easy_filt_t;

static void filt_set(easy_filt_t *f, float cutoff, float reso)
{
    /*
     * Simple resonant LPF via bilinear transform.
     * Q = 1/sqrt(2) + reso * 4  →  squelch at reso=0, whistle at reso=1.
     */
    f->cutoff = cutoff;
    f->reso   = reso;
    float fs  = f->sr;
    float w0  = M_2PI * cutoff / fs;
    float cw  = cosf(w0);
    float sw  = sinf(w0);
    float q   = 0.707f + reso * 4.0f;
    float alpha = sw / (2.0f * q);

    float d = 1.0f / (1.0f + alpha);
    f->b0 = (1.0f - cw) * 0.5f * d;
    f->b1 = (1.0f - cw) * d;
    f->b2 = f->b0;
    f->a1 = -2.0f * cw * d;
    f->a2 = (1.0f - alpha) * d;
}

static inline float filt_step(easy_filt_t *f, float in)
{
    float out = f->b0 * in + f->z1;
    f->z1 = f->b1 * in - f->a1 * out + f->z2;
    f->z2 = f->b2 * in - f->a2 * out;
    return out;
}

/* ──────────────────────────────────────────────────
 *  POLYPHONIC VOICE STATE
 * ────────────────────────────────────────────────── */

typedef struct {
    int      note;          /* MIDI note or -1 if free */
    int      active;
    float    osc_phase;     /* oscillator phase accumulator */
    float    freq;          /* base frequency in Hz */
    float    velocity;
    float    vol;           /* current per-sample amplitude */
    env_state_t  vel_env;
    env_state_t  fil_env;
    easy_filt_t  voice_filt;
    float    osc_out[EASY_OSC_PER_VOICE]; /* per-oscillator output */
    int      osc_wave;      /* current waveform index */
    float    *osc_wt;       /* pointer to current wavetable */
} easy_voice_t;

/* ──────────────────────────────────────────────────
 *  GLOBAL STATE
 * ────────────────────────────────────────────────── */

static struct {
    easy_voice_t voices[EASY_VOICE_CNT];
    float   sr;
    float   sr_inv;
    easy_filt_t main_filt_l;
    easy_filt_t main_filt_r;
    float   noise_level;

    /* Envelope parameter presets */
    env_params_t vel_params;
    env_params_t fil_params;

    /* LFO */
    float   lfo_phase;
    float   lfo_freq;
    float   lfo_depth;  /* pitch modulation depth (semitones) */
    float   lfo_out;    /* current LFO value ±1 */

    /* Pitch bend */
    float   pitch_bend; /* -1..+1, mapped to ±bend_range semitones */
    float   bend_range;

    int     active_voices;
    float   output_norm;

    /* Waveform selection per MIDI channel */
    uint8_t ch_waveform[16];
} g;

/* ──────────────────────────────────────────────────
 *  MIDI-TO-FREQUENCY
 * ────────────────────────────────────────────────── */

static inline float m2f(uint8_t note)
{
    return 8.1757989156f * exp2f((float)note / 12.0f);
}

/* ──────────────────────────────────────────────────
 *  PUBLIC API
 * ────────────────────────────────────────────────── */

void EasySynth_Init(float sampleRate)
{
    memset(&g, 0, sizeof(g));
    g.sr = sampleRate;
    g.sr_inv = 1.0f / sampleRate;

    wt_init_all();

    /* Default envelope parameters */
    g.vel_params.a = 0.005f;
    g.vel_params.d = 0.12f;
    g.vel_params.s = 0.7f;
    g.vel_params.r = 0.2f;

    g.fil_params.a = 0.01f;
    g.fil_params.d = 0.3f;
    g.fil_params.s = 0.0f;
    g.fil_params.r = 0.3f;

    /* LFO defaults */
    g.lfo_freq  = 5.0f;
    g.lfo_depth = 0.0f;

    /* Pitch bend range */
    g.bend_range = EASY_BEND_RANGE;

    /* Voice filter resonance default */
    g.noise_level = 0.0f;

    /* Main filter */
    g.main_filt_l.sr = sampleRate;
    g.main_filt_r.sr = sampleRate;
    filt_set(&g.main_filt_l, 16000.0f, 0.1f);
    filt_set(&g.main_filt_r, 16000.0f, 0.1f);

    /* Init voice filters */
    for (int v = 0; v < EASY_VOICE_CNT; v++) {
        g.voices[v].note         = -1;
        g.voices[v].active       = 0;
        g.voices[v].voice_filt.sr = sampleRate;
        g.voices[v].osc_wt       = wt_saw;
        g.voices[v].osc_wave     = 2; /* saw */
        filt_set(&g.voices[v].voice_filt, 10000.0f, 0.2f);
    }

    /* Reset channel waveforms to saw */
    for (int ch = 0; ch < 16; ch++) {
        g.ch_waveform[ch] = 2; /* saw */
    }

    printf("[EASYSYNTH] Init done @ %.0f Hz, %u voices\n",
           (double)sampleRate, EASY_VOICE_CNT);
}

/* ── Find a free voice or steal the oldest ──────── */
static easy_voice_t *voice_alloc(void)
{
    /* Try a free slot first */
    for (int v = 0; v < EASY_VOICE_CNT; v++) {
        if (!g.voices[v].active) {
            return &g.voices[v];
        }
    }
    /* Steal voice 0 (circular — oldest triggered) */
    return &g.voices[0];
}

void EasySynth_NoteOn(uint8_t ch, uint8_t note, float vel)
{
    if (ch >= 16) return;
    easy_voice_t *v = voice_alloc();

    v->note     = note;
    v->active   = 1;
    v->velocity = vel;
    v->freq     = m2f(note);
    v->osc_phase = 0.0f;
    v->osc_wave  = g.ch_waveform[ch];
    v->vol       = 0.0f;

    /* Select wavetable */
    switch (v->osc_wave) {
    case 0:  v->osc_wt = wt_sine;     break;
    case 1:  v->osc_wt = wt_triangle; break;
    case 2:  v->osc_wt = wt_saw;      break;
    case 3:  v->osc_wt = wt_rev_saw;  break;
    case 4:  v->osc_wt = wt_square;   break;
    case 5:  v->osc_wt = wt_noise;    break;
    case 6:  v->osc_wt = wt_pulse;    break;
    default: v->osc_wt = wt_saw;      break;
    }

    /* Velocity envelope */
    env_note_on(&v->vel_env, &g.vel_params, g.sr);

    /* Filter envelope */
    env_note_on(&v->fil_env, &g.fil_params, g.sr);

    /* Reset voice filter state */
    v->voice_filt.z1 = 0;
    v->voice_filt.z2 = 0;
    filt_set(&v->voice_filt, 4000.0f + vel * 12000.0f, 0.2f);

    g.active_voices++;
}

void EasySynth_NoteOff(uint8_t ch, uint8_t note)
{
    (void)ch;
    for (int v = 0; v < EASY_VOICE_CNT; v++) {
        if (g.voices[v].active && g.voices[v].note == (int)note) {
            env_note_off(&g.voices[v].vel_env, &g.vel_params, g.sr);
            env_note_off(&g.voices[v].fil_env, &g.fil_params, g.sr);
        }
    }
}

void EasySynth_AllNotesOff(void)
{
    for (int v = 0; v < EASY_VOICE_CNT; v++) {
        g.voices[v].active = 0;
        g.voices[v].vel_env.state = 0;
        g.voices[v].vel_env.out = 0;
        g.voices[v].fil_env.state = 0;
        g.voices[v].fil_env.out = 0;
        g.voices[v].note = -1;
    }
    g.active_voices = 0;
}

void EasySynth_PitchBend(uint8_t ch, float bend)
{
    (void)ch;
    g.pitch_bend = bend; /* -1..+1 range */
}

void EasySynth_ModulationWheel(uint8_t ch, float value)
{
    (void)ch;
    g.lfo_depth = value * 2.0f; /* 0..2 semitones */
}

void EasySynth_SetParam(uint8_t slider, float value)
{
    switch (slider) {
    case EASYSYNTH_PARAM_VEL_ENV_ATTACK:
        g.vel_params.a = value;
        break;
    case EASYSYNTH_PARAM_VEL_ENV_DECAY:
        g.vel_params.d = value;
        break;
    case EASYSYNTH_PARAM_VEL_ENV_SUSTAIN:
        g.vel_params.s = value;
        break;
    case EASYSYNTH_PARAM_VEL_ENV_RELEASE:
        g.vel_params.r = value;
        break;
    case EASYSYNTH_PARAM_FIL_ENV_ATTACK:
        g.fil_params.a = value;
        break;
    case EASYSYNTH_PARAM_FIL_ENV_DECAY:
        g.fil_params.d = value;
        break;
    case EASYSYNTH_PARAM_FIL_ENV_SUSTAIN:
        g.fil_params.s = value;
        break;
    case EASYSYNTH_PARAM_FIL_ENV_RELEASE:
        g.fil_params.r = value;
        break;
    case EASYSYNTH_PARAM_MAIN_FILT_CUTOFF:
        value = 100.0f + value * 10000.0f;
        filt_set(&g.main_filt_l, value, g.main_filt_l.reso);
        filt_set(&g.main_filt_r, value, g.main_filt_r.reso);
        break;
    case EASYSYNTH_PARAM_MAIN_FILT_RESO:
        filt_set(&g.main_filt_l, g.main_filt_l.cutoff, value * 0.7f);
        filt_set(&g.main_filt_r, g.main_filt_r.cutoff, value * 0.7f);
        break;
    case EASYSYNTH_PARAM_VOICE_FILT_RESO:
        for (int v = 0; v < EASY_VOICE_CNT; v++) {
            filt_set(&g.voices[v].voice_filt,
                     g.voices[v].voice_filt.cutoff, value * 0.7f);
        }
        break;
    case EASYSYNTH_PARAM_VOICE_NOISE_LEVEL:
        g.noise_level = value * 0.3f;
        break;
    case EASYSYNTH_PARAM_PITCH_BEND_RANGE:
        g.bend_range = 1.0f + value * 11.0f; /* 1..12 semitones */
        break;
    case EASYSYNTH_PARAM_MODULATION_SPEED:
        g.lfo_freq = 0.1f + value * 15.0f; /* 0.1..15.1 Hz */
        break;
    case EASYSYNTH_PARAM_MODULATION_PITCH:
        /* value already handled via ModulationWheel */
        break;
    default:
        break;
    }
}

void EasySynth_SetWaveForm(uint8_t waveform, float value)
{
    int wf = (int)value;
    (void)waveform;
    for (int ch = 0; ch < 16; ch++) {
        g.ch_waveform[ch] = (uint8_t)(wf < 0 ? 0 : (wf > 6 ? 6 : wf));
    }
}

/* ──────────────────────────────────────────────────
 *  PER-SAMPLE RENDERING
 * ────────────────────────────────────────────────── */

static inline float osc_sample(easy_voice_t *v, float lfo_pitch_mod)
{
    /* Read wavetable with linear interpolation */
    float ph   = v->osc_phase * (float)EASY_WT_LEN;
    uint32_t i  = (uint32_t)ph;
    float    frac = ph - (float)i;
    uint32_t i2  = (i + 1) & EASY_WT_MASK;
    i &= EASY_WT_MASK;

    float s = v->osc_wt[i] * (1.0f - frac) + v->osc_wt[i2] * frac;

    /* Advance phase accumulator */
    float freq = v->freq;
    if (lfo_pitch_mod != 0.0f) {
        freq *= exp2f(lfo_pitch_mod / 12.0f);
    }
    v->osc_phase += freq * g.sr_inv;
    if (v->osc_phase >= 1.0f) v->osc_phase -= floorf(v->osc_phase);

    return s;
}

void EasySynth_Process(float *left, float *right, uint32_t len)
{
    memset(left,  0, (size_t)len * sizeof(float));
    memset(right, 0, (size_t)len * sizeof(float));

    float sr_inv = g.sr_inv;

    /* ── Update voice filter coefficients once per buffer ──
     * The filter envelope moves slowly (ms‑to‑second ADSR rates),
     * so recomputing biquad coefficients every sample is wasteful.
     * Doing it once per buffer (≈1 ms) is imperceptible and cuts
     * cosf/sinf calls by 48× per voice, preventing CPU overload
     * and the resulting I²S DMA underruns that cause crackling. */
    for (int v = 0; v < EASY_VOICE_CNT; v++) {
        easy_voice_t *pv = &g.voices[v];
        if (!pv->active) continue;
        float fc = 200.0f + pv->fil_env.out * 12000.0f;
        filt_set(&pv->voice_filt, fc, pv->voice_filt.reso);
    }

    for (uint32_t n = 0; n < len; n++) {
        /* ── Update LFO ── */
        g.lfo_phase += g.lfo_freq * sr_inv;
        if (g.lfo_phase >= 1.0f) g.lfo_phase -= 1.0f;
        g.lfo_out = sinf(g.lfo_phase * M_2PI) * g.lfo_depth;

        /* ── Pitch bend contribution ── */
        float bend_semitones = g.pitch_bend * g.bend_range;

        /* ── Mix active voices ─────────────────── */
        float mix_l = 0.0f;
        float mix_r = 0.0f;
        int   act   = 0;

        for (int v = 0; v < EASY_VOICE_CNT; v++) {
            easy_voice_t *pv = &g.voices[v];
            if (!pv->active) continue;

            /* Update envelopes */
            env_update(&pv->vel_env, &g.vel_params, sr_inv);
            env_update(&pv->fil_env, &g.fil_params, sr_inv);

            if (pv->vel_env.state == 0) {
                pv->active = 0;
                g.active_voices--;
                continue;
            }

            /* Oscillator output */
            float sig = osc_sample(pv, bend_semitones + g.lfo_out);

            /* Voice filter — coefficients already updated per‑buffer above */
            sig = filt_step(&pv->voice_filt, sig);

            /* Velocity envelope scales amplitude */
            sig *= pv->vel_env.out * pv->velocity;

            /* Noise blend */
            if (g.noise_level > 0.0001f) {
                float n = ((float)rand() / (float)RAND_MAX) * 2.0f - 1.0f;
                sig += n * g.noise_level * pv->vel_env.out;
            }

            /* Pan: fixed center for now */
            mix_l += sig;
            mix_r += sig;
            act++;
        }

        /* ── Apply main stereo filter ──────────── */
        mix_l = filt_step(&g.main_filt_l, mix_l);
        mix_r = filt_step(&g.main_filt_r, mix_r);

        /* ── Output ───────────────────────────── */
        left[n]  = mix_l;
        right[n] = mix_r;
    }
}