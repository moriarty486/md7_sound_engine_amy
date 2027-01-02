/*
 * amy_bridge.cpp — UART Protocol → AMY Synth Engine Bridge
 *
 * Translates Board A's UART commands into AMY events.
 * ES8388 gets I2C register init only; AMY handles I2S audio directly.
 */

#include "amy_bridge.h"
#include "midi_out.h"
#include "midi_clock_esp.h"
#include "raw_pwr_test.h"   /* TEMPORARY raw output-power test */
#include "mic_recorder.h"
#include "es8388_driver.h"
#include "sd_card_bridge.h"
#include "load_info.h"
#include "usb_audio_host.h"
#include "pin_config_c.h"
#include "md7_protocol.h"   /* PARAM_* ids for the AUX3 settings */
#include "part_mix.h"

extern "C" {
#include "amy/amy.h"
#include "amy/sequencer.h"
#include "amy/transfer.h"   /* wave_parse_header / wave_read_pcm_frames_s16 */

/* patches.c: GM drum note → {wave/PCM preset, base note} (no public header) */
extern "C" bool setup_drum_event(amy_event *e, uint8_t note);
}

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <esp_timer.h>

/* ── ES8388 register definitions (from datasheet + ML_SynthTools) ── */
#define ES8388_CONTROL1        0x00
#define ES8388_CONTROL2        0x01
#define ES8388_CHIPPOWER       0x02
#define ES8388_ADCPOWER        0x03
#define ES8388_DACPOWER        0x04
#define ES8388_CHIPLOPOW1      0x05
#define ES8388_CHIPLOPOW2      0x06
#define ES8388_ANAVOLMANAG     0x07
#define ES8388_MASTERMODE      0x08
#define ES8388_DACCONTROL1     0x17
#define ES8388_DACCONTROL2     0x18
#define ES8388_DACCONTROL3     0x19
#define ES8388_DACCONTROL4     0x1a
#define ES8388_DACCONTROL5     0x1b
#define ES8388_DACCONTROL6     0x1c
#define ES8388_DACCONTROL7     0x1d
#define ES8388_DACCONTROL16    0x26
#define ES8388_DACCONTROL17    0x27
#define ES8388_DACCONTROL20    0x2a
#define ES8388_DACCONTROL21    0x2b
#define ES8388_DACCONTROL22    0x2c
#define ES8388_DACCONTROL23    0x2d
#define ES8388_DACCONTROL24    0x2e
#define ES8388_DACCONTROL25    0x2f
#define ES8388_DACCONTROL26    0x30
#define ES8388_DACCONTROL27    0x31

#include <driver/i2s_std.h>

static esp_err_t es8388_write_reg(uint8_t reg, uint8_t val)
{
    return es8388_write_register(reg, val);
}

static esp_err_t es8388_read_reg(uint8_t reg, uint8_t *val)
{
    return es8388_read_register(reg, val);
}

/* ── ES8388 I2C initialisation (verified Arduino synth sequence) ── */
void es8388_init_i2c(void)
{
    ESP_ERROR_CHECK(es8388_init());

    /* ── Chip reset ── */
    es8388_write_reg(ES8388_CONTROL1, 0x80);
    vTaskDelay(pdMS_TO_TICKS(10));
    es8388_write_reg(ES8388_CONTROL1, 0x06);
    es8388_write_reg(ES8388_CONTROL2, 0x50);

    /* Verify chip responds */
    uint8_t id1 = 0, id2 = 0;
    es8388_read_reg(ES8388_CONTROL1, &id1);
    es8388_read_reg(ES8388_CONTROL2, &id2);
    printf("[ES8388] Reset: CONTROL1=0x%02x CONTROL2=0x%02x %s\n",
           id1, id2, (id1==0x06 && id2==0x50) ? "OK" : "FAIL!");

    /*
     * Verified register sequence from ES8388_Setup()
     * (esp32_s3_test_es8388_fuck_me / Arduino synth — known working)
     */

    /* ── Configure while the digital core, DACs, and outputs are off ── */
    es8388_write_reg(ES8388_DACCONTROL3, 0x26);  /* mute + fastest soft ramp */
    es8388_write_reg(ES8388_DACCONTROL4, 0xC0);  /* left DAC -96 dB */
    es8388_write_reg(ES8388_DACCONTROL5, 0xC0);  /* right DAC -96 dB */
    es8388_write_reg(ES8388_DACPOWER, 0xC0);     /* DACs off, outputs disabled */
    es8388_write_reg(ES8388_ADCPOWER, 0xFF);     /* ADC path fully off */
    es8388_write_reg(ES8388_CHIPPOWER, 0xFF);
    vTaskDelay(pdMS_TO_TICKS(10));

    /* ── Slave mode and full-performance analog bias ── */
    es8388_write_reg(ES8388_MASTERMODE, 0x00);
    es8388_write_reg(ES8388_CHIPLOPOW1, 0x00);
    es8388_write_reg(ES8388_CHIPLOPOW2, 0x00);
    es8388_write_reg(ES8388_ANAVOLMANAG, 0x7C);
    es8388_write_reg(ES8388_CONTROL1, 0x35);
    es8388_write_reg(ES8388_CONTROL2, 0x40);
    vTaskDelay(pdMS_TO_TICKS(100));

    /* ── I2S format: 16-bit Philips ── */
    es8388_write_reg(ES8388_DACCONTROL1, 0x18);   /* 16-bit I2S */

    /* ── DAC single speed ── */
    es8388_write_reg(ES8388_DACCONTROL2, 0x02);

    /* ── Mixer: DAC → outputs ── */
    es8388_write_reg(ES8388_DACCONTROL16, 0x00);   /* LMIXSEL=LIN1, RMIXSEL=RIN1 */
    es8388_write_reg(ES8388_DACCONTROL17, 0x90);   /* LD2LO=1, LI2LO=0 */
    es8388_write_reg(ES8388_DACCONTROL20, 0x90);   /* RD2RO=1, RI2RO=0 */

    /* ═══════════════════════════════════════════════════════════════════
     *  SPEAKER PROTECTION CEILING — READ BEFORE CHANGING DACCONTROL26/27
     * ═══════════════════════════════════════════════════════════════════
     *  OUT2 (LOUT2/ROUT2) is the LAST gain stage before the power amplifier
     *  and therefore the only sane place to limit loudness:
     *
     *      DAC → OUT2 → 330R → 1uF → 30k → NS4150C (class-D, BTL, 5V)
     *          → PA_OUTL±/PA_OUTR± → 8 ohm, 1 W speaker
     *
     *  ES8388 OUT2 gain table (1 dB per step):  0x00 = -30 dB,
     *  0x1E = 0 dB, 0x21 = +3 dB.
     *
     *  *** DO NOT EXCEED 0x13 (-11 dB) WITH THE 8 Ω / 1 W SPEAKER. ***
     *  0x13 = -11 dB is the value validated on hardware as the loudest safe
     *  setting.  Every +1 dB step drives 26 % more power into the voice
     *  coil; 0x1E (0 dB, the codec's nominal unity gain) is 11 dB more, i.e.
     *  ~12x the power — the speaker overheats and the voice coil/former can
     *  be destroyed.  The amp also starts clipping at ~0x14, turning the
     *  signal into a rail-limited square that heats the coil far more than a
     *  clean sine of the same level (a 1 W driver is >99 % heater).
     *
     *  If louder output is genuinely needed, fit a speaker with a higher
     *  power rating FIRST and only then raise this value (the ~1 W ceiling
     *  is a property of the driver, not of the codec).  The earlier default
     *  (0x21, +3 dB) was ~15 dB past the amplifier's clipping point and made
     *  the speaker overheat in normal use — that is why this ceiling exists.
     *
     *  Prefer this analogue stage over DACCONTROL4/5 (digital volume): the
     *  digital path then still runs at full scale and keeps the codec's SNR.
     *  A test tool must not raise it silently either — see
     *  raw_pwr_test.c, which warns above this value.
     * ═══════════════════════════════════════════════════════════════════ */
    es8388_write_reg(ES8388_DACCONTROL24, 0x21);   /* LOUT1: 0 dB (headphones) */
    es8388_write_reg(ES8388_DACCONTROL25, 0x21);   /* ROUT1: 0 dB (headphones) */
    es8388_write_reg(ES8388_DACCONTROL26, 0x13);   /* LOUT2: -11 dB  ← CEILING */
    es8388_write_reg(ES8388_DACCONTROL27, 0x13);   /* ROUT2: -11 dB  ← CEILING */

    /* ── Datasheet-default click-free DAC power transitions ── */
    es8388_write_reg(ES8388_DACCONTROL6, 0x08);

    /* ── Share the physical LRCK pin; keep DAC DC offset disabled.
     * VROI = 1.5k (0x00) for the full-strength output reference:
     * 40k (0x10) starves the OUT1 headphone driver under load. ── */
    es8388_write_reg(ES8388_DACCONTROL22, 0x00);
    es8388_write_reg(ES8388_DACCONTROL21, 0x80);
    es8388_write_reg(ES8388_DACCONTROL23, 0x10);

    /* ── Normal 3.5 V DAC output swing ── */
    es8388_write_reg(ES8388_DACCONTROL7, 0x00);

    /* ── Start references/core, but leave DACs and outputs off until I2S runs ── */
    es8388_write_reg(ES8388_CHIPPOWER, 0xAA);
    vTaskDelay(pdMS_TO_TICKS(100));

    const struct {
        uint8_t reg;
        uint8_t expected;
    } checks[] = {
        { ES8388_CONTROL1, 0x35 }, { ES8388_CONTROL2, 0x40 },
        { ES8388_CHIPPOWER, 0xAA }, { ES8388_ADCPOWER, 0xFF },
        { ES8388_CHIPLOPOW1, 0x00 }, { ES8388_CHIPLOPOW2, 0x00 },
        { ES8388_ANAVOLMANAG, 0x7C },
        { ES8388_DACPOWER, 0xC0 }, { ES8388_DACCONTROL1, 0x18 },
        { ES8388_DACCONTROL2, 0x02 }, { ES8388_DACCONTROL3, 0x26 },
        { ES8388_DACCONTROL6, 0x08 }, { ES8388_DACCONTROL7, 0x00 },
        { ES8388_DACCONTROL21, 0x80 },
        { ES8388_DACCONTROL22, 0x00 }, { ES8388_DACCONTROL23, 0x10 },
        { ES8388_DACCONTROL24, 0x21 },
        { ES8388_DACCONTROL25, 0x21 }, { ES8388_DACCONTROL26, 0x13 },
        { ES8388_DACCONTROL27, 0x13 },
    };
    bool verified = true;
    for (const auto &check : checks) {
        uint8_t actual = 0;
        if (es8388_read_reg(check.reg, &actual) != ESP_OK ||
            actual != check.expected) {
            printf("[ES8388] reg 0x%02x: got 0x%02x expected 0x%02x\n",
                   check.reg, actual, check.expected);
            verified = false;
        }
    }

    printf("[ES8388] Init %s\n", verified ? "verified" : "FAILED");
}

static void es8388_start_outputs_muted(void)
{
    /* MCLK/BCLK/LRCK and signed-zero DMA are already running here. */
    ESP_ERROR_CHECK(es8388_write_reg(ES8388_DACCONTROL3, 0x26));
    ESP_ERROR_CHECK(es8388_write_reg(ES8388_DACCONTROL4, 0xC0));
    ESP_ERROR_CHECK(es8388_write_reg(ES8388_DACCONTROL5, 0xC0));
    vTaskDelay(pdMS_TO_TICKS(20));

    /* Start DAC channels first, then connect the settled analog outputs. */
    ESP_ERROR_CHECK(es8388_write_reg(ES8388_DACPOWER, 0x00));
    vTaskDelay(pdMS_TO_TICKS(20));
    ESP_ERROR_CHECK(es8388_write_reg(ES8388_DACPOWER, 0x3C));
    vTaskDelay(pdMS_TO_TICKS(100));
}

/* ── Sound FX ID → AMY patch mapping ──────────── */
/*
 * 258 stock AMY patches (0-257) mapped by range:
 *   0-127: Juno-6 (synth 1, 6 voices — 5 oscs/voice = 30 oscs total)
 * 128-255: DX7 FM (synth 2, 4 voices)
 *     256: dpwe piano (synth 0, interpolated partials, 4 voices)
 *     257: amyboard default (synth 0, 4 voices)
 */
/* NUM_PATCHES comes from md7_protocol.h — Board A hard-codes the same bank
 * size, so the two must never diverge. */

/* Short display names for UART status/debug */
static const char *s_patch_name(uint16_t fx_id) {
    if (fx_id >= NUM_PATCHES) return "?";
    /* Names are embedded in patches.h — Board A has the full list.
     * Board C just returns a category shorthand. */
    if (fx_id < 128)      return "Juno";
    if (fx_id < 256)      return "DX7";
    if (fx_id == 256)     return "Piano";
    return "Default";
}

static uint8_t s_active_synth = 1;  /* AMY synth number (MIDI ch 1) */
static uint16_t s_last_fx = 1;      /* last set_sound_fx id (for ALL_NOTES_OFF reload) */

/* Filter-modulation LFO rate — the 200 Hz sweep lives in flt_service(). */
#define FILTER_LFO_HZ   5.5f

#define DJ_DECK_COUNT    2
#define DJ_DECK_OSC_BASE 110

/* ── SD sampler mode: file-backed WAV played by the keyboard ──
 * Voices sit just above the DJ decks (110/111) and stay below the
 * chorus mod sources (AMY_OSCS + 0..3) — never beyond AMY_OSCS +
 * AMY_NUM_BUSES - 1. */
#define SAMPLER_OSC_BASE 112
#define SAMPLER_VOICES   4
#define SAMPLER_KEYS     13   /* C4..B4 + C-HIGH */
static bool    s_sampler_on   = false;
static uint8_t s_sampler_bank = 0;
static bool    s_sampler_keytrack = false;   /* freeplay: keys track from C4 */
static uint8_t s_sampler_note[SAMPLER_VOICES] = {0};  /* note per voice, 0 = free */
static uint8_t s_sampler_key_bank[SAMPLER_KEYS];      /* 0xFF = default bank */
static uint16_t s_sampler_key_slot[SAMPLER_KEYS];     /* FX slot per key (trim), 0xFFFF = none */
/* Trigger time per voice.  AMY's osc status is written by the audio task
 * a block later, so a note-on processed NOW still sees the previous
 * note's status — for a grace window after a trigger the bridge treats
 * the voice as busy even if the status reads OFF.  Without this, three
 * keys pressed together all allocated voice 0 (status still stale-OFF)
 * and only the last one sounded. */
static int64_t s_sampler_start_us[SAMPLER_VOICES] = {0};
#define SAMPLER_TRIGGER_GRACE_US 100000   /* 100 ms */
/* Sequencer-track ownership of each sampler voice (0xFF = legacy kit). */
static uint8_t s_sampler_trk[SAMPLER_VOICES];
static uint8_t s_sampler_key[SAMPLER_VOICES];

/* ── Drum Looper per-voice mixer state (see amy_bridge_looper_*) ── */
#define LOOPER_VOICE_SYNTH_BASE 20
#define LOOPER_VOICE_COUNT      7

static float s_loop_pan[LOOPER_VOICE_COUNT];   /* 0..1 */
static int8_t s_loop_semi[LOOPER_VOICE_COUNT];  /* semitones */
static bool  s_loop_fx_ready = false;
static bool  s_loop_active   = false;          /* looper page owns track 3 */


/* ── Sequencer track channels (4-track sequencer) ──
 * NOTES tracks own synths 4..7 (above the melodic trio + patch sampler,
 * clear of the sampler voices at 112).  Voices stay at 3 per track so
 * four Juno/DX7 tracks fit the 120-osc budget with drums + kit. */
#define SEQ_TRK_VOICES 3
static const uint8_t s_seq_trk_synth[SEQ_TRK_COUNT] = { 4, 5, 6, 7 };
/* Bend guard — every sequencer note -----------------------------------------
 * amy_global.pitch_bend (parked by another page's CMD_SET_OCTAVE, or the
 * vibrato timer) is multiplied into every osc whose logfreq_coefs[COEF_BEND]
 * is non-zero, and reset_osc_params() hands each newly built voice a
 * coefficient of 1.0.  The tracks have no bend of their own (their pitch
 * lives in the pattern, applied on Board A), so a parked bend would only
 * transpose them away from the patch the row shows.
 *
 * Only an osc-targeted event can write a voice's coefficient (a synth-level
 * coef event reaches just the synth's root osc) and voice oscs are allocated
 * while the note is rendered, so the coefficient is zeroed a few ms after the
 * note is queued.  The same pass prints the armed one-shot readout used to
 * verify the guard: voices found, voices still following the bend (must be
 * 0 once the zeroing deltas have landed) and the bend that is armed. */
#define SEQ_TRK_GUARD_TICKS 25          /* ~100 ms budget per note */
static uint8_t s_seq_trk_probe[SEQ_TRK_COUNT];       /* 1 = armed, 2 = measuring */
static uint8_t s_seq_trk_probe_note[SEQ_TRK_COUNT];
static uint8_t s_seq_trk_guard[SEQ_TRK_COUNT];       /* ticks left to watch */
static uint8_t s_seq_trk_guard_note[SEQ_TRK_COUNT];
static bool    s_seq_trk_guard_said[SEQ_TRK_COUNT];  /* "zeroed N oscs" printed */
static esp_timer_handle_t s_seq_trk_guard_timer;

static void seq_trk_guard_cb(void *arg)
{
    (void)arg;
    bool pending = false;
    for (uint8_t track = 0; track < SEQ_TRK_COUNT; track++) {
        bool measuring = (s_seq_trk_probe[track] == 2);
        if (!measuring && s_seq_trk_guard[track] == 0) continue;

        float note = (float)(measuring ? s_seq_trk_probe_note[track]
                                       : s_seq_trk_guard_note[track]);
        int following = 0, voices = 0, zeroed = 0, shown = 0;
        for (int i = 0; i < AMY_OSCS; i++) {
            if (!synth[i] || synth[i]->bus != track) continue;
            /* Written so idle oscs (midi_note = NaN) are skipped: a NaN
             * would otherwise pass a "> tolerance" test.  Voices of other
             * pages share the bus, hence the note match. */
            if (!(fabsf(synth[i]->midi_note - note) <= 0.01f)) continue;
            voices++;
            if (synth[i]->logfreq_coefs[COEF_BEND] != 0.0f) {
                following++;
                /* Same vehicle the sampler uses for its own immunity. */
                amy_event z = amy_default_event();
                z.osc = (uint16_t)i;
                z.freq_coefs[COEF_BEND] = 0.0f;
                amy_add_event(&z);
                zeroed++;
            }
            if (measuring && shown < 2) {
                printf("[SEQ_TRK] T%u osc%u midi=%.0f bend_coef=%.2f\n",
                       (unsigned)track, (unsigned)i,
                       (double)synth[i]->midi_note,
                       (double)synth[i]->logfreq_coefs[COEF_BEND]);
                shown++;
            }
        }

        /* Only reported for the armed readout: the guard acts on every note,
         * so logging it unconditionally would flood the console during
         * playback. */
        if (zeroed > 0 && measuring && !s_seq_trk_guard_said[track]) {
            s_seq_trk_guard_said[track] = true;
            printf("[SEQ_TRK] T%u bend guard: zeroed %d osc(s) of note %u\n",
                   (unsigned)track, zeroed, (unsigned)note);
        }

        if (voices > 0 && following == 0) {     /* clean: nothing exposed */
            if (measuring) {
                printf("[SEQ_TRK] T%u note=%u synth=%u patch=%d bus=%u "
                       "voices=%d oscs_on_global_bend=0 global_bend=%+.1f\n",
                       (unsigned)track, (unsigned)s_seq_trk_probe_note[track],
                       (unsigned)s_seq_trk_synth[track],
                       instrument_get_patch_number(s_seq_trk_synth[track]),
                       (unsigned)track, voices, (double)amy_global.pitch_bend);
                s_seq_trk_probe[track] = 0;
            }
            s_seq_trk_guard[track] = 0;
            s_seq_trk_guard_said[track] = false;
            continue;
        }
        if (s_seq_trk_guard[track]) s_seq_trk_guard[track]--;
        if (s_seq_trk_guard[track] == 0 && measuring) s_seq_trk_probe[track] = 0;
        pending = true;
    }
    if (!pending && s_seq_trk_guard_timer) esp_timer_stop(s_seq_trk_guard_timer);
}

/* Arm the guard (and optionally the readout) for a track's next note. */
static void seq_trk_guard_arm(uint8_t track, uint8_t note, bool measure)
{
    if (track >= SEQ_TRK_COUNT) return;
    s_seq_trk_guard[track]      = SEQ_TRK_GUARD_TICKS;
    s_seq_trk_guard_note[track] = note;
    s_seq_trk_guard_said[track] = false;
    if (measure) {
        s_seq_trk_probe[track]      = 2;
        s_seq_trk_probe_note[track] = note;
    }
    if (s_seq_trk_guard_timer == NULL) {
        esp_timer_create_args_t args = { 0 };
        args.callback = seq_trk_guard_cb;
        args.name = "trkguard";
        esp_timer_create(&args, &s_seq_trk_guard_timer);
    }
    esp_timer_stop(s_seq_trk_guard_timer);
    esp_timer_start_periodic(s_seq_trk_guard_timer, 4 * 1000);
}


typedef struct {
    uint8_t  kind;   /* SEQ_KIT_*                                */
    uint16_t val;    /* user WAV slot (258..359) or GM drum note */
    uint8_t  bank;   /* loaded WAV bank (SEQ_KIT_WAV)            */
} seq_trk_kit_t;

static uint8_t  s_seq_trk_type[SEQ_TRK_COUNT];    /* SEQ_TRACK_*      */
static uint8_t  s_seq_trk_adsr[SEQ_TRK_COUNT][4]; /* A, D, S, R       */
static bool     s_seq_trk_adsr_on[SEQ_TRK_COUNT];
static int16_t  s_seq_trk_flt_val[SEQ_TRK_COUNT]; /* 0..127, -1 = unset */
static int8_t   s_seq_trk_flt_hp[SEQ_TRK_COUNT];  /* 1 = HPF, 0 = LPF24 */
static int16_t  s_seq_trk_pan[SEQ_TRK_COUNT];     /* 0..127, -1 = unset */
static uint8_t  s_seq_trk_vol[SEQ_TRK_COUNT] = { 127, 127, 127, 127 };
static seq_trk_kit_t s_seq_trk_kit[SEQ_TRK_COUNT][SEQ_TRK_KEYS];

/* Is voice i busy?  note==0 = free; AUDIBLE = busy; a very recent
 * trigger (status still stale) also counts as busy. */
static bool sampler_voice_busy(uint8_t i, int64_t now)
{
    if (s_sampler_note[i] == 0) return false;
    if (synth[SAMPLER_OSC_BASE + i] == NULL) return false;
    if (synth[SAMPLER_OSC_BASE + i]->status == SYNTH_AUDIBLE) return true;
    return (now - s_sampler_start_us[i]) < SAMPLER_TRIGGER_GRACE_US;
}

static bool s_dj_loaded[DJ_DECK_COUNT];
static bool s_dj_playing[DJ_DECK_COUNT];
/* A deck frozen because the platter passed through zero speed while being
 * scratched (rate 0) may resume on the next non-zero rate.  A deck stopped by
 * an explicit transport command may not. */
static bool s_dj_rate_parked[DJ_DECK_COUNT];
static uint8_t s_dj_crossfader = 50;
static uint8_t s_dj_master = 80;
/* Last rate sent per deck, 1000 = 33 1/3 RPM native speed. */
static int16_t s_dj_rate_permille[DJ_DECK_COUNT];   /* magnitude only      */
/* Play-out direction of the streamed deck: +1 forward, -1 reverse.  Kept
 * apart from s_dj_rate_permille (which is a speed) because the position
 * servo has to behave differently for the two. */
static int8_t  s_dj_direction[DJ_DECK_COUNT] = { 1, 1 };
static int64_t s_dj_last_retrigger_us[DJ_DECK_COUNT];
/* When the deck was (re)started.  A rate command that arrives while the
 * start's deltas are still queued sees status != SYNTH_AUDIBLE for a few ms;
 * without this it would "re-trigger" and run the whole reset+prime again. */
static int64_t s_dj_start_us[DJ_DECK_COUNT];
#define DJ_START_SETTLE_US 120000
/* Servo position trim (permille added to the commanded rate) and the time it
 * was last updated.  Small errors are corrected by a smooth playback-rate
 * offset; errors too large to close that way (a fast scratch past the rate
 * clamp, or platter travel while parked) are re-aligned directly while the
 * deck is silent or at a direction turnaround, so the file position never
 * drifts permanently away from the disc. */
static int32_t s_dj_trim_permille[DJ_DECK_COUNT];
static int64_t s_dj_last_trim_us[DJ_DECK_COUNT];
static int64_t s_dj_last_seek_us[DJ_DECK_COUNT];
static int64_t s_dj_last_dir_flip_us[DJ_DECK_COUNT];
/* MP3 only: after the platter hits the decoder-limited rate clamp, keep the
 * position servo suspended briefly even if the velocity estimate dips below
 * the clamp.  Otherwise one sub-cap sample yanks the play head to the whole
 * accumulated disc travel, cancels the MP3 prefetch and drops to silence on
 * every scratch stroke. */
static int64_t s_dj_fast_until_us[DJ_DECK_COUNT];
#define DJ_MP3_FAST_HOLD_US 300000
#define DJ_POS_TRIM_GAIN            0.05f  /* permille per frame of error */
#define DJ_POS_TRIM_MAX_PERMILLE    100
#define DJ_POS_TRIM_INTERVAL_US     25000
/* Errors at least this large (per second of sample rate, i.e. 20 ms of audio)
 * are jumped rather than trimmed: a 3 % rate trim would take seconds to close
 * them and the listener hears the record drift away from the platter. */
#define DJ_POS_SEEK_DIVISOR         50U
#define DJ_POS_SEEK_MIN_FRAMES      512U
#define DJ_POS_SEEK_INTERVAL_US     120000
/* After the platter stops reversing, let the direction stay stable this long
 * before an un-buffered (SD) position seek is allowed while audible. */
#define DJ_POS_SEEK_CALM_US         250000
/* Park/resume alignment skips sub-block errors so a platter held against the
 * motor's tiny position jitter does not seek every time it bounces through
 * the zero-rate dwell. 24 frames is 0.5 ms — well below audible cue error. */
#define DJ_CUE_ALIGN_MIN_FRAMES     24U
/* A direction flip reverses the active RAM window in place (no SD read);
 * ignore a sign change until
 * the platter is really moving that way (10 deg/s at 33 1/3 rpm), so the
 * velocity estimate's small negative excursion while the platter settles
 * after a pause cannot flip the stream into reverse.  While the platter is
 * coasting down from a pause the estimate swings harder (a stop transient
 * measured -50 permille a quarter second after the stop, when the disc still
 * turns at ~1x), so that window needs a bigger threshold (40 deg/s). */
#define DJ_DIRECTION_ENGAGE_PERMILLE 50
#define DJ_DIRECTION_ENGAGE_COASTING_PERMILLE 200
/* Set when the deck was resumed from parked by a coasting-down rate report
 * (pause) rather than a transport start; cleared on stop/park. */
static bool s_dj_coasting[DJ_DECK_COUNT];
/* Platter travel since the deck started, and the frame that travel maps to.
 * Kept in whole centidegrees as a signed running total so a nudge out and
 * back returns to the exact same file frame instead of accumulating rounding
 * error, and preserved across stop/resume and direction changes. */
static int64_t s_dj_disc_cdeg[DJ_DECK_COUNT];
static uint32_t s_dj_disc_anchor_frame[DJ_DECK_COUNT];
/* Latched at the first position report after transport, not at transport. */
static bool s_dj_disc_anchor_pending[DJ_DECK_COUNT];
/* Set when a platter stop parked the deck: once the 30 ms output gate has
 * faded to zero the read head can be moved to the held cue silently. */
static bool s_dj_stop_align_pending[DJ_DECK_COUNT];
/* Playback speed ceiling.  A hard flick of a 33 1/3 disc passes 2.5x easily,
 * and past the clamp the position servo is suspended (below), so the audio
 * stops tracking the platter.  3x was measured to keep the stream fed; 4x also
 * tracked but the PCM player has no anti-alias filter, so it sounded audibly
 * grittier near the ceiling. */
#define DJ_RATE_MAX_PERMILLE 3000
/* Transport edges use pcm_osc_gate_open() (30 ms per-sample linear ramp in
 * render_pcm, keyed to the deck oscillator).  The old AMY eg0 fade event was
 * evaluated against note-on time, so a mid-note stop hit its sustain value on
 * the very next block and collapsed into one 5.3 ms ramp — a DC pop when the
 * disc was held still. */
/* Reverse is capped lower on purpose.  Forward playback reads forward in small
 * blocks, but reverse consumes a whole read-ahead chunk (PCM_REVERSE_CHUNK_FRAMES)
 * per pass and must block for a backward seek+read to refill it — at 4x those
 * refills come faster than the I2S ring can absorb them and the DAC starves
 * (measured 154 blocks/s vs the 187.5 ideal, i.e. constant crackle), so reverse
 * stays at 2.5x while forward runs at 3x. */
#define DJ_REVERSE_MAX_PERMILLE 2500
/* MP3 decoding on core 1 cannot sustain the WAV scratch ceiling: at 256 kbps
 * stereo with concurrent AMY fill and USB host tasks, ~2x is the practical
 * ceiling.  Beyond it the prefetch window empties and the servo's repeated
 * seeks keep canceling the decode, which went completely silent.  Cap MP3
 * platter speed lower and suspend the position servo at that cap, so a hard
 * spin plays at the fastest sustainable rate instead of dropping out. */
#define DJ_MP3_RATE_MAX_PERMILLE 1800
static int16_t dj_rate_limit_for_deck(uint8_t deck, int8_t direction)
{
    int16_t limit = (direction < 0) ? DJ_REVERSE_MAX_PERMILLE
                                    : DJ_RATE_MAX_PERMILLE;
    const uint16_t preset = sd_card_get_wav_preset(deck);
    if (pcm_file_is_mp3(preset) && limit > DJ_MP3_RATE_MAX_PERMILLE) {
        limit = DJ_MP3_RATE_MAX_PERMILLE;
    }
    return limit;
}
/* Restarting a silent deck used to share that 200 ms gate, which put up to a
 * fifth of a second between a nudge and the audio coming back — the "big
 * delay" felt when scratching.  The gate existed because a deck that keeps
 * falling silent would otherwise restart on every rate report and click; the
 * platter policy now holds the transport up through a zero crossing
 * (DJ_STOP_DWELL_US), so that failure mode is gone and this can track the
 * platter again. */
#define DJ_DECK_RETRIGGER_MIN_US     40000

/* ── Platter-follow policy (fed by CMD_DJ_SHAFT) ─────────────────────
 * Board A relays Board B's raw platter angle + observer rate every ~2 ms
 * while the platter is in control of the deck; everything between "how fast
 * the disc turns" and "what the deck plays" lives here: velocity blend,
 * deg/s → permille, the stop dwell/crawl, and the disc travel handed to the
 * position servo.  (It used to be split across Board A's relay and this
 * board's rate/position handlers, which is where the double hysteresis,
 * crawl hack and coastal direction flips came from.) */
#define DJ_NOMINAL_DEG_S        200.0f   /* 33 1/3 RPM = rate 1000             */
#define DJ_RATE_ZERO_DEG_S      5.0f     /* below this the disc is "stopped"   */
#define DJ_STOP_DWELL_US        180000   /* ...until it has been still this long */
#define DJ_SHAFT_STALE_GAP_US   50000    /* gap whose travel must not be served */
#define DJ_SHAFT_MAX_STEP_DEG   45.0f    /* larger = discontinuity, re-seed     */
#define DJ_SHAFT_VEL_TAU_S      0.004f   /* B's observer rate is already clean  */
#define DJ_RATE_MIN_DELTA_PM    3        /* send rate only on a ≥3‰ change      */
static float   s_dj_shaft_angle[DJ_DECK_COUNT];    /* last absolute angle (deg) */
static float   s_dj_shaft_vel[DJ_DECK_COUNT];      /* blended platter speed      */
static int64_t s_dj_shaft_us[DJ_DECK_COUNT];       /* time of the last frame     */
static int64_t s_dj_shaft_motion_us[DJ_DECK_COUNT];/* last time |v| reached 5°/s */
static int     s_dj_shaft_sign[DJ_DECK_COUNT] = { 1, 1 };
static int16_t s_dj_shaft_rate_pm[DJ_DECK_COUNT];  /* last rate the policy sent  */

/* ── Temporary DJ diagnostics (remove once speed/origination is settled) ──
 * Prints once a second, per deck, what the engine is actually doing:
 *   rate  = permille last applied (1000 = 33 1/3 RPM nominal)
 *   lf/x  = live logfreq in the engine and its playback ratio
 *   cdeg/s= platter travel rate as reported by Board A (20000 = 33 1/3)
 *   frames/s vs sr = measured audio advance against the file's own rate
 *   seeks = position-servo corrections in the last second
 *   err   = expected - current frame, exp/cur in raw frames
 *   sd    = measured file-read throughput (KB/s) and read call count */
static int64_t  s_dj_dbg_last_us[DJ_DECK_COUNT];
static float    s_dj_dbg_cdeg[DJ_DECK_COUNT];
static uint32_t s_dj_dbg_frames[DJ_DECK_COUNT];
static uint32_t s_dj_dbg_seeks[DJ_DECK_COUNT];
static uint64_t s_dj_dbg_rd_bytes[DJ_DECK_COUNT];
static int64_t  s_dj_dbg_rd_us[DJ_DECK_COUNT];
static uint32_t s_dj_dbg_rd_calls[DJ_DECK_COUNT];

static void dj_debug_log(uint8_t deck, int64_t now_us, int32_t delta_cdeg,
                         int64_t expected, uint32_t current, uint32_t sample_rate)
{
    if (s_dj_dbg_last_us[deck] == 0) {
        s_dj_dbg_last_us[deck] = now_us;
        s_dj_dbg_frames[deck] = current;
        pcm_file_read_stats(&s_dj_dbg_rd_bytes[deck],
                            &s_dj_dbg_rd_us[deck],
                            &s_dj_dbg_rd_calls[deck]);
        return;
    }
    s_dj_dbg_cdeg[deck] += (float)delta_cdeg;
    int64_t dt = now_us - s_dj_dbg_last_us[deck];
    if (dt < 1000000) return;
    uint16_t osc = DJ_DECK_OSC_BASE + deck;
    float lf = (msynth != NULL && msynth[osc] != NULL) ? msynth[osc]->logfreq : 0.0f;
    long cdeg_s = (long)(s_dj_dbg_cdeg[deck] * 1000000.0f / (float)dt);
    long frames_s = (long)(((int64_t)current - (int64_t)s_dj_dbg_frames[deck]) * 1000000LL / dt);
    /* Blocks actually pushed per second; the ideal is 48000/AMY_BLOCK_SIZE
     * = 187.5.  Any shortfall is DAC starvation time (DMA underrun). */
    static uint32_t s_dj_dbg_blk_last;
    static int64_t  s_dj_dbg_refill_max;
    uint32_t blk_now = amy_bridge_i2s_block_count();
    uint32_t blk_delta = blk_now - s_dj_dbg_blk_last;
    s_dj_dbg_blk_last = blk_now;
    int64_t refill_now = pcm_reverse_refill_max_us();
    if (refill_now > s_dj_dbg_refill_max) s_dj_dbg_refill_max = refill_now;
    uint64_t rd_bytes = 0;
    int64_t rd_us = 0;
    uint32_t rd_calls = 0;
    pcm_file_read_stats(&rd_bytes, &rd_us, &rd_calls);
    const uint64_t db = rd_bytes - s_dj_dbg_rd_bytes[deck];
    const int64_t dus = rd_us - s_dj_dbg_rd_us[deck];
    const uint32_t dc = rd_calls - s_dj_dbg_rd_calls[deck];
    const uint32_t rd_kbps = dus > 0
        ? (uint32_t)((db * 1000000ULL) / (uint64_t)dus / 1024ULL) : 0;
    s_dj_dbg_rd_bytes[deck] = rd_bytes;
    s_dj_dbg_rd_us[deck] = rd_us;
    s_dj_dbg_rd_calls[deck] = rd_calls;
    printf("[DJDBG] d%u rate=%d lf=%+.4f x=%.4f cdeg/s=%ld frames/s=%ld/%u seeks=%u exp=%ld cur=%lu err=%ld st=%d iw=%lu blk=%lu (+%lu) dt=%lldms rmax=%lldms sd=%uKB/s/%u\n",
           deck, (int)s_dj_rate_permille[deck], (double)lf, (double)exp2f(lf),
           cdeg_s, frames_s, (unsigned)sample_rate, (unsigned)s_dj_dbg_seeks[deck],
           (long)expected, (unsigned long)current, (long)(expected - (int64_t)current),
           (synth != NULL && synth[osc] != NULL) ? (int)synth[osc]->status : -1,
           (unsigned long)amy_bridge_i2s_write_errors(),
           (unsigned long)blk_now, (unsigned long)blk_delta,
           (long long)(dt / 1000),
           (long long)(s_dj_dbg_refill_max / 1000),
           (unsigned)rd_kbps, (unsigned)dc);
    s_dj_dbg_cdeg[deck] = 0.0f;
    s_dj_dbg_frames[deck] = current;
    s_dj_dbg_seeks[deck] = 0;
    s_dj_dbg_last_us[deck] = now_us;
}

static float dj_deck_gain(uint8_t deck)
{
    float position = (float)s_dj_crossfader / 100.0f;
    float cross_gain = deck == 0 ? cosf(position * 1.57079632679f)
                                 : sinf(position * 1.57079632679f);
    return cross_gain * ((float)s_dj_master / 100.0f);
}

static void dj_apply_deck_gain(uint8_t deck)
{
    amy_event event = amy_default_event();
    event.osc = DJ_DECK_OSC_BASE + deck;
    event.amp_coefs[COEF_CONST] = dj_deck_gain(deck);
    amy_add_event(&event);
}

static void dj_configure_deck_event(amy_event *event, uint8_t deck)
{
    event->osc = DJ_DECK_OSC_BASE + deck;
    event->wave = PCM_MIX;
    event->preset = sd_card_get_wav_preset(deck);
    event->amp_coefs[COEF_CONST] = dj_deck_gain(deck);
    event->freq_coefs[COEF_NOTE] = 0.0f;
    event->freq_coefs[COEF_BEND] = 0.0f;
    event->pan_coefs[COEF_CONST] = 0.5f;
}

/* The deck renders on its own AMY bus, away from bus 0 where every other
 * page's patch lives.  A patch carries bus-wide FX (EQ, chorus, reverb,
 * echo), so sharing the bus let a Free Play FX change re-voice a WAV the
 * Turntable was streaming in the background.  Must be a separate event after
 * the preset load: loading a PCM preset resets the osc, which drops any bus
 * set in the same event (same reason the sampler routes its WAVs this way). */
static void dj_deck_route_bus(uint8_t deck)
{
    amy_event b = amy_default_event();
    b.osc = DJ_DECK_OSC_BASE + deck;
    b.bus = AMY_DJ_DECK_BUS;
    amy_add_event(&b);
}

static void dj_reset_deck(uint8_t deck)
{
    amy_event event = amy_default_event();
    event.reset_osc = DJ_DECK_OSC_BASE + deck;
    amy_add_event(&event);
    pcm_osc_gate_reset(DJ_DECK_OSC_BASE + deck);
    s_dj_playing[deck] = false;
    s_dj_rate_parked[deck] = false;
    s_dj_stop_align_pending[deck] = false;
    s_dj_rate_permille[deck] = 0;   /* rate must be re-applied on restart */
    s_dj_coasting[deck] = false;
    s_dj_fast_until_us[deck] = 0;
}

/* Defined next to dj_deck_is_audible(); used by the transport below. */
static void dj_deck_stop(uint8_t deck);
static bool dj_deck_is_audible(uint8_t deck);

/* ── Initialisation ───────────────────────────── */

/* Our own I2S TX handle — AMY renders, we write to I2S */
static i2s_chan_handle_t s_tx_handle = NULL;
static bool s_usb_output_active = false;

/* Factory speaker test: render to the local DAC even while USB streams. */
static bool s_diag_force_local = false;

/* Re-applies the synth buses' current gain.  Defined after the mixer-gain
 * helpers below; the diagnostic tone uses it to bypass a quiet user volume. */
static void amy_bridge_refresh_synth_buses(void);

/* Ring depth = Turntable scratch latency: a sample written now reaches the DAC
 * after (DESC_NUM - 1) x 256/48000 s, so each descriptor removed is 5.33 ms less
 * lag between the platter moving and the user hearing it.
 *
 * It is NOT free to reduce.  Reverse scrubbing does one blocking backward
 * seek+read per chunk (PCM_REVERSE_REFILL_FRAMES), and the DAC must keep playing
 * through that stall.  Measured on hardware with the DJDBG blk= counter (ideal
 * 187.5 blocks/s; any shortfall is DAC starvation = audible clicks), 14 s of
 * hard back-spin:
 *
 *      depth 12 (64 ms)  forward 187.5  reverse 187.5   clean (current)
 *      depth 10 (53 ms)  forward 187.6  reverse 187.2   clean
 *      depth  8 (43 ms)  forward 187.5  reverse 185.5   starves
 *      depth  6 (32 ms)                 reverse 184.4   starves worse
 *
 * The stall itself measures ~21 ms (DJDBG rmax=), so the margin over it is
 * narrower than it looks — seeks queued behind the refill add to it.  Halving
 * the chunk to shorten the stall made things WORSE (the per-read seek overhead
 * dominates and reads double in frequency).
 *
 * 12 rather than 10: with five piano voices loaded alongside the deck, a block
 * that falls back to its own SD read measured 43 ms — 81 % of the 10-descriptor
 * ring — and the DAC starved (measured 119-172 blocks/s).  The two extra
 * descriptors buy 11 ms of margin for that at 11 ms of extra platter-to-ear
 * latency. */
#define LOCAL_I2S_DMA_DESC_NUM 12

/* Engine output calibration: AMY scales each bus by 0.1 × volume[bus], so
 * this is the deck-wide full-scale gain (7.0 = 0.7 linear ≈ −3 dB vs
 * AMY's documented max of 10.0).  Calibration constant, NOT a user
 * volume — the per-mode nav volumes (codec DAC/OUT1, UAC) remain the
 * user-facing control.
 *
 * Every sequencer track owns one of the four buses (its instrument is
 * loaded with e.bus = track; WAV voices are routed on trigger), because AMY
 * has no per-synth volume: an event's volume[] only ever means a bus, which
 * is why one track's fader used to move all four.  The track fader is that
 * bus's mixer gain. */
/* Melodic bus.  A factory patch voice peaks around 0.18 of full scale at
 * 7.0, so four voices sit at ~0.72 and the fifth crosses AMY's 0.9 clipper
 * knee — which is exactly the "clips when 5 keys are pressed" report.  5.5
 * puts five voices at ~0.56 with room for the note's own attack overshoot. */
#define AMY_BUS_FULL_SCALE 5.5f

/* Deck bus.  One stream cannot multiply itself, so it keeps the original
 * calibration — the deck is the loudest single source and 7.0 was chosen for
 * it.  Five piano voices + a deck still exceeds full scale, but those only
 * overlap briefly and the clipper's knee handles it. */
#define AMY_BUS_DECK_SCALE 7.0f

static void set_usb_output_active(bool active)
{
    if (active == s_usb_output_active || !s_tx_handle) return;

    esp_err_t ret = active ? i2s_channel_disable(s_tx_handle)
                           : i2s_channel_enable(s_tx_handle);
    if (ret == ESP_OK) {
        s_usb_output_active = active;
        printf("[AMY_BRIDGE] Output: %s\n", active ? "USB only" : "local I2S");
    }
}

/* Render-timing hook, called by AMY's fill task once per block (api.c waits
 * for that task, so timing amy_update() here would only measure the handoff).
 * One block is AMY_BLOCK_SIZE/AMY_SAMPLE_RATE = 5.33 ms and that is a hard
 * ceiling: an overrun starves the I2S ring and the DAC crackles.  Report the
 * 1 s worst case only when it reaches 70 % of the budget. */
/* i2s_channel_write() calls that returned without blocking.  A healthy
 * stream blocks on nearly every write because the ring stays full, so a
 * sustained count means the producer is running the ring dry. */
static volatile uint32_t s_i2s_nowait;

/* Per-phase maxima of the same window: event deltas, dual-core render, mix,
 * and inside the render, our own half vs waiting for the other core. */
static volatile int64_t s_seg_max[3];
static volatile int64_t s_own_max, s_wait_max;

/* Loudest sample in the health-report window (updated by amy_bridge_update). */
static volatile uint32_t s_win_peak;

extern "C" void amy_bridge_render_core_wait(int64_t own_us, int64_t wait_us)
{
    if (own_us  > s_own_max)  s_own_max  = own_us;
    if (wait_us > s_wait_max) s_wait_max = wait_us;
}

extern "C" void amy_bridge_render_split(int64_t deltas_us, int64_t cores_us,
                                        int64_t fill_us)
{
    if (deltas_us > s_seg_max[0]) s_seg_max[0] = deltas_us;
    if (cores_us  > s_seg_max[1]) s_seg_max[1] = cores_us;
    if (fill_us   > s_seg_max[2]) s_seg_max[2] = fill_us;
}

extern "C" void amy_bridge_render_timing(int64_t used_us)
{
    /* The two numbers that answer whether the DAC is being fed:
     *   blocks/s  — the block period is AMY_BLOCK_SIZE/AMY_SAMPLE_RATE =
     *               5.33 ms, so 187.5/s is the ideal and a shortfall is
     *               starvation (crackle).  A counter, so console output
     *               cannot skew it.
     *   over      — how many blocks exceeded that budget.  A block can only
     *               exceed it by waiting on something, so this catches
     *               bursts that leave blocks/s looking perfect.
     * Reported once every 5 s, and only when either is off. */
    static int64_t s_max, s_win, s_sum;
    static uint32_t s_calls, s_over;

    if (used_us > s_max) s_max = used_us;
    if (used_us > (int64_t)AMY_BLOCK_SIZE * 1000000LL / AMY_SAMPLE_RATE) s_over++;
    s_sum += used_us;
    s_calls++;
    int64_t now = esp_timer_get_time();
    if (s_win == 0) { s_win = now; return; }
    int64_t dt = now - s_win;
    if (dt < 5000000) return;

    const int64_t budget = (int64_t)AMY_BLOCK_SIZE * 1000000LL / AMY_SAMPLE_RATE;
    double rate = (double)s_calls * 1000000.0 / (double)dt;
    /* Silent when healthy: 187.5 blocks/s, no block over budget, every SD
     * read done off the audio task, and the I2S ring always full when a
     * block is offered.  Anything printed here is a regression. */
    if (rate < 186.0 || s_over > 0) {
        printf("[AMY_BRIDGE] render: %.1f blocks/s (ideal 187.5) avg=%lldus "
               "max=%lldus of %lldus (%d%%) over=%u\n",
               rate, (long long)(s_calls ? s_sum / (int64_t)s_calls : 0),
               (long long)s_max, (long long)budget,
               (int)(s_max * 100 / budget), (unsigned)s_over);
        uint32_t refills = 0, pf = 0;
        int64_t refill_max = 0, refill_avg = 0, pf_max = 0;
        pcm_fwd_refill_stats(&refills, &refill_max, &refill_avg);
        pcm_prefetch_stats(&pf, &pf_max);
        printf("[AMY_BRIDGE]   phases: deltas=%lldus render=%lldus mix=%lldus "
               "(own %lldus, core0 wait %lldus)\n",
               (long long)s_seg_max[0], (long long)s_seg_max[1],
               (long long)s_seg_max[2], (long long)s_own_max,
               (long long)s_wait_max);
        printf("[AMY_BRIDGE]   stream: sync_reads=%u (avg %lldus worst %lldus) "
               "prefetch=%u (worst %lldus) ring_not_full=%u\n",
               (unsigned)refills, (long long)refill_avg, (long long)refill_max,
               (unsigned)pf, (long long)pf_max, (unsigned)s_i2s_nowait);
    }

    /* Output clipping census.  Starvation and over-full-scale sound the same
     * (crackle), so measure instead of guessing: AMY's clipper only has a
     * 1.3 dB knee above 0.9 of full scale, and every sample past it is a flat
     * clamp — that is the flat-topping heard as crackle.  Printed only when
     * non-zero. */
    {
        uint32_t hard = 0;
        const uint32_t soft = amy_get_clip_counts(&hard);
        amy_reset_clip_counts();
        if (soft) {
            const uint64_t total = (uint64_t)s_calls * AMY_BLOCK_SIZE * AMY_NCHANS;
            printf("[AMY_BRIDGE] clip: %.2f%% of samples in the knee, %.2f%% "
                   "flat-clamped (%u of %u), peak %u of 32767\n",
                   100.0 * (double)soft / (double)total,
                   100.0 * (double)hard / (double)total,
                   (unsigned)hard, (unsigned)soft, (unsigned)s_win_peak);
        }
    }

    s_max = 0; s_calls = 0; s_over = 0; s_sum = 0; s_win_peak = 0;
    s_seg_max[0] = s_seg_max[1] = s_seg_max[2] = 0;
    s_own_max = s_wait_max = 0;
    s_i2s_nowait = 0;
    /* Start the next window AFTER this printf: console output is synchronous
     * over USB CDC and would otherwise show up as a phantom block-rate sag. */
    s_win = esp_timer_get_time();
}

/* Refills the idle half of a WAV stream buffer.  Low priority: it only has
 * to beat the play head, which sits ~186 ms ahead at 1x. */
static void pcm_reader_task(void *arg)
{
    (void)arg;
    while (true) {
        if (!pcm_service_prefetch()) vTaskDelay(pdMS_TO_TICKS(2));
    }
}

/* MP3 prefetch runs on core 1: the USB host tasks on core 0 can otherwise
 * starve the low-priority decoder even in USB-only output mode, causing
 * silent_hold blocks that are inaudible on the local 3.5mm path. */
static void pcm_mp3_reader_task(void *arg)
{
    (void)arg;
    while (true) {
        if (!pcm_service_prefetch_mp3()) vTaskDelay(pdMS_TO_TICKS(2));
    }
}

void amy_bridge_init(void)
{
    amy_config_t cfg = amy_default_config();

    /* ── AMY renders to buffer (we handle I2S ourselves) ── */
    cfg.audio      = AMY_AUDIO_IS_NONE;

    /* ── MIDI enabled (needed for note routing to synths) ── */
    cfg.midi       = AMY_MIDI_IS_UART;
    cfg.midi_in    = -1;   /* don't use hardware UART pin */

    /* ── Voice / osc budget ──
     * 160 oscs, not 120.  The biggest factory patch (#256 dpwe piano) is 25
     * oscs x 4 voices = 100, and with the deck's 2 and the sampler's 13
     * reserved out of the pool, 120 left the allocator unable to find a fourth
     * 25-osc run — the piano loaded with only 3 voices.  160 leaves room for
     * the piano, the reserved ranges and the GM drum kit.  Free oscillators
     * cost only a NULL pointer, so the extra headroom is nearly free; the
     * render loop skips them. */
    cfg.max_voices = 32;
    cfg.max_oscs   = 160;

    /* ── Enable effects + startup bleep ── */
    cfg.features.chorus  = 1;
    cfg.features.reverb  = 1;
    cfg.features.echo    = 1;
    cfg.features.default_synths = 1;  /* Juno-6 on ch1, GM drums on ch10 */
    cfg.features.startup_bleep = 1;

    /* ── Use both cores ── */
    cfg.platform.multicore   = 1;
    cfg.platform.multithread = 1;

    amy_start(cfg);

    /* AMY_CORES is chosen by the AMY header (2 when ESP_PLATFORM is defined),
     * but that only *permits* dual-core rendering — the split happens in
     * esp_render_on_cores(), which needs config.platform.multicore and the two
     * worker tasks.  Print the real thing once so "is AMY actually using both
     * cores?" is answerable from the boot log instead of from the header. */
    {
        extern TaskHandle_t amy_render_handle;
        extern TaskHandle_t amy_fill_buffer_handle;
        printf("[AMY_BRIDGE] cores: AMY_CORES=%d multicore=%d multithread=%d "
               "render_task=%s fill_task=%s\n",
               AMY_CORES,
               (int)amy_global.config.platform.multicore,
               (int)amy_global.config.platform.multithread,
               amy_render_handle ? "up" : "MISSING",
               amy_fill_buffer_handle ? "up" : "MISSING");
    }

    /* Drums must be immune to the global pitch bend (which CMD_SET_OCTAVE /
     * M1 BEND from other modes leave stuck non-zero and which would
     * transpose the whole GM drum kit).  Zero the bend coef at startup. */
    {
        amy_event e = amy_default_event();
        e.synth = 10;
        e.freq_coefs[COEF_BEND] = 0.0f;
        amy_add_event(&e);
    }

    /* ── Reserve the oscillators the application drives directly ──
     * The deck and the sampler's WAV voices are not owned by an AMY
     * instrument, so the patch allocator used to treat them as free and post
     * RESET_OSC over them.  A 25-osc/voice patch (#256, dpwe piano) needed 100
     * of the 120-osc budget and did exactly that — the background Turntable
     * went silent the moment that FX was selected. */
    for (uint8_t d = 0; d < DJ_DECK_COUNT; d++) {
        amy_reserve_osc(DJ_DECK_OSC_BASE + d, true);
    }
    for (uint8_t k = 0; k < SAMPLER_KEYS; k++) {
        amy_reserve_osc(SAMPLER_OSC_BASE + k, true);
    }
    printf("[AMY_BRIDGE] Reserved oscs %d-%d (deck) %d-%d (sampler)\n",
           DJ_DECK_OSC_BASE, DJ_DECK_OSC_BASE + DJ_DECK_COUNT - 1,
           SAMPLER_OSC_BASE, SAMPLER_OSC_BASE + SAMPLER_KEYS - 1);

    /* ── Bus 0 output gain ──
     * amy_fill_buffer() scales every bus by 0.1 × volume[bus] and the bus
     * default is volume = 1.0 → 0.1 gain (−20 dB); the ESP output stage
     * drops one more bit (>>1, −6 dB).  AMY's documented full-volume point
     * is 10.0 (MAX_VOLUME 11.0), but at 10.0 several voices/decks summing
     * ride the soft limiter constantly — 7.0 keeps ~3 dB of headroom below
     * the knee while still ~+17 dB over the stock default.  Bus 0 is the
     * only bus used here.  This is calibration, not a user volume. */
    {
        amy_event e = amy_default_event();
        e.volume[0] = AMY_BUS_FULL_SCALE;
        /* The Turntable deck's own bus.  Nothing else writes it, so no patch
         * FX or track fader can move it. */
        e.volume[AMY_DJ_DECK_BUS] = AMY_BUS_DECK_SCALE;
        amy_add_event(&e);
        printf("[AMY_BRIDGE] Bus 0 output volume = %.1f (polyphony headroom)\n",
               (double)AMY_BUS_FULL_SCALE);
        printf("[AMY_BRIDGE] Bus %d reserved for the DJ deck = %.1f\n",
               AMY_DJ_DECK_BUS, (double)AMY_BUS_DECK_SCALE);
    }

    /* ── Initialise sequencer event table ──
     * 256 tags: the Sequencer page schedules up to ~240 events (7 drums +
     * 4 notes × 2 [on+off] per step, 16 steps), and each event needs its
     * OWN tag — AMY replaces all events of an existing tag.  The old 64
     * was fine for the looper's (unused) drum schedule but silently
     * REFUSED most sequencer-page notes. */
    sequencer_init(256);
    printf("[AMY_BRIDGE] Sequencer initialised (256 tags)\n");

    /* ── Stream reads off the audio task ──
     * The deck's SD reads measured 39 ms average for 64 KB (~1.6 MB/s), which
     * is most of the 53 ms I2S ring; on the render task that starves the DAC.
     * pcm_service_prefetch() fills the idle half of the stream buffer from
     * here instead, and the render task only reads when a prefetch is late. */
    pcm_streaming_init();
    /* Core 0, not the audio core.  The fill task on core 1 has no slack: with
     * five piano voices (125 oscillators) the render alone is ~4.3 ms of the
     * 5.33 ms block, so a reader sharing that core only ran in the last
     * millisecond and every prefetch missed — measured 180-330 ms prefetch
     * reads and 116 blocks/s.  Core 0's AMY render task takes ~2.5 ms and
     * leaves the rest for this.
     *
     * MP3 prefetch has its own task on core 1 at idle+16 so core 0's high-
     * priority USB host tasks cannot starve the decoder in USB-only output
     * mode.  WAV prefetch stays on core 0 for the piano-heavy case. */
    xTaskCreatePinnedToCore(pcm_reader_task, "pcm_read", 6144, NULL,
                            tskIDLE_PRIORITY + 8, NULL, 0);
    xTaskCreatePinnedToCore(pcm_mp3_reader_task, "mp3_read", 6144, NULL,
                            tskIDLE_PRIORITY + 16, NULL, 1);

    /* ── Register beat sync hook (fires every PPQ tick from 500µs timer) ── */
    amy_global.config.amy_external_sequencer_hook = amy_bridge_beat_hook;
    printf("[AMY_BRIDGE] Beat sync hook registered\n");

    /* ── Set up our own I2S driver ── */
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = LOCAL_I2S_DMA_DESC_NUM;
    chan_cfg.dma_frame_num = AMY_BLOCK_SIZE;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &s_tx_handle, NULL));

    i2s_std_config_t std_cfg = {
        .clk_cfg = {
            .sample_rate_hz = 48000,                   /* ESP32-S3 PLL_160M divides cleanly at 48k */
            .clk_src = I2S_CLK_SRC_DEFAULT,            /* ESP32-S3 PLL_160M */
            .mclk_multiple = I2S_MCLK_MULTIPLE_256,    /* 256 × fs = 12.288 MHz */
        },
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = (gpio_num_t)PIN_I2S_MCLK,
            .bclk = (gpio_num_t)PIN_I2S_BCLK,
            .ws   = (gpio_num_t)PIN_I2S_LRCK,
            .dout = (gpio_num_t)PIN_I2S_DOUT,
            .din  = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv   = false,
            },
        },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_tx_handle, &std_cfg));

    /* ── Pre-fill DMA with deterministic signed-PCM silence ── */
    {
        int16_t silence[AMY_BLOCK_SIZE * 2];
        for (size_t index = 0; index < AMY_BLOCK_SIZE * 2; index++) {
            silence[index] = 0;
        }
        for (int i = 0; i < LOCAL_I2S_DMA_DESC_NUM; i++) {
            size_t w;
            i2s_channel_preload_data(s_tx_handle, silence, sizeof(silence), &w);
        }
    }

    ESP_ERROR_CHECK(i2s_channel_enable(s_tx_handle));
    es8388_start_outputs_muted();
    es8388_start_playback();
    vTaskDelay(pdMS_TO_TICKS(30));

    printf("[AMY_BRIDGE] I2S: 48kHz 16-bit, bclk=%d lrc=%d dout=%d mclk=%d\n",
           PIN_I2S_BCLK, PIN_I2S_LRCK, PIN_I2S_DOUT, PIN_I2S_MCLK);

    s_active_synth = 1;

    /* Kit map: every key starts on the default (last loaded) WAV bank. */
    for (int i = 0; i < SAMPLER_KEYS; i++) {
        s_sampler_key_bank[i] = 0xFF;
        s_sampler_key_slot[i] = 0xFFFF;
    }

    /* Sequencer tracks: unconfigured until Board A allocates them; FX
     * values default to "untouched" so the patch's own tone survives. */
    for (int t = 0; t < SEQ_TRK_COUNT; t++) {
        s_seq_trk_type[t]    = 0xFF;
        s_seq_trk_flt_val[t] = -1;
        s_seq_trk_pan[t]     = -1;
        s_seq_trk_vol[t]     = 127;
    }

    printf("[AMY_BRIDGE] AMY ready (synth 1 = Juno-6, synth 0 = bleeper)\n");
}

/* ── VU meter: peak of the rendered audio, read + reset by the UART task ── */
static volatile uint32_t s_out_peak;

/* Counts short/failed I2S writes so a bench test can prove the stream it
 * asked for was actually delivered (a DMA underrun would invalidate any
 * power measurement). */
static volatile uint32_t s_i2s_write_errors;

/* Blocks handed to the I2S ring.  The ring paces this to exactly one block per
 * AMY_BLOCK_SIZE/48000 s, so a deficit over a window IS the time the DAC spent
 * starved (an underrun) — the write-error counter cannot see those, because a
 * blocking write simply waits longer.  Used to pick the minimum safe
 * LOCAL_I2S_DMA_DESC_NUM. */
static volatile uint32_t s_i2s_block_count;

uint32_t amy_bridge_i2s_block_count(void)
{
    return s_i2s_block_count;
}

uint32_t amy_bridge_i2s_write_errors(void)
{
    return s_i2s_write_errors;
}

/* Independent peak accumulator for the factory speaker test — the VU stream
 * (or anything else) may consume s_out_peak while a tone is playing. */
static volatile uint32_t s_out_peak_diag;

/* Factory tone synth: kept away from the app's channels (0/1/2/3/10) so the
 * test never depends on the loaded patch. */
#define AMY_DIAG_TONE_SYNTH 30

uint16_t amy_bridge_fetch_output_peak(void)
{
    uint32_t p = s_out_peak;
    s_out_peak = 0;
    return (p > 32767u) ? 32767u : (uint16_t)p;
}

void amy_bridge_diag_peak_reset(void)
{
    s_out_peak_diag = 0;
}

uint16_t amy_bridge_diag_peak_fetch(void)
{
    uint32_t p = s_out_peak_diag;
    s_out_peak_diag = 0;
    return (p > 32767u) ? 32767u : (uint16_t)p;
}

uint16_t amy_bridge_diag_peak_peek(void)
{
    uint32_t p = s_out_peak_diag;
    return (p > 32767u) ? 32767u : (uint16_t)p;
}

void amy_bridge_diag_tone(uint16_t freq_hz, uint16_t duration_ms)
{
    if (freq_hz < 40) freq_hz = 40;
    if (freq_hz > 12000) freq_hz = 12000;
    if (duration_ms < 50) duration_ms = 50;

    /* Dedicated 1-voice sine synth (30 is unused by the app: channels
     * 0/1/2/3/10 own synths 0-3 and 10).  Configured on every call so the
     * tone can never inherit a silent state from the loaded patch — a PCM
     * patch loaded onto synth 0 renders nothing for raw note events. */
    amy_event c = amy_default_event();
    c.synth = AMY_DIAG_TONE_SYNTH;
    c.num_voices = 1;
    c.oscs_per_voice = 1;
    c.wave = SINE;
    amy_add_event(&c);

    /* Beeper-style note; convert Hz to a MIDI note for the voice manager. */
    float midi_note = 69.0f + 12.0f * log2f((float)freq_hz / 440.0f);
    uint32_t now = amy_sysclock();

    amy_event e = amy_default_event();
    e.synth = AMY_DIAG_TONE_SYNTH;
    e.time = now;
    e.midi_note = midi_note;
    e.velocity = 0.6f;
    amy_add_event(&e);

    e.time = now + duration_ms;
    e.velocity = 0.0f;
    amy_add_event(&e);
}

void amy_bridge_diag_set_local_output(bool on)
{
    if (s_diag_force_local == on) return;
    s_diag_force_local = on;
    /* While the diagnostic tone owns the output, synth buses run at full
     * scale so a quiet user volume cannot make the test fail. */
    amy_bridge_refresh_synth_buses();
}

/* ── Output-power test tone ───────────────────────────────────────────
 * The synth engine's output level depends on the bus volume and the loaded
 * patch, so a power measurement needs a level that is exact in digital
 * terms.  This override replaces the rendered block with a sine of known
 * amplitude (0..32767 = digital full scale); AMY keeps running. */
static volatile bool     s_test_sine_on;
static volatile uint16_t s_test_sine_freq = 1000;
static volatile int16_t  s_test_sine_amp;
static float             s_test_sine_phase;

void amy_bridge_test_sine(bool on, uint16_t freq_hz, int16_t amplitude)
{
    if (freq_hz < 20) freq_hz = 20;
    if (freq_hz > 12000) freq_hz = 12000;
    if (amplitude < 0) amplitude = 0;
    s_test_sine_freq = freq_hz;
    s_test_sine_amp  = amplitude;
    s_test_sine_phase = 0.0f;
    s_test_sine_on = on;
}

static void test_sine_fill(int16_t *buf)
{
    const float step = 2.0f * (float)M_PI * (float)s_test_sine_freq /
                       (float)AMY_SAMPLE_RATE;
    const float amp = (float)s_test_sine_amp;
    float phase = s_test_sine_phase;
    for (int i = 0; i < AMY_BLOCK_SIZE; i++) {
        const int16_t v = (int16_t)lrintf(sinf(phase) * amp);
        buf[i * 2]     = v;
        buf[i * 2 + 1] = v;
        phase += step;
        if (phase >= 2.0f * (float)M_PI) phase -= 2.0f * (float)M_PI;
    }
    s_test_sine_phase = phase;
}

/* ── DC offset + RMS of the left channel (output-power test) ── */
static volatile int64_t  s_meas_sum;
static volatile int64_t  s_meas_sumsq;
static volatile uint32_t s_meas_n;

void amy_bridge_measure_fetch(int32_t *dc_lsb, uint32_t *rms_lsb)
{
    const int64_t sum   = s_meas_sum;
    const int64_t sumsq = s_meas_sumsq;
    const int64_t n     = s_meas_n;
    s_meas_sum   = 0;
    s_meas_sumsq = 0;
    s_meas_n     = 0;
    if (dc_lsb) *dc_lsb = n ? (int32_t)(sum / n) : 0;
    if (rms_lsb) {
        const double mean_sq = n ? (double)sumsq / (double)n : 0.0;
        *rms_lsb = (uint32_t)sqrt(mean_sq);
    }
}

/* ── Waveform capture: rolling ~42 ms of the left output channel ── */
#define WAVE_BUF_SIZE  2048   /* power of two */
#define WAVE_POINTS    128
#define WAVE_STEP      8      /* 128 x 8 samples ≈ 21 ms @ 48 kHz */
#define WAVE_TRIG_LVL  800    /* rising-edge trigger ≈ 2.4 % full scale */
static int16_t s_wave_buf[WAVE_BUF_SIZE];
static volatile uint32_t s_wave_pos;

void amy_bridge_capture_waveform(uint8_t *out, int points)
{
    if (points <= 0) return;
    if (points > WAVE_POINTS) points = WAVE_POINTS;
    uint32_t head  = s_wave_pos;
    uint32_t start = head - (uint32_t)(points * WAVE_STEP);

    /* Find a rising-edge trigger so periodic notes hold a stable image;
     * free-run (newest window) when the signal is too quiet to trigger. */
    for (uint32_t j = start; j + 32 < head; j++) {
        int16_t a = s_wave_buf[(j - 1) & (WAVE_BUF_SIZE - 1)];
        int16_t b = s_wave_buf[j & (WAVE_BUF_SIZE - 1)];
        if (a <= WAVE_TRIG_LVL && b > WAVE_TRIG_LVL) { start = j; break; }
    }

    for (int i = 0; i < points; i++) {
        out[i] = (uint8_t)(s_wave_buf[(start + (uint32_t)i * WAVE_STEP) &
                                      (WAVE_BUF_SIZE - 1)] >> 8);
    }
}

/* ── Filter section (AUX3 FILT/RES/ENV/KBD/TYPE/MOD) ──────────
 * The Juno voices route their oscillator stack through a silent
 * "carrier" osc — the voice's base osc — which owns the filter
 * (patches.h osc 0: w20 + F/R/G).  A synth-level event expands to the
 * base osc of every voice (patches_event_has_voices), so one
 * amy_event reaches all four voices.  Settings are sticky and are
 * re-sent after every note-on so voice re-allocation can't lose them.
 * MOD sweeps COEF_CONST at 200 Hz from flt_service() — do NOT route it
 * through AMY's mod-source machinery: the synth[]/msynth[] pointer
 * arrays end at AMY_OSCS + AMY_NUM_BUSES, so any mod osc beyond the
 * chorus indices (AMY_OSCS + 0..3) is out-of-bounds heap corruption.
 * (2026-09-14 fix: an osc at AMY_OSCS + 8 crashed sine_mod_trigger
 * with LoadProhibited the first time a note sounded with MOD active.) */
static int16_t s_flt_cutoff = -1;   /* -1 = untouched (patch owns it) */
static int16_t s_flt_res    = -1;
static int16_t s_flt_type   = -1;   /* 0=LP12 1=LP24 2=BP 3=HP */
static int16_t s_flt_env    = -1;
static int16_t s_flt_kbd    = -1;
static int16_t s_flt_mod    = -1;
static float   s_flt_mod_phase;
static float   s_flt_mod_base_hz;   /* sweep centre, cached on engage */

static const uint8_t s_flt_type_map[4] = {
    FILTER_LPF, FILTER_LPF24, FILTER_BPF, FILTER_HPF
};

static float flt_cutoff_hz(int v)
{
    /* 65 Hz (AMY's filter floor) to ~12 kHz — 7.53 octaves */
    return 65.0f * exp2f((float)v * (7.53f / 127.0f));
}

/* Base cutoff for the MOD sweep: the knob's value once touched, else
 * whatever the loaded patch put on a carrier osc. */
static float flt_base_cutoff_hz(void)
{
    if (s_flt_cutoff >= 0) return flt_cutoff_hz(s_flt_cutoff);
    if (synth != NULL) {
        for (uint16_t i = 0; i < AMY_OSCS; i++) {
            if (synth[i] == NULL) continue;
            if (synth[i]->filter_type < FILTER_LPF ||
                synth[i]->filter_type > FILTER_LPF24) continue;
            return 440.0f * exp2f(synth[i]->filter_logfreq_coefs[COEF_CONST]);
        }
    }
    return 1000.0f;
}

/* Push every touched setting to the voices.  While the MOD LFO owns
 * the cutoff this omits COEF_CONST — the sweep drives it instead. */
static void flt_queue_event(void)
{
    amy_event e = amy_default_event();
    e.synth = s_active_synth;
    bool any = false;
    if (s_flt_cutoff >= 0 && s_flt_mod <= 0) {
        e.filter_freq_coefs[COEF_CONST] = flt_cutoff_hz(s_flt_cutoff);
        any = true;
    }
    if (s_flt_kbd >= 0) {
        e.filter_freq_coefs[COEF_NOTE] = (float)s_flt_kbd / 127.0f;
        any = true;
    }
    if (s_flt_env >= 0) {
        e.filter_freq_coefs[COEF_EG0] = (float)s_flt_env * (5.0f / 127.0f);
        any = true;
    }
    if (s_flt_res >= 0) {
        e.resonance = 0.7f * exp2f((float)s_flt_res / 32.0f);
        any = true;
    }
    if (s_flt_type >= 0) {
        e.filter_type = s_flt_type_map[s_flt_type & 3];
        any = true;
    }
    if (any) amy_add_event(&e);
}

/* Sweep centre: knob value once touched, else the patch's value cached
 * when MOD engaged (the sweep itself overwrites the live coef). */
static float flt_mod_base_hz(void)
{
    if (s_flt_cutoff >= 0) return flt_cutoff_hz(s_flt_cutoff);
    return s_flt_mod_base_hz > 0 ? s_flt_mod_base_hz : flt_base_cutoff_hz();
}

/* Called every audio cycle (before amy_update): 200 Hz MOD sweep while
 * the LFO depth is non-zero (~36 updates per 5.5 Hz cycle — the same
 * event rate as the vibrato LFO, well within the delta pool). */
static void flt_service(void)
{
    if (s_flt_mod <= 0) return;

    static int64_t last;
    int64_t now = esp_timer_get_time();
    if (now - last < 5000) return;
    float dt = (last == 0) ? 0.005f : (float)(now - last) * 1e-6f;
    last = now;
    if (dt > 0.05f) dt = 0.05f;   /* schedule-hiccup guard */
    s_flt_mod_phase += 2.0f * (float)M_PI * FILTER_LFO_HZ * dt;
    if (s_flt_mod_phase > 2.0f * (float)M_PI)
        s_flt_mod_phase -= 2.0f * (float)M_PI;

    float depth_oct = (float)s_flt_mod * (2.0f / 127.0f);
    amy_event e = amy_default_event();
    e.synth = s_active_synth;
    e.filter_freq_coefs[COEF_CONST] =
        flt_mod_base_hz() * exp2f(depth_oct * sinf(s_flt_mod_phase));
    amy_add_event(&e);
}

void amy_bridge_set_filter_cutoff(uint8_t v) { s_flt_cutoff = v; flt_queue_event(); }
void amy_bridge_set_filter_res(uint8_t v)    { s_flt_res = v;    flt_queue_event(); }
void amy_bridge_set_filter_env(uint8_t v)    { s_flt_env = v;    flt_queue_event(); }
void amy_bridge_set_filter_kbd(uint8_t v)    { s_flt_kbd = v;    flt_queue_event(); }
void amy_bridge_set_filter_type(uint8_t v)
{
    if (s_flt_type != (int16_t)(v & 3))
        printf("[AMY_BRIDGE] Filter type → %u\n", (unsigned)(v & 3));
    s_flt_type = v & 3;
    flt_queue_event();
}
void amy_bridge_set_filter_mod(uint8_t v)
{
    int16_t prev = s_flt_mod;
    s_flt_mod = v;
    if (prev <= 0 && v > 0) {
        s_flt_mod_base_hz = flt_base_cutoff_hz();   /* before the sweep moves it */
        printf("[AMY_BRIDGE] Filter MOD → %u\n", (unsigned)v);
    }
    if (v == 0 && prev > 0) {
        /* Stop sweeping — restore the unmodulated cutoff. */
        amy_event e = amy_default_event();
        e.synth = s_active_synth;
        e.filter_freq_coefs[COEF_CONST] = flt_mod_base_hz();
        amy_add_event(&e);
    }
    flt_queue_event();
}

void amy_bridge_update(void)
{
    flt_service();

    static int16_t mic_mono[AMY_BLOCK_SIZE];
    static output_sample_type external_input[AMY_BLOCK_SIZE * AMY_NCHANS];
    size_t mic_frames = usb_audio_host_read_mic(mic_mono, AMY_BLOCK_SIZE);
    mic_recorder_push(mic_mono, mic_frames);   /* take recorder tap */
    for (size_t frame = 0; frame < AMY_BLOCK_SIZE; frame++) {
        output_sample_type sample = frame < mic_frames ? mic_mono[frame] : 0;
        external_input[frame * AMY_NCHANS] = sample;
        external_input[frame * AMY_NCHANS + 1] = sample;
    }
    amy_set_external_input_buffer(external_input);

    int16_t *buf = amy_update();
    if (s_test_sine_on) test_sine_fill(buf);

    /* ── DIGITAL GAIN AUDIT ──────────────────────────────────────────────
     * Every stage between the patch and the codec, and why it is where it is:
     *
     *   1. AMY bus mixer      0.1 x volume[bus] (0.1 x 7.0 = 0.7, -3.1 dB)
     *                         — AMY's own scaling; 7.0 is the headroom
     *                         calibration (10.0 = its documented maximum, but
     *                         a bus summing several voices would sit on the
     *                         soft limiter constantly).
     *   2. AMY soft limiter   clamps the bus sum to SAMPLE_MAX.
     *   3. AMY output shift   "uintval >>= 1" for ESP_PLATFORM (amy.c
     *                         ~line 1996, a guard against int16 wrapping).
     *                         This halves EVERY sample, so the engine could
     *                         never exceed -6 dBFS even with the limiter at
     *                         full scale — 6 dB of the DAC's range was simply
     *                         unused, which is why quiet patches (e.g. #0)
     *                         arrived at the codec far below full scale.
     *   4. ES8388 DAC volume  DACCONTROL4/5: follows the user volume control
     *                         (0x00 = 0 dB at 100 %).  That is the volume
     *                         control, so it is the ONE intended digital
     *                         attenuator.
     *   5. ES8388 OUT2        analogue speaker ceiling, 0x13 (-11 dB).
     *
     * Stage 3 is recovered here: the shift is inside AMY, so rather than
     * editing the upstream engine the rendered block is doubled with
     * saturation.  A sample that would exceed full scale is clamped instead
     * of wrapping, so the worst case is the same clipping the limiter would
     * have produced anyway — but every quiet patch regains its 6 dB. */
    {
        for (int i = 0; i < AMY_BLOCK_SIZE * 2; i++) {
            const int32_t v = (int32_t)buf[i] * 2;
            buf[i] = (int16_t)(v > 32767 ? 32767 : (v < -32768 ? -32768 : v));
        }
    }

    /* Track the loudest sample of this block for Board A's VU meter, plus
     * the left-channel DC offset and RMS used by the output-power test. */
    {
        uint32_t peak = s_out_peak;
        uint32_t peak_diag = s_out_peak_diag;
        int64_t sum = 0, sumsq = 0;
        for (int i = 0; i < AMY_BLOCK_SIZE * 2; i++) {
            const int32_t raw = buf[i];
            const int32_t smp = (raw < 0) ? -raw : raw;
            if ((uint32_t)smp > peak) peak = (uint32_t)smp;
            if ((uint32_t)smp > peak_diag) peak_diag = (uint32_t)smp;
            if ((i & 1) == 0) {              /* left channel only */
                sum   += raw;
                sumsq += (int64_t)raw * raw;
            }
        }
        s_out_peak = peak;
        if (peak > s_win_peak) s_win_peak = peak;
        s_out_peak_diag = peak_diag;
        s_meas_sum   += sum;
        s_meas_sumsq += sumsq;
        s_meas_n     += AMY_BLOCK_SIZE;
    }


    /* Append the left channel to the waveform ring buffer */
    {
        uint32_t pos = s_wave_pos;
        for (int i = 0; i < AMY_BLOCK_SIZE; i++) {
            s_wave_buf[pos & (WAVE_BUF_SIZE - 1)] = buf[i * 2];
            pos++;
        }
        s_wave_pos = pos;
    }

    /* USB-Audio host output (Data port).  Dual Audio Output OFF: the USB
     * device is the only output — its queue send paces this loop and the
     * local I2S channel stays disabled.  Dual Audio Output ON: the same
     * block also goes to the local ES8388 speaker/headphones (jack-switched,
     * volume following USB-Audio), so the USB send is non-blocking there —
     * a full queue drops a USB block rather than holding up the I2S ring
     * that paces all audio. */
    const bool usb_streaming = !s_diag_force_local && usb_audio_host_is_streaming();
    const bool dual_output = es8388_get_dual_out();
    bool usb_playing = false;
    if (usb_streaming) {
        usb_playing = usb_audio_host_write(buf,
                                           AMY_BLOCK_SIZE * 2 * sizeof(int16_t),
                                           !dual_output);
    }
    const bool usb_only = usb_playing && !dual_output;
    set_usb_output_active(usb_only);
    if (usb_only) return;

    if (s_tx_handle) {
        /* The raw output-power test supplies its own samples: AMY still
         * renders (its sequencer/FX state stays consistent) but nothing of
         * it reaches the codec, so the measurement has no bus volume,
         * limiter, FX tail or patch level in the path. */
        const int16_t *out = raw_pwr_test_owns_output()
                                 ? raw_pwr_test_fill_block() : buf;
        const size_t want = AMY_BLOCK_SIZE * 2 * sizeof(int16_t);
        size_t written = 0;
        /* The fill task is paced by this call: with the DMA ring full it
         * blocks for about one block (5.33 ms).  If it returns immediately
         * the ring was already empty, i.e. the DAC just starved — the one
         * failure mode that crackles while blocks/s still looks perfect. */
        const int64_t wr_t0 = esp_timer_get_time();
        const esp_err_t werr = i2s_channel_write(s_tx_handle, out, want,
                                                 &written, portMAX_DELAY);
        const int64_t wr_dt = esp_timer_get_time() - wr_t0;
        if (wr_dt < 1000) s_i2s_nowait++;
        if (werr != ESP_OK || written != want) s_i2s_write_errors++;
        else s_i2s_block_count++;
    }
}

/* ── UART command handlers ─────────────────────── */

/* ── AUX3 settings from Board A: vibrato + ADSR ── */
static uint8_t  s_vib_depth;        /* 0 = off, 1..127 = depth */
static float    s_vib_base_semi;    /* octave shift + manual bend, semitones */
static float    s_vib_oct_semi;     /* from CMD_SET_OCTAVE */
static float    s_vib_man_semi;     /* from CMD_PITCH_BEND */
static float    s_vib_phase;
static esp_timer_handle_t s_vib_timer;
static uint8_t  s_adsr[4] = { 0, 0, 127, 0 };   /* A, D, S, R (0..127) */
static bool     s_adsr_active;

#define VIB_LFO_HZ     5.5f
#define VIB_TICK_US    4000
#define VIB_MAX_SEMI   0.5f          /* +/-50 cents at depth 127 */

/* AMY's pitch_bend is in octaves (it adds straight into the log2 frequency);
 * everything here is kept in semitones and converted only on the way out. */
static void bend_send(float semi)
{
    amy_event e = amy_default_event();
    e.synth      = s_active_synth;
    e.pitch_bend = semi / 12.0f;
    amy_add_event(&e);
}

/* Vibrato rides the global pitch bend (drums & DJ decks zero their
 * COEF_BEND, so only the melodic synth is modulated). */
static void vib_timer_cb(void *arg)
{
    (void)arg;
    if (s_vib_depth == 0) return;
    s_vib_phase += 2.0f * (float)M_PI * VIB_LFO_HZ * (VIB_TICK_US / 1000000.0f);
    if (s_vib_phase > 2.0f * (float)M_PI) s_vib_phase -= 2.0f * (float)M_PI;
    float depth = (s_vib_depth / 127.0f) * VIB_MAX_SEMI;
    bend_send(s_vib_base_semi + depth * sinf(s_vib_phase));
}

void amy_bridge_set_vibrato(uint8_t depth)
{
    if (depth > 127) depth = 127;
    s_vib_depth = depth;
    if (depth == 0) {
        if (s_vib_timer) esp_timer_stop(s_vib_timer);
        s_vib_phase = 0.0f;
        bend_send(s_vib_base_semi);          /* restore the unmodulated bend */
        printf("[AMY_BRIDGE] Vibrato off\n");
        return;
    }
    if (s_vib_timer == NULL) {
        esp_timer_create_args_t args = { 0 };
        args.callback = vib_timer_cb;
        args.name = "vib";
        esp_timer_create(&args, &s_vib_timer);
    }
    esp_timer_start_periodic(s_vib_timer, VIB_TICK_US);
    printf("[AMY_BRIDGE] Vibrato depth %u (%.0f cents)\n", depth,
           (double)(depth / 127.0f * VIB_MAX_SEMI * 100.0f));
}

void amy_bridge_set_adsr(uint8_t param, uint8_t value)
{
    int idx;
    switch (param) {
        case PARAM_ADSR_ATTACK:  idx = 0; break;
        case PARAM_ADSR_DECAY:   idx = 1; break;
        case PARAM_ADSR_SUSTAIN: idx = 2; break;
        default:                 idx = 3; break;   /* RELEASE */
    }
    s_adsr[idx] = value;
    s_adsr_active = true;
    printf("[AMY_BRIDGE] ADSR %c = %u (active)\n", "ADSR"[idx], value);
}

/* ══════════ SD sampler mode (file-backed WAV keyboard) ══════════ */

static void sampler_stop_all(void)
{
    for (uint8_t v = 0; v < SAMPLER_VOICES; v++) {
        amy_event e = amy_default_event();
        e.reset_osc = SAMPLER_OSC_BASE + v;
        amy_add_event(&e);
        s_sampler_note[v]     = 0;
        s_sampler_start_us[v] = 0;
        s_sampler_trk[v]      = 0xFF;
        s_sampler_key[v]      = 0xFF;
    }
}

/** Hand every bus a sequencer track holds back at calibration.  Called where
 *  another page (or its engine) takes the mixer over: the tracks' faders —
 *  a muted track sits at zero — must not linger on bus 0, which is the bus
 *  every other page plays its instrument through. */
static void seq_track_buses_release(void);

void amy_bridge_set_sampler_mode(bool on, uint8_t bank, bool keytrack)
{
    /* The two sample engines are mutually exclusive — a running patch
     * sampler steps aside for either the kit's streamed sampler or an
     * explicit off (freeplay returning to a factory patch). */
    amy_bridge_sample_patch_off();
    if (on) seq_track_buses_release();   /* another page drives the mixer now */
    if (!on) {
        if (s_sampler_on) {
            sampler_stop_all();
            s_sampler_on = false;
            printf("[SAMPLER] off\n");
        }
        return;
    }
    if (bank == 0xFF) bank = sd_card_get_loaded_bank();
    if (bank >= SD_WAV_BANKS) bank = 0;
    if (s_sampler_on && bank == s_sampler_bank &&
        keytrack == s_sampler_keytrack) return;

    sampler_stop_all();
    s_sampler_bank = bank;
    s_sampler_on   = true;
    s_sampler_keytrack = keytrack;
    printf("[SAMPLER] on bank=%u preset=%u (%s) keytrack=%d\n", bank,
           sd_card_get_wav_preset(bank), sd_card_get_loaded_name(bank),
           (int)keytrack);
}

void amy_bridge_set_sampler_kit(const uint16_t *slots, const uint8_t *banks)
{
    if (!slots || !banks) return;
    for (int i = 0; i < SAMPLER_KEYS; i++) {
        s_sampler_key_slot[i] = slots[i];
        s_sampler_key_bank[i] = banks[i];
    }
    printf("[SAMPLER] kit:");
    for (int i = 0; i < SAMPLER_KEYS; i++)
        printf(" %u/%02X", (unsigned)slots[i], banks[i]);
    printf("\n");
}

/* Key released in sampler mode: stop the voice playing this note NOW
 * (hard stop, same reset_osc idiom as sampler_stop_all).  Matches by
 * note only — a fast tap can release before AMY has run the note-on, so
 * the osc status is not a reliable gate here.  Only legacy-kit voices
 * (tag 0xFF) are matched, so a sequencer-track key can never cut a
 * beat-sampler voice that happens to share the note. */
static void sampler_note_off(uint8_t note)
{
    for (uint8_t i = 0; i < SAMPLER_VOICES; i++) {
        if (s_sampler_note[i] == note && s_sampler_trk[i] == 0xFF) {
            amy_event e = amy_default_event();
            e.reset_osc = SAMPLER_OSC_BASE + i;
            amy_add_event(&e);
            s_sampler_note[i]     = 0;
            s_sampler_start_us[i] = 0;
            s_sampler_trk[i]      = 0xFF;
            s_sampler_key[i]      = 0xFF;
            return;
        }
    }
}

/* Release the sampler voice owned by a sequencer track/key. */
static void sampler_stop_tag(uint8_t trk, uint8_t key)
{
    for (uint8_t i = 0; i < SAMPLER_VOICES; i++) {
        if (s_sampler_trk[i] == trk && s_sampler_key[i] == key) {
            amy_event e = amy_default_event();
            e.reset_osc = SAMPLER_OSC_BASE + i;
            amy_add_event(&e);
            s_sampler_note[i]     = 0;
            s_sampler_start_us[i] = 0;
            s_sampler_trk[i]      = 0xFF;
            s_sampler_key[i]      = 0xFF;
            return;
        }
    }
}

/* Play one WAV bank/slot on the shared streamed-sampler voice pool.
 * tag_trk/tag_key identify the owner (0xFF = legacy kit). */
static void sampler_play_wav(uint8_t bank, uint16_t slot, uint8_t note,
                             uint8_t velocity, uint8_t tag_trk, uint8_t tag_key)
{
    if (bank >= SD_WAV_BANKS) bank = 0;
    /* Assigned but nothing loaded in that bank → stay silent. */
    if (sd_card_get_loaded_name(bank)[0] == '\0') return;

    /* Reuse the voice already playing this tag/key, else the first free
     * voice, else steal round-robin.  "Free" must not trust AMY's osc
     * status alone: it is updated a block later by the audio task, so
     * back-to-back note-ons would all see stale-OFF and pile onto the
     * same voice (see sampler_voice_busy). */
    int64_t now_us = esp_timer_get_time();
    uint8_t v = SAMPLER_VOICES;
    for (uint8_t i = 0; i < SAMPLER_VOICES; i++) {
        if (s_sampler_note[i] == note && s_sampler_trk[i] == tag_trk &&
            s_sampler_key[i] == tag_key && sampler_voice_busy(i, now_us)) {
            v = i;
            break;
        }
    }
    if (v == SAMPLER_VOICES) {
        for (uint8_t i = 0; i < SAMPLER_VOICES; i++) {
            if (!sampler_voice_busy(i, now_us)) {
                v = i;
                break;
            }
        }
    }
    if (v == SAMPLER_VOICES) {
        static uint8_t s_steal = 0;
        v = s_steal;
        s_steal = (uint8_t)((s_steal + 1) % SAMPLER_VOICES);
    }

    /* One-shots always restart from the top: rewind the streamed file's
     * read position.  At EOF the preset's byte cursor sits at the end, so
     * without this every re-press would read 0 frames and stay silent
     * (the DJ decks solve the same problem with a rewind-at-EOF check).
     * The slot's trim range (Waveform Trim editor) sets the actual start
     * and caps playback at the end (0 = to EOF). */
    uint16_t preset = sd_card_get_wav_preset(bank);
    uint32_t trim_start = 0, trim_end = 0;
    float pitch_mul = 1.0f;
    /* Trim + base-pitch tune are looked up by the key's FX SLOT (banks
     * and slots are independent — the bank holds the open file, the
     * slot the range/tuning).  Pitch = 2^((base-60 + fine/100)/12),
     * persisted per slot in load_info.json's pitch section. */
    if (slot != 0xFFFF) {
        load_info_get_trim(slot, &trim_start, &trim_end);
        uint8_t pmode = 0;
        int16_t pbase = 60, pfine = 0;
        if (load_info_get_pitch(slot, &pmode, &pbase, &pfine)) {
            pitch_mul = exp2f(((float)(pbase - 60) + (float)pfine / 100.0f)
                              / 12.0f);
        }
    }
    /* Freeplay: keys TRACK from C4 — the C key plays the tuned base
     * pitch, every key transposes (press C4 = base).  The Beat &
     * Sampler kit stays original-pitch (drum one-shots). */
    if (s_sampler_keytrack) {
        pitch_mul *= exp2f((float)((int)note - 60) / 12.0f);
    }
    /* Looper page: its per-voice pan/pitch applies to the WAV voices too
     * (voice = the kit key it was triggered on). */
    float pan_out = 0.5f;
    if (s_loop_active && tag_trk == 3 && tag_key < LOOPER_VOICE_COUNT) {
        pan_out    = s_loop_pan[tag_key];
        pitch_mul *= exp2f((float)s_loop_semi[tag_key] / 12.0f);
    }
    pcm_set_file_trim(preset, trim_start, trim_end);
    pcm_seek_file_preset(preset, trim_start);

    /* Retrigger the file from the top on this voice */
    amy_event r = amy_default_event();
    r.reset_osc = SAMPLER_OSC_BASE + v;
    amy_add_event(&r);

    /* ORIGINAL pitch + per-slot base tune: every key fires the sample
     * transposed by the slot's stored semi+fine (no key tracking yet;
     * KEY-TRACK mode arrives with the full Sample-Pitch editor).  The
     * sampler osc stays immune to the global bend (COEF_BEND 0), same
     * as the DJ decks; COEF_CONST = 440 * rate gives exactly `rate`×. */
    amy_event e = amy_default_event();
    e.osc       = SAMPLER_OSC_BASE + v;
    e.wave      = PCM_MIX;
    e.preset    = preset;
    e.velocity  = (float)velocity / 127.0f;
    e.amp_coefs[COEF_CONST]  = 1.0f;
    e.freq_coefs[COEF_CONST] = 440.0f * pitch_mul;  /* native × slot tune */
    e.freq_coefs[COEF_BEND]  = 0.0f;
    e.pan_coefs[COEF_CONST]  = pan_out;
    amy_add_event(&e);

    /* Sequencer triggers render into the triggering track's bus, so the track
     * fader owns this voice's level.  It has to be a separate event *after*
     * the trigger: loading the PCM preset resets the osc, which drops any bus
     * set in the same event (this is why a track fader used to do nothing to
     * its WAV keys). */
    if (tag_trk < SEQ_TRK_COUNT) {
        amy_event b = amy_default_event();
        b.osc = SAMPLER_OSC_BASE + v;
        b.bus = tag_trk;
        amy_add_event(&b);
    }

    s_sampler_note[v]     = note;
    s_sampler_start_us[v] = esp_timer_get_time();
    s_sampler_trk[v]      = tag_trk;
    s_sampler_key[v]      = tag_key;
}

/* Legacy keyboard path: key -> kit bank/slot, then the shared player. */
static void sampler_note_on(uint8_t note, uint8_t velocity)
{
    uint8_t bank = s_sampler_bank;
    int idx = (int)note - 60;
    if (idx >= 0 && idx < SAMPLER_KEYS && s_sampler_key_bank[idx] != 0xFF) {
        bank = s_sampler_key_bank[idx];
    }
    uint16_t slot = (idx >= 0 && idx < SAMPLER_KEYS) ? s_sampler_key_slot[idx]
                                                     : 0xFFFF;
    sampler_play_wav(bank, slot, note, velocity, 0xFF, (uint8_t)idx);
}

/* ══════════ Sequencer track channels (4-track sequencer) ══════════ */

/* Tracks 2-4 get their own GM drum instrument so their fader (their bus) owns
 * their drums.  Instrument 10 stays the shared kit on bus 0 — which is also
 * track 1's bus, so track 1 needs no copy. */
#define SEQ_DRUM_SYNTH_BASE 10
#define SEQ_DRUM_VOICES     4

static void seq_drum_ensure(uint8_t track)
{
    if (track == 0 || track >= SEQ_TRK_COUNT) return;
    uint8_t synth = (uint8_t)(SEQ_DRUM_SYNTH_BASE + track);
    if (instrument_number_exists(synth, NULL)) return;
    amy_event e = amy_default_event();
    e.synth          = synth;
    e.num_voices     = SEQ_DRUM_VOICES;
    e.oscs_per_voice = 1;
    e.wave           = PCM;
    e.amp_coefs[COEF_CONST] = 5.0f;   /* MIDI drums need to be louder */
    e.synth_flags = _SYNTH_FLAGS_MIDI_DRUMS | _SYNTH_FLAGS_IGNORE_NOTE_OFFS;
    e.bus         = track;            /* this track's own mixer bus */
    amy_add_event(&e);
    /* Drums must never track the global pitch bend (see drums_restore). */
    e = amy_default_event();
    e.synth = synth;
    e.freq_coefs[COEF_BEND] = 0.0f;
    amy_add_event(&e);
}

/** Drum one-shot for a sequencer track, on the track's own bus. */
void amy_bridge_seq_drum_note_on(uint8_t track, uint8_t drum_note,
                                uint8_t velocity)
{
    if (track >= SEQ_TRK_COUNT) return;
    seq_drum_ensure(track);
    amy_event e = amy_default_event();
    e.synth       = (uint8_t)(SEQ_DRUM_SYNTH_BASE + track);
    e.midi_note   = drum_note;
    e.velocity    = (float)velocity / 127.0f;
    e.sequence[0] = -1;   /* immediate one-shot — plays even when stopped */
    amy_add_event(&e);
}

static void seq_track_queue_tone(uint8_t track)
{
    if (track >= SEQ_TRK_COUNT || s_seq_trk_type[track] != SEQ_TRACK_NOTES)
        return;
    amy_event e = amy_default_event();
    e.synth = s_seq_trk_synth[track];
    bool any = false;
    if (s_seq_trk_flt_val[track] >= 0) {
        e.filter_freq_coefs[COEF_CONST] = flt_cutoff_hz(s_seq_trk_flt_val[track]);
        e.filter_type = s_seq_trk_flt_hp[track] ? FILTER_HPF : FILTER_LPF24;
        any = true;
    }
    if (s_seq_trk_pan[track] >= 0) {
        e.pan_coefs[COEF_CONST] = (float)s_seq_trk_pan[track] / 127.0f;
        any = true;
    }
    /* A track never follows the GLOBAL pitch bend — see the bend guard
     * above, which zeroes the coefficient on the freshly built voices.
     * This covers the synth's own root osc, the only osc a synth-level
     * coef event can reach. */
    e.freq_coefs[COEF_BEND] = 0.0f;
    any = true;
    if (any) amy_add_event(&e);
}

/* ══════════ Sequencer track faders (one AMY mixer bus per track) ══════════
 * AMY has no per-synth volume: an event's volume[] only ever means a bus, so
 * a single track's fader used to move the whole mix.  Each track's instrument
 * is loaded onto its own bus (e.bus = track) and WAV voices are routed on
 * trigger, so a track's gain is that bus's mixer level.  The master fraction
 * from amy_bridge_set_volume() multiplies in, keeping every bus bounded by
 * the same calibration. */
static float s_master_frac = 1.0f;

/* Per-source output gains sent by Board A's per-mode volume knob.  The
 * synth/sampler/looper buses (0-3) and the dedicated Turntable deck bus
 * (AMY_DJ_DECK_BUS) are scaled independently, so changing the current
 * synth mode's volume never changes a background WAV's level.  The codec /
 * UAC output stage runs at full scale and carries no user volume. */
static float s_synth_gain = 1.0f;
static float s_deck_gain  = 1.0f;

static float synth_gain_scale(void)
{
    return s_diag_force_local ? 1.0f : s_synth_gain;
}

/* What a MIDI host set with CC7, CC11 and CC10 (see part_mix.h): a gain on
 * bus 0, where the melodic synth plays, and a pan on that synth.  Board A
 * sends them only while Free Play is up, and neutral ones on leaving.  This is
 * separate from s_master_frac, which is the PARAM_VOLUME service hook, and
 * from the unit's own volume control, which is the codec's. */
static float   s_part_gain = 1.0f;
static uint8_t s_part_pan  = 64;
static bool    s_part_pan_touched;   /* a pan went out: keep it on new voices */
static void part_pan_send(void);

/* AMY_BUS_FULL_SCALE is the calibration for ONE bus — the level the other
 * pages run their single bus 0 at.  The sequencer drives four buses at once
 * (one per track), so handing each of them that same number made four tracks
 * sum to 4x the calibrated point: 12 dB over every other page, with the soft
 * limiter riding the whole time.  Each track instead takes an equal share of
 * that one bus' headroom, so all four at full fader add up to exactly what
 * another page gets from its single bus — and the mode volume, one knob,
 * scales the whole ensemble.  The share applies only while a sequencer track
 * owns the bus: leaving the page hands bus 0 back at calibration. */
#define SEQ_TRK_BUS_SHARE (1.0f / (float)SEQ_TRK_COUNT)

static bool s_seq_trk_owned[SEQ_TRK_COUNT];   /* bus is driven by a track */

static float seq_trk_frac(uint8_t track)
{
    float frac = (float)s_seq_trk_vol[track] / 127.0f;
    if (s_seq_trk_owned[track]) frac *= SEQ_TRK_BUS_SHARE;
    return frac;
}

/** Write one synth bus's mixer gain: calibration × master × synth source
 *  gain × track fader.  The deck bus has its own gain (deck_bus_apply_volume). */
static void bus_apply_volume(uint8_t bus, float track_frac)
{
    if (bus >= SEQ_TRK_COUNT) return;
    amy_event e = amy_default_event();
    e.volume[bus] = AMY_BUS_FULL_SCALE * s_master_frac * synth_gain_scale() *
                    track_frac * (bus == 0 ? s_part_gain : 1.0f);
    amy_add_event(&e);
}

/** Write the Turntable deck bus gain: its own calibration × master × deck
 *  source gain.  Nothing else writes this bus. */
static void deck_bus_apply_volume(void)
{
    amy_event e = amy_default_event();
    e.volume[AMY_DJ_DECK_BUS] = AMY_BUS_DECK_SCALE * s_master_frac * s_deck_gain;
    amy_add_event(&e);
}

static void amy_bridge_refresh_synth_buses(void)
{
    for (uint8_t bus = 0; bus < SEQ_TRK_COUNT; bus++) {
        bus_apply_volume(bus, s_seq_trk_owned[bus] ? seq_trk_frac(bus) : 1.0f);
    }
}

static void seq_track_apply_volume(uint8_t track)
{
    if (track >= SEQ_TRK_COUNT) return;
    bus_apply_volume(track, seq_trk_frac(track));
}

/** The gain actually written to a track's bus (AMY scales it by 0.1). */
static float seq_track_bus_gain(uint8_t track)
{
    return AMY_BUS_FULL_SCALE * s_master_frac * synth_gain_scale() *
           seq_trk_frac(track);
}

static void seq_track_buses_release(void)
{
    bool any = false;
    for (uint8_t bus = 0; bus < SEQ_TRK_COUNT; bus++) {
        if (!s_seq_trk_owned[bus]) continue;
        s_seq_trk_owned[bus] = false;
        bus_apply_volume(bus, 1.0f);
        any = true;
    }
    if (any)
        printf("[SEQ_TRK] buses released → calibration %.2f each\n",
               (double)(AMY_BUS_FULL_SCALE * s_master_frac * synth_gain_scale()));
}

void amy_bridge_seq_track_setup(uint8_t track, uint8_t type, uint16_t patch)
{
    if (track >= SEQ_TRK_COUNT) return;
    uint8_t synth = s_seq_trk_synth[track];
    s_seq_trk_type[track]  = type;
    s_seq_trk_owned[track] = (type != SEQ_TRACK_OFF);   /* take the bus share */
    s_seq_trk_probe[track] = 1;                         /* re-arm the readout */

    if (type == SEQ_TRACK_NOTES) {
        if (patch >= NUM_PATCHES) patch = 0;
        amy_event e = amy_default_event();
        e.synth        = synth;
        e.patch_number = patch;
        e.num_voices   = SEQ_TRK_VOICES;
        e.bus          = track;    /* this track's own mixer bus */
        amy_add_event(&e);
        seq_track_apply_volume(track);   /* bus gain follows the track fader */
        /* FIFO lands the sticky filter/pan right after the patch deltas. */
        seq_track_queue_tone(track);
        printf("[SEQ_TRK] T%u NOTES patch=%u synth=%u voices=%u bus=%.2f\n",
               (unsigned)track, (unsigned)patch, (unsigned)synth,
               (unsigned)SEQ_TRK_VOICES, (double)seq_track_bus_gain(track));
    } else {
        amy_event e = amy_default_event();
        e.synth    = synth;
        e.velocity = 0.0f;      /* all notes off */
        amy_add_event(&e);
        e = amy_default_event();
        e.synth      = synth;
        e.num_voices = 0;       /* release voices — osc-budget friendly */
        amy_add_event(&e);
        if (type == SEQ_TRACK_OFF) {
            /* Mode exit: hand the bus back at calibration (the track fader
             * must not colour the other modes), send the shared sampler
             * voices back to bus 0, which is where those modes expect to
             * find them, and give the per-track drum voices back. */
            bus_apply_volume(track, 1.0f);
            for (uint8_t v = 0; v < SAMPLER_VOICES; v++) {
                amy_event b = amy_default_event();
                b.osc = SAMPLER_OSC_BASE + v;
                b.bus = 0;
                amy_add_event(&b);
            }
            if (track > 0) {
                amy_event d = amy_default_event();
                d.synth    = (uint8_t)(SEQ_DRUM_SYNTH_BASE + track);
                d.velocity = 0.0f;       /* all notes off */
                amy_add_event(&d);
                d = amy_default_event();
                d.synth      = (uint8_t)(SEQ_DRUM_SYNTH_BASE + track);
                d.num_voices = 0;        /* release the voices */
                amy_add_event(&d);
            }
        }
        printf("[SEQ_TRK] T%u %s\n", (unsigned)track,
               type == SEQ_TRACK_OFF ? "OFF" : "SAMPLER");
    }
}

void amy_bridge_seq_track_kit(uint8_t track, const uint8_t *entries)
{
    if (track >= SEQ_TRK_COUNT || !entries) return;
    for (int i = 0; i < SEQ_TRK_KEYS; i++) {
        const uint8_t *p = &entries[i * 4];
        seq_trk_kit_t *k = &s_seq_trk_kit[track][i];
        k->kind = p[0];
        k->val  = (uint16_t)(p[1] | ((uint16_t)p[2] << 8));
        k->bank = p[3];
        if (k->kind == SEQ_KIT_WAV) {
            /* No loaded bank (0xFF) = assignment not playable yet; never
             * fall back to another bank (that would play the wrong file). */
            if (k->bank == 0xFF || k->bank >= SD_WAV_BANKS)
                k->kind = SEQ_KIT_NONE;
            if (k->val < 258 || k->val > 359) k->kind = SEQ_KIT_NONE;
        } else if (k->kind == SEQ_KIT_DRUM) {
            if (k->val > 127) k->kind = SEQ_KIT_NONE;
        } else {
            k->kind = SEQ_KIT_NONE;
        }
    }
    printf("[SEQ_TRK] T%u kit", (unsigned)track);
    for (int i = 0; i < SEQ_TRK_KEYS; i++)
        printf(" %u:%u/%02X", s_seq_trk_kit[track][i].kind,
               (unsigned)s_seq_trk_kit[track][i].val,
               s_seq_trk_kit[track][i].bank);
    printf("\n");
}

void amy_bridge_seq_track_note(uint8_t track, uint8_t on, uint8_t note,
                               uint8_t velocity)
{
    if (track >= SEQ_TRK_COUNT) return;

    if (s_seq_trk_type[track] == SEQ_TRACK_SAMPLER) {
        int key = (int)note - 60;
        if (key < 0 || key >= SEQ_TRK_KEYS) return;
        const seq_trk_kit_t *k = &s_seq_trk_kit[track][(uint8_t)key];
        if (k->kind == SEQ_KIT_WAV) {
            /* The voice renders into this track's bus, so its fader owns the
             * level — the raw captured velocity is passed through unchanged. */
            if (on) sampler_play_wav(k->bank, k->val, note, velocity,
                                     track, (uint8_t)key);
            else    sampler_stop_tag(track, (uint8_t)key);
        } else if (k->kind == SEQ_KIT_DRUM) {
            /* Each track has its own GM drum instrument on its own bus, so
             * the fader owns the level — the captured velocity is passed
             * through unchanged. */
            if (on) amy_bridge_seq_drum_note_on(track, (uint8_t)k->val,
                                               velocity);
        }
        return;
    }
    if (s_seq_trk_type[track] != SEQ_TRACK_NOTES) return;

    seq_trk_guard_arm(track, note, on && s_seq_trk_probe[track] == 1);

    amy_event e = amy_default_event();
    e.synth     = s_seq_trk_synth[track];
    e.midi_note = note;
    if (on) {
        e.velocity = (float)velocity / 127.0f;
        if (s_seq_trk_adsr_on[track]) {
            e.eg0_times[0]  = (uint32_t)(s_seq_trk_adsr[track][0] * 2000u / 127u);
            e.eg0_values[0] = 1.0f;
            e.eg0_times[1]  = (uint32_t)(s_seq_trk_adsr[track][1] * 3000u / 127u);
            e.eg0_values[1] = (float)s_seq_trk_adsr[track][2] / 127.0f;
            e.eg0_times[2]  = (uint32_t)(s_seq_trk_adsr[track][3] * 3000u / 127u);
            e.eg0_values[2] = 0.0f;
            e.bp_is_set[0]  = 1;
        }
    } else {
        e.velocity = 0.0f;
    }
    amy_add_event(&e);
}

/* ══════════ Drum Looper per-voice mixer ══════════
 * The looper has seven independent voices, but the GM drum kit lives on one
 * shared synth and AMY applies pan / detune per synth, not per note.  Each
 * voice therefore gets its own one-voice PCM drum instrument, so
 *   pan   → pan_coefs       (const, 0..1)
 *   pitch → logfreq_coefs   (const, semitones/12 ⇒ ×2^(semi/12))
 * are per voice.  The instruments are created lazily on the first hit. */
static void looper_voices_init(void)
{
    if (s_loop_fx_ready) return;
    s_loop_fx_ready = true;
    for (int v = 0; v < LOOPER_VOICE_COUNT; v++) s_loop_pan[v] = 0.5f;
}

static void looper_voice_ensure(uint8_t voice)
{
    if (voice >= LOOPER_VOICE_COUNT) return;
    looper_voices_init();
    uint8_t synth = (uint8_t)(LOOPER_VOICE_SYNTH_BASE + voice);
    if (instrument_number_exists(synth, NULL)) return;
    amy_event e = amy_default_event();
    e.synth          = synth;
    e.num_voices     = 1;             /* a drum voice retriggers itself */
    e.oscs_per_voice = 1;
    e.wave           = PCM;
    e.amp_coefs[COEF_CONST] = 5.0f;   /* same headroom as the other drum kits */
    /* No _SYNTH_FLAGS_MIDI_DRUMS: the note events below spell out the drum's
     * preset + a detuned base note themselves, and the flag would map that
     * (already shifted) note through the kit table a second time. */
    e.synth_flags = _SYNTH_FLAGS_IGNORE_NOTE_OFFS;
    amy_add_event(&e);
    /* Drums must never follow the global pitch bend. */
    e = amy_default_event();
    e.synth = synth;
    e.freq_coefs[COEF_BEND] = 0.0f;
    amy_add_event(&e);
    printf("[LOOPER] voice %u → synth %u\n", (unsigned)voice, (unsigned)synth);
}

void amy_bridge_looper_voice_fx(uint8_t voice, uint8_t pan, uint8_t pitch)
{
    if (voice == 0xFF) {              /* page ownership flag */
        s_loop_active = (pan != 0);
        printf("[LOOPER] FX %s\n", s_loop_active ? "ON" : "OFF");
        return;
    }
    if (voice >= LOOPER_VOICE_COUNT) return;
    looper_voice_ensure(voice);
    s_loop_pan[voice] = (float)pan / 127.0f;
    s_loop_semi[voice] = (int8_t)((int)pitch - 24);

    amy_event e = amy_default_event();
    e.synth = (uint8_t)(LOOPER_VOICE_SYNTH_BASE + voice);
    e.pan_coefs[COEF_CONST] = s_loop_pan[voice];
    amy_add_event(&e);
    printf("[LOOPER] voice %u pan=%u pitch=%d\n", (unsigned)voice,
           (unsigned)pan, (int)pitch - 24);
}

void amy_bridge_looper_note(uint8_t voice, uint8_t drum_note, uint8_t velocity)
{
    if (voice >= LOOPER_VOICE_COUNT) return;
    looper_voice_ensure(voice);
    amy_event e = amy_default_event();
    /* Translate the GM note into its PCM preset exactly like AMY's MIDI-drum
     * path does, then detune by shifting the preset's base note — a PCM
     * drum's pitch is the playback rate, so the shift is the pitch. */
    if (!setup_drum_event(&e, drum_note)) return;
    e.synth       = (uint8_t)(LOOPER_VOICE_SYNTH_BASE + voice);
    if (s_loop_semi[voice] != 0) e.midi_note += (float)s_loop_semi[voice];
    e.velocity    = (float)velocity / 127.0f;
    e.sequence[0] = -1;               /* immediate one-shot */
    amy_add_event(&e);
}

/** Track parameter write (USB/UART from Board A). */
void amy_bridge_seq_track_param(uint8_t track, uint8_t param, uint8_t value)
{
    if (track >= SEQ_TRK_COUNT) return;
    /* Volume is the one parameter that also applies to SAMPLER tracks (their
     * drums and WAV stabs share synths with the other tracks). */
    if (param == SEQ_TRK_PARAM_VOL) {
        s_seq_trk_vol[track] = value;
        seq_track_apply_volume(track);
        printf("[SEQ_TRK] T%u volume = %u (bus gain %.2f)\n",
               (unsigned)track, (unsigned)value,
               (double)seq_track_bus_gain(track));
        return;
    }
    if (s_seq_trk_type[track] != SEQ_TRACK_NOTES) {
        printf("[SEQ_TRK] T%u param %u ignored (sampler track)\n",
               (unsigned)track, (unsigned)param);
        return;
    }
    switch (param) {
    case SEQ_TRK_PARAM_ATK:
        s_seq_trk_adsr[track][0] = value;
        s_seq_trk_adsr_on[track] = true;
        break;
    case SEQ_TRK_PARAM_REL:
        s_seq_trk_adsr[track][3] = value;
        s_seq_trk_adsr_on[track] = true;
        break;
    case SEQ_TRK_PARAM_LPF:
        s_seq_trk_flt_val[track] = value;
        s_seq_trk_flt_hp[track]  = 0;
        seq_track_queue_tone(track);
        break;
    case SEQ_TRK_PARAM_HPF:
        s_seq_trk_flt_val[track] = value;
        s_seq_trk_flt_hp[track]  = 1;
        seq_track_queue_tone(track);
        break;
    case SEQ_TRK_PARAM_PAN:
        s_seq_trk_pan[track] = value;
        seq_track_queue_tone(track);
        break;
    default:
        break;   /* SEQ_TRK_PARAM_PITCH is applied by Board A */
    }
    printf("[SEQ_TRK] T%u param %u = %u\n", (unsigned)track,
           (unsigned)param, (unsigned)value);
}

/* ══════════ Slot patch sampler — WAV-as-patch (user patch 1024) ══════════
 * Alternative to the manual 4-voice streamer above: the slot's WAV is
 * decoded into a RAM PCM preset (PSRAM) and wrapped in user patch 1024 —
 * a single PCM osc whose freq tracks the pressed key from preset base
 * note 60, times the slot's stored base tune.  Assigning that patch to
 * a multi-voice synth makes AMY's standard allocator render every note
 * (true polyphony, voice stealing, envelopes) — our FILE (streamed)
 * presets keep ONE playback cursor per preset, RAM presets render with
 * a per-osc phase (see doc/wav_as_patch_study.md). */
#define PATCH_SAMPLER_SYNTH   3
#define PATCH_SAMPLER_PATCH   1024
#define PATCH_SAMPLER_VOICES  8
/* Alternating RAM preset pair: a load never overwrites a preset that
 * could still be referenced by a just-released voice (pcm_load() frees
 * the LL entry it replaces). */
static const uint16_t s_patch_presets[2] = { 260, 261 };
static uint8_t  s_patch_preset_idx = 0;
/* Longest WAV accepted for RAM load (frames per channel; 512k ≈ 11.9 s
 * mono @44.1k, ≈ 2 MB stereo).  Longer slots keep the streamed kit path. */
#define PATCH_SAMPLER_MAX_FRAMES 524288

static bool     s_patch_sampler_on   = false;
static uint16_t s_patch_sampler_slot = 0xFFFF;

/* Slot base tune: 2^(((base-60) + fine/100)/12) — same math the streamed
 * sampler applies per note-on (load_info.json is the source of truth). */
static float patch_slot_tune_mul(uint16_t slot)
{
    uint8_t pmode = 0;
    int16_t pbase = 60, pfine = 0;
    if (load_info_get_pitch(slot, &pmode, &pbase, &pfine)) {
        return exp2f(((float)(pbase - 60) + (float)pfine / 100.0f) / 12.0f);
    }
    return 1.0f;
}

/* Freq coefs of the PCM osc inside patch 1024: const carries the slot
 * tune, note tracks the pressed key from preset midinote 60, bend is
 * zeroed so the global pitch bend never transposes a sample. */
static void patch_set_freq_coefs(amy_event *e, float tune_mul)
{
    e->freq_coefs[COEF_CONST] = 440.0f * tune_mul;
    e->freq_coefs[COEF_NOTE]  = 1.0f;
    e->freq_coefs[COEF_BEND]  = 0.0f;
}

void amy_bridge_sample_patch_off(void)
{
    if (!s_patch_sampler_on) return;
    /* Release the synth's voices (instrument_release inside AMY). */
    amy_event r = amy_default_event();
    r.synth      = PATCH_SAMPLER_SYNTH;
    r.num_voices = 0;
    amy_add_event(&r);
    s_patch_sampler_on   = false;
    s_patch_sampler_slot = 0xFFFF;
    printf("[SAMPLE_PATCH] off\n");
}

int amy_bridge_sample_patch_arm(uint16_t slot)
{
    if (!load_info_ready()) {
        printf("[SAMPLE_PATCH] load info not ready \u2014 arm refused\n");
        return 0;
    }
    char filename[SD_MAX_FILENAME];
    if (!load_info_get_file(slot, filename, sizeof(filename))) {
        printf("[SAMPLE_PATCH] slot %u has no file record\n", (unsigned)slot);
        return 0;
    }

    /* 1. Open + parse the WAV (AMY's SD hooks; full path like the banks) */
    char path[128];
    snprintf(path, sizeof(path), "/sdcard/%s", filename);
    uint32_t handle = amy_global.config.amy_external_fopen_hook
                          ? amy_global.config.amy_external_fopen_hook(path, "rb")
                          : 0;
    if (handle == 0) {
        printf("[SAMPLE_PATCH] cannot open %s\n", path);
        return 0;
    }
    wave_info_t info = {0};
    uint32_t data_bytes = 0, data_offset = 0;
    if (!wave_parse_header(handle, &info, &data_bytes, &data_offset) ||
        info.channels == 0) {
        printf("[SAMPLE_PATCH] bad WAV %s\n", path);
        amy_global.config.amy_external_fclose_hook(handle);
        return 0;
    }
    uint32_t bytes_per_frame = (uint32_t)info.channels * info.bytes_per_sample;
    uint32_t total_frames = data_bytes / bytes_per_frame;

    /* 2. Trim range (frame indices, from the Waveform Trim editor) —
     * applied once at load time: the RAM preset holds only the range. */
    uint32_t trim_start = 0, trim_end = 0;
    load_info_get_trim(slot, &trim_start, &trim_end);
    if (trim_end == 0 || trim_end > total_frames) trim_end = total_frames;
    if (trim_start >= trim_end) trim_start = 0;
    uint32_t frames = trim_end - trim_start;
    if (frames == 0 || frames > PATCH_SAMPLER_MAX_FRAMES) {
        printf("[SAMPLE_PATCH] slot %u length %lu frames (max %u) — refused\n",
               (unsigned)slot, (unsigned long)frames,
               (unsigned)PATCH_SAMPLER_MAX_FRAMES);
        amy_global.config.amy_external_fclose_hook(handle);
        return 0;
    }

    /* 3. Stop the current patch sampler, then load into the alternate
     *    RAM preset (never the one that was just released). */
    amy_bridge_sample_patch_off();
    s_patch_preset_idx ^= 1;
    uint16_t preset = s_patch_presets[s_patch_preset_idx];

    int16_t *ram = pcm_load(preset, frames, info.sample_rate,
                            (uint8_t)info.channels, 60 /* C4 = native */, 0, 0);
    if (ram == NULL) {
        printf("[SAMPLE_PATCH] no PSRAM for %lu frames\n",
               (unsigned long)frames);
        amy_global.config.amy_external_fclose_hook(handle);
        return 0;
    }
    uint32_t bytes_from_start = data_bytes - trim_start * bytes_per_frame;
    amy_global.config.amy_external_fseek_hook(
        handle, data_offset + trim_start * bytes_per_frame);
    uint32_t bytes_remaining = bytes_from_start;
    uint32_t done = 0;
    while (done < frames) {
        uint32_t got = wave_read_pcm_frames_s16(
            handle, info.channels, info.bytes_per_sample, &bytes_remaining,
            ram + done * (uint32_t)info.channels, frames - done);
        if (got == 0) break;
        done += got;
    }
    amy_global.config.amy_external_fclose_hook(handle);
    if (done == 0) {
        pcm_unload_preset(preset);
        printf("[SAMPLE_PATCH] read failed %s\n", path);
        return 0;
    }
    if (done < frames) {   /* short read — silence the tail */
        memset(ram + done * (uint32_t)info.channels, 0,
               (frames - done) * (uint32_t)info.channels * sizeof(int16_t));
    }

    /* 4. (Re)define user patch 1024: one PCM osc reading the RAM preset */
    float tune_mul = patch_slot_tune_mul(slot);

    amy_event rst = amy_default_event();
    rst.patch_number = PATCH_SAMPLER_PATCH;
    rst.reset_osc    = RESET_PATCH;   /* handled immediately (amy_process_event) */
    amy_add_event(&rst);

    amy_event cfg = amy_default_event();
    cfg.patch_number = PATCH_SAMPLER_PATCH;
    cfg.osc          = 0;             /* voice-relative osc 0 */
    cfg.wave         = PCM_MIX;
    cfg.preset       = preset;
    patch_set_freq_coefs(&cfg, tune_mul);
    amy_add_event(&cfg);

    /* 5. Assign the patch to the dedicated synth — allocates the voices */
    amy_event ld = amy_default_event();
    ld.synth        = PATCH_SAMPLER_SYNTH;
    ld.num_voices   = PATCH_SAMPLER_VOICES;
    ld.patch_number = PATCH_SAMPLER_PATCH;
    amy_add_event(&ld);

    /* 6. The streamed sampler must not double-play */
    if (s_sampler_on) {
        sampler_stop_all();
        s_sampler_on = false;
    }

    s_patch_sampler_on   = true;
    s_patch_sampler_slot = slot;
    printf("[SAMPLE_PATCH] slot %u armed: %s rate=%lu ch=%u frames=%lu "
           "tune=x%.4f preset=%u synth=%u v=%u\n",
           (unsigned)slot, filename, (unsigned long)info.sample_rate,
           info.channels, (unsigned long)frames, (double)tune_mul,
           (unsigned)preset, (unsigned)PATCH_SAMPLER_SYNTH,
           (unsigned)PATCH_SAMPLER_VOICES);
    return 1;
}

void amy_bridge_sample_patch_update_tune(uint16_t slot)
{
    if (!s_patch_sampler_on || slot != s_patch_sampler_slot) return;
    float tune_mul = patch_slot_tune_mul(slot);
    /* Stored patch — used by the next arm ... */
    amy_event p = amy_default_event();
    p.patch_number = PATCH_SAMPLER_PATCH;
    p.osc          = 0;
    patch_set_freq_coefs(&p, tune_mul);
    amy_add_event(&p);
    /* ... and the live synth voices' oscs (heard immediately) */
    amy_event l = amy_default_event();
    l.synth = PATCH_SAMPLER_SYNTH;
    l.osc   = 0;
    patch_set_freq_coefs(&l, tune_mul);
    amy_add_event(&l);
    printf("[SAMPLE_PATCH] tune slot %u → x%.4f (live)\n",
           (unsigned)slot, (double)tune_mul);
}

void amy_bridge_note_on(uint8_t note, uint8_t velocity)
{
    /* MIDI / USB Out: every note the engine plays leaves the board too. */
    midi_out_note_on(note, velocity);
    if (s_patch_sampler_on) {
        /* WAV-as-patch: every key allocates one of the synth's voices —
         * AMY renders each note independently (true polyphony). */
        amy_event pe = amy_default_event();
        pe.synth     = PATCH_SAMPLER_SYNTH;
        pe.midi_note = note;   /* preset midinote 60 → C4 = tuned base */
        pe.velocity  = (float)velocity / 127.0f;
        amy_add_event(&pe);
        return;
    }
    if (s_sampler_on) {
        sampler_note_on(note, velocity);
        return;
    }
    amy_event e = amy_default_event();
    e.synth    = s_active_synth;
    e.midi_note = note;  /* standard MIDI — AMY patches are tuned to note 60 = C4 */
    e.velocity  = (float)velocity / 127.0f;
    if (s_adsr_active) {
        /* Amp envelope (eg0): attack -> 1.0, decay -> sustain, release -> 0 */
        e.eg0_times[0]  = (uint32_t)(s_adsr[0] * 2000u / 127u);
        e.eg0_values[0] = 1.0f;
        e.eg0_times[1]  = (uint32_t)(s_adsr[1] * 3000u / 127u);
        e.eg0_values[1] = (float)s_adsr[2] / 127.0f;
        e.eg0_times[2]  = (uint32_t)(s_adsr[3] * 3000u / 127u);
        e.eg0_values[2] = 0.0f;
        e.bp_is_set[0]  = 1;
    }
    amy_add_event(&e);

    /* Voice (re)allocation must never lose the sticky filter settings —
     * the event queue is FIFO, so this lands right after the note-on's
     * patch deltas for the (possibly fresh) voice. */
    flt_queue_event();
    part_pan_send();
}

void amy_bridge_note_off(uint8_t note)
{
    midi_out_note_off(note, 0);
    if (s_patch_sampler_on) {
        amy_event pe = amy_default_event();
        pe.synth     = PATCH_SAMPLER_SYNTH;
        pe.midi_note = note;
        pe.velocity  = 0.0f;
        amy_add_event(&pe);
        return;
    }
    if (s_sampler_on) {
        sampler_note_off(note);   /* release cuts the one-shot */
        return;
    }
    amy_event e = amy_default_event();
    e.synth    = s_active_synth;
    e.midi_note = note;  /* match note_on */
    e.velocity  = 0.0f;
    amy_add_event(&e);
}

static void sound_fx_apply(uint16_t fx_id);

/** Load a factory patch onto the melodic synth (Free Play, SFX browser,
 *  Settings previews).  Another page's instrument, so the sequencer's bus
 *  faders step aside first. */
void amy_bridge_set_sound_fx(uint16_t fx_id)
{
    seq_track_buses_release();
    sound_fx_apply(fx_id);
}

static void sound_fx_apply(uint16_t fx_id)
{
    if (fx_id >= NUM_PATCHES) fx_id = 0;
    s_last_fx = fx_id;   /* remembered so ALL_NOTES_OFF can re-apply it */

    /* A factory patch must take the keyboard back.  WAV-as-patch routes every
     * note to its own synth (PATCH_SAMPLER_SYNTH), and leaving that armed
     * made the newly selected patch silent — the notes never reached it. */
    if (s_patch_sampler_on) {
        amy_event rel = amy_default_event();
        rel.synth = PATCH_SAMPLER_SYNTH;
        rel.num_voices = 0;
        amy_add_event(&rel);
        s_patch_sampler_on = false;
    }

    uint8_t  amy_synth;
    uint8_t  num_voices;
    uint16_t patch_number = fx_id;

    /* Range-based mapping to AMY synth engines */
    if (fx_id < 128) {
        /* Juno-6 patches (0-127) — 5 oscs/voice, 4 voices */
        amy_synth  = 1;
        num_voices = 4;
    } else if (fx_id < 256) {
        /* DX7 FM patches (128-255) */
        amy_synth  = 2;
        num_voices = 4;
    } else if (fx_id == 256) {
        /* dpwe piano — patch 256 configures INTERP_PARTIALS itself, at 25
         * oscillators per voice, and 25 partials is expensive per voice.
         *
         * Five voices (125 oscs) were tried and do fit the oscillator map,
         * but not the clock: measured 5048-5283 us of the 5333 us block with
         * nothing else running (94-99 %), i.e. ~40 us per oscillator.  Any SD
         * read or servo seek then starves the DAC (measured 116-180 blocks/s,
         * audible stutter).  Four voices measures 3430 us with five keys held
         * (64 %), which is the configuration that plays.  More polyphony needs
         * fewer partials per voice, not a bigger oscillator budget. */
        amy_synth  = 0;
        num_voices = 4;
    } else {
        /* 257: amyboard default */
        amy_synth  = 0;
        num_voices = 4;
    }
    /* Default startup allocates synths 0, 1, and 2 simultaneously. Release
     * every inactive melodic synth so the four-voice piano (100 oscs) fits
     * alongside the six one-osc drum voices within the 120-osc budget. */
    static const uint8_t melodic_synths[] = { 0, 1, 2 };
    for (uint8_t synth : melodic_synths) {
        if (synth == amy_synth) continue;
        amy_event release = amy_default_event();
        release.synth = synth;
        release.num_voices = 0;
        amy_add_event(&release);
    }
    s_active_synth = amy_synth;

    amy_event e = amy_default_event();
    e.synth        = amy_synth;
    e.patch_number = patch_number;
    e.num_voices   = num_voices;
    amy_add_event(&e);

    printf("[AMY_BRIDGE] FX %d → synth=%d patch=%d voices=%d (%s)\n",
           fx_id, amy_synth, patch_number, num_voices, s_patch_name(fx_id));
}

void amy_bridge_stop_samples(void)
{
    for (uint8_t deck = 0; deck < DJ_DECK_COUNT; deck++) {
        if (s_dj_loaded[deck]) amy_bridge_dj_transport(deck, false);
    }
    amy_bridge_all_notes_off();
}

void amy_bridge_all_notes_off(void)
{
    printf("[ALL_OFF] patch_smp=%d smp=%d active=%u fx=%u\n",
           (int)s_patch_sampler_on, (int)s_sampler_on,
           (unsigned)s_active_synth, (unsigned)s_last_fx);
    sampler_stop_all();

    /* 1) Synth-wide all-notes-off to every existing synth (the four
     * sequencer track synths included).  This releases every voice the
     * instrument layer still tracks AND resets its forgotten-note pool.
     * (Per-note sweeps are NOT equivalent — the re-onset/steal
     * bookkeeping can absorb them without releasing.) */
    static const uint8_t s_all_synths[8] = {
        0, 1, 2, PATCH_SAMPLER_SYNTH, 4, 5, 6, 7
    };
    for (int i = 0; i < 8; i++) {
        if (!instrument_number_exists(s_all_synths[i], NULL)) continue;
        amy_event e = amy_default_event();
        e.synth    = s_all_synths[i];
        e.velocity = 0.0f;            /* no midi_note -> all-notes-off */
        amy_add_event(&e);
    }

    /* 2) Hard kill: release + re-instantiate the melodic synths.  This is
     * the only thing that stops a "lost voice" (audio still sounding but
     * no longer tracked — a per-note or even synth-wide note-off can then
     * never match it).  Observed as a constant VU tone after STOP. */
    if (s_patch_sampler_on) {
        /* Re-load patch 1024 onto synth 3 — the decoded PCM preset is
         * still in RAM, so the sampler is immediately playable again. */
        amy_event r = amy_default_event();
        r.synth      = PATCH_SAMPLER_SYNTH;
        r.num_voices = 0;
        amy_add_event(&r);
        amy_event ld = amy_default_event();
        ld.synth        = PATCH_SAMPLER_SYNTH;
        ld.num_voices   = PATCH_SAMPLER_VOICES;
        ld.patch_number = PATCH_SAMPLER_PATCH;
        amy_add_event(&ld);
    } else {
        /* Factory patch: release then re-apply the active FX. */
        for (uint8_t s = 0; s < 3; s++) {
            if (!instrument_number_exists(s, NULL)) continue;
            amy_event r = amy_default_event();
            r.synth      = s;
            r.num_voices = 0;
            amy_add_event(&r);
        }
        if (s_last_fx <= 257) {
            sound_fx_apply(s_last_fx);   /* replay, not a page takeover */
        }
    }
}

void amy_bridge_set_volume(uint8_t volume)
{
    /* Diagnostic/service hook (PARAM_VOLUME).  Maps the 0–127 wire value
     * onto the engine's calibrated range (AMY multiplies by 0.1 internally)
     * so a "max" command lands exactly on calibration and can never push a
     * bus past the chosen headroom.  All four synth buses plus the deck bus
     * are written, so the sequencer's per-track faders stay relative to this
     * master. */
    s_master_frac = (float)volume / 127.0f;
    for (uint8_t bus = 0; bus < SEQ_TRK_COUNT; bus++) {
        /* A bus a sequencer track drives keeps that track's fader (and the
         * ensemble share).  A bus the sequencer has handed back — or never
         * took — runs at calibration: a leftover track fader (a muted track
         * sits at zero) must never colour the other pages, which put their
         * single instrument on bus 0. */
        bus_apply_volume(bus, s_seq_trk_owned[bus] ? seq_trk_frac(bus) : 1.0f);
    }
    /* The deck's bus is never a track bus, so it always runs at its own
     * calibration, scaled by the master and its source gain. */
    deck_bus_apply_volume();
}

void amy_bridge_set_source_gain(uint8_t source, uint16_t gain_q15)
{
    if (gain_q15 > 0x7FFFu) gain_q15 = 0x7FFFu;
    const float gain = (float)gain_q15 / 32767.0f;
    if (source == SRC_GAIN_SYNTH) {
        s_synth_gain = gain;
        amy_bridge_refresh_synth_buses();
    } else if (source == SRC_GAIN_DECK) {
        s_deck_gain = gain;
        deck_bus_apply_volume();
    }
}

/* The host's pan, on every voice of the melodic synth.  Re-sent after each
 * note-on, as the filter is, so a voice a patch change just rebuilt has it.
 * Not sent at all until a pan other than centre has been asked for, so the
 * patches keep their own panning. */
static void part_pan_send(void)
{
    if (!s_part_pan_touched) return;
    amy_event e = amy_default_event();
    e.synth = s_active_synth;
    e.pan_coefs[COEF_CONST] = part_mix_pan(s_part_pan);
    amy_add_event(&e);
}

void amy_bridge_set_part(uint8_t param, uint8_t value)
{
    static uint8_t volume = 127, expression = 127;
    switch (param) {
    case PARAM_PART_VOLUME:     volume = value & 0x7F;     break;
    case PARAM_PART_EXPRESSION: expression = value & 0x7F; break;
    case PARAM_PART_PAN:
        s_part_pan = value & 0x7F;
        if (s_part_pan != 64) s_part_pan_touched = true;
        part_pan_send();
        if (s_part_pan == 64) s_part_pan_touched = false;   /* centred again */
        return;
    default:
        return;
    }
    s_part_gain = part_mix_gain(volume, expression);
    bus_apply_volume(0, s_seq_trk_owned[0] ? seq_trk_frac(0) : 1.0f);
}

void amy_bridge_set_sustain(bool on)
{
    amy_event e = amy_default_event();
    e.synth = s_active_synth;
    e.pedal = on ? 1 : 0;
    amy_add_event(&e);
}

void amy_bridge_set_octave(int8_t octave)
{
    /* Pitch bend: +/- octaves mapped to +/- 12 semitones per octave */
    float bend = (float)octave * 12.0f;
    s_vib_oct_semi  = bend;                       /* vibrato rides on top */
    s_vib_base_semi = s_vib_oct_semi + s_vib_man_semi;
    bend_send(s_vib_base_semi);                   /* keeps the wheel's bend */
    printf("[AMY_BRIDGE] global pitch bend → %+.0f st (%d oct)\n",
           (double)bend, (int)octave);
}

void amy_bridge_pitch_bend(uint8_t lo, uint8_t hi)
{
    /* 14-bit pitch bend: 0..16383, centre 8192 → ±2 semitones */
    int32_t raw  = (int32_t)(((uint16_t)hi << 7) | (uint16_t)lo);
    float   bend = (float)(raw - 8192) / 4096.0f;
    s_vib_man_semi  = bend;                       /* vibrato rides on top */
    s_vib_base_semi = s_vib_oct_semi + s_vib_man_semi;
    bend_send(s_vib_base_semi);                   /* keeps the octave shift */
}

esp_err_t amy_bridge_dj_load(uint8_t deck, const char *filename)
{
    if (deck >= DJ_DECK_COUNT || !filename) return ESP_ERR_INVALID_ARG;

    dj_reset_deck(deck);
    s_dj_loaded[deck] = false;
    s_dj_shaft_us[deck] = 0;
    s_dj_shaft_angle[deck] = 0.0f;
    s_dj_shaft_vel[deck] = 0.0f;
    s_dj_shaft_motion_us[deck] = 0;
    s_dj_shaft_sign[deck] = 1;
    s_dj_shaft_rate_pm[deck] = 0;
    s_dj_disc_cdeg[deck] = 0;
    s_dj_disc_anchor_frame[deck] = 0;
    s_dj_disc_anchor_pending[deck] = false;
    s_dj_last_seek_us[deck] = 0;
    vTaskDelay(pdMS_TO_TICKS(2 * 1000 * AMY_BLOCK_SIZE / AMY_SAMPLE_RATE + 1));
    esp_err_t ret = sd_card_load_dj_wav(filename, deck);
    if (ret != ESP_OK) return ret;

    amy_event event = amy_default_event();
    dj_configure_deck_event(&event, deck);
    amy_add_event(&event);
    dj_deck_route_bus(deck);
    s_dj_loaded[deck] = true;
    return ESP_OK;
}

void amy_bridge_dj_transport(uint8_t deck, bool playing)
{
    if (deck >= DJ_DECK_COUNT) return;
    if (!playing) {
        printf("[DJDBG] d%u transport OFF\n", deck);
        s_dj_rate_parked[deck] = false;
        s_dj_disc_anchor_pending[deck] = false;
        s_dj_stop_align_pending[deck] = false;
        dj_deck_stop(deck);
        return;
    }
    if (!s_dj_loaded[deck]) return;

    uint32_t current = 0, total = 0;
    uint16_t preset = sd_card_get_wav_preset(deck);
    if (pcm_get_file_progress(preset, &current, &total, NULL) &&
        total > 0 && current >= total) {
        pcm_seek_file_preset(preset, 0);
        current = 0;
    }
    /* Anchor the disc-angle mapping at wherever this play-through starts.
     * Re-latched lazily at the first position report (see
     * amy_bridge_dj_apply_position): Board A starts reporting travel only
     * after its 0.7 s start grace, so anchoring here would leave the whole
     * grace window uncounted and yank the stream on the first servo check. */
    s_dj_disc_anchor_frame[deck] = current;
    s_dj_disc_cdeg[deck] = 0;
    s_dj_disc_anchor_pending[deck] = true;
    s_dj_last_seek_us[deck] = 0;
    printf("[DJDBG] d%u transport ON anchor=%lu bus=%d\n", deck,
           (unsigned long)current, AMY_DJ_DECK_BUS);
    dj_reset_deck(deck);
    /* The reset above is a queued delta; until the render task has played it
     * the deck osc may still be rendering from the stream buffer.  Priming
     * writes the half that the render path reads, so wait (a few ms at most)
     * for the osc to leave SYNTH_AUDIBLE before touching the buffer. */
    for (int i = 0; i < 50 && dj_deck_is_audible(deck); i++) {
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    /* Load the first half-buffer here, before the deck is audible: the render
     * task then starts covered instead of doing synchronous SD reads inside
     * its 5.33 ms budget until the first prefetch arrives. */
    pcm_prime_file_stream(preset, current);
    amy_event event = amy_default_event();
    event.time = amy_sysclock() + 1;
    dj_configure_deck_event(&event, deck);
    event.velocity = 1.0f;
    amy_add_event(&event);
    /* dj_reset_deck() left the per-oscillator transport gate closed; open it
     * so render_pcm ramps the first block in over 30 ms instead of stepping. */
    pcm_osc_gate_open(DJ_DECK_OSC_BASE + deck, true);
    dj_deck_route_bus(deck);
    s_dj_rate_parked[deck] = false;
    s_dj_playing[deck] = true;
    s_dj_coasting[deck] = false;
    s_dj_start_us[deck] = esp_timer_get_time();
    s_dj_trim_permille[deck] = 0;
    s_dj_last_trim_us[deck] = 0;
}

/* Re-latch the disc→file mapping at the current frame.  Used when the deck is
 * left playing in the background and then re-attached: the stream advanced
 * while the platter did not, so the old anchor would read as a huge position
 * error.  Nothing is reset, so the audio is untouched. */
void amy_bridge_dj_reanchor(uint8_t deck)
{
    if (deck >= DJ_DECK_COUNT || !s_dj_loaded[deck]) return;
    uint32_t current = 0, total = 0;
    uint16_t preset = sd_card_get_wav_preset(deck);
    if (!pcm_get_file_progress(preset, &current, &total, NULL)) return;
    s_dj_disc_anchor_frame[deck] = current;
    s_dj_disc_cdeg[deck] = 0;
    s_dj_disc_anchor_pending[deck] = true;
    s_dj_stop_align_pending[deck] = false;
    s_dj_last_seek_us[deck] = 0;
    s_dj_trim_permille[deck] = 0;
    s_dj_last_trim_us[deck] = 0;
    printf("[DJDBG] d%u re-anchor @%lu\n", deck, (unsigned long)current);
}

void amy_bridge_dj_set_mix(uint8_t param, uint8_t value)
{
    if (value > 100) value = 100;
    if (param == 0) {
        s_dj_crossfader = value;
        dj_apply_deck_gain(0);
        dj_apply_deck_gain(1);
    } else if (param == 1) {
        s_dj_master = value;
        dj_apply_deck_gain(0);
        dj_apply_deck_gain(1);
    } else if (param == 2) {
        float tilt_db = ((float)value - 50.0f) * 0.18f;
        amy_event event = amy_default_event();
        event.bus = AMY_DJ_DECK_BUS;
        event.eq_l = -tilt_db;
        event.eq_m = 0.0f;
        event.eq_h = tilt_db;
        amy_add_event(&event);
    }
}

void amy_bridge_dj_scrub(uint8_t deck, int16_t delta_centidegrees)
{
    if (deck >= DJ_DECK_COUNT || !s_dj_loaded[deck] || delta_centidegrees == 0) return;
    uint32_t current = 0, total = 0, sample_rate = 0;
    uint16_t preset = sd_card_get_wav_preset(deck);
    if (!pcm_get_file_progress(preset, &current, &total, &sample_rate)) return;
    int64_t delta_frames = ((int64_t)delta_centidegrees * sample_rate) / 20000LL;
    int64_t target = (int64_t)current + delta_frames;
    if (target < 0) target = 0;
    if (target > total) target = total;
    pcm_seek_file_preset(preset, (uint32_t)target);
}

/* AMY's COEF_CONST freq coef is in Hz and is turned into log2(f/440) of extra
 * playback ratio; the PCM player multiplies its native sample rate by
 * 2^logfreq, so f = 440 * rate yields exactly `rate` x playback.  Speed only:
 * the sign of the motion is carried by pcm_set_file_direction().
 *
 * Zero is special-cased: AMY's logfreq_of_freq(0) returns 0 (the 440 Hz
 * reference), so a 0 Hz coef is not "stopped" but exactly rate x1.0 — the
 * parked deck kept reading the file (silently, gain faded to 0) and the
 * elapsed time ran on after pause.  A tiny frequency pins the read head:
 * logfreq -20 is x1e-6, ~0.05 frames/s. */
#define DJ_FROZEN_RATE 1e-6f
static void dj_apply_rate(uint8_t deck, int16_t rate_permille)
{
    amy_event event = amy_default_event();
    event.osc = DJ_DECK_OSC_BASE + deck;
    float rate = (float)rate_permille / 1000.0f;
    if (rate == 0.0f) rate = DJ_FROZEN_RATE;
    event.freq_coefs[COEF_CONST] = 440.0f * rate;
    amy_add_event(&event);
}

/* Commanded speed plus the servo trim. */
static void dj_apply_trimmed_rate(uint8_t deck)
{
    const int16_t limit = dj_rate_limit_for_deck(deck, s_dj_direction[deck]);
    int32_t eff = (int32_t)s_dj_rate_permille[deck] + s_dj_trim_permille[deck];
    if (eff < 1) eff = 1;
    const int32_t ceiling = (s_dj_rate_permille[deck] >= limit)
                                ? limit : limit + DJ_POS_TRIM_MAX_PERMILLE;
    if (eff > ceiling) eff = ceiling;
    dj_apply_rate(deck, (int16_t)eff);
}

/* 200° of platter travel = 1 s of audio, in whole centidegrees.  The running
 * travel total is an integer so the mapping is exact and reversible. */
static int64_t dj_disc_cdeg_to_frames(int64_t cdeg, uint32_t sample_rate)
{
    const bool neg = (cdeg < 0);
    uint64_t mag = neg ? (uint64_t)(-cdeg) : (uint64_t)cdeg;
    uint64_t frames = (mag * (uint64_t)sample_rate + 10000ULL) / 20000ULL;
    return neg ? -(int64_t)frames : (int64_t)frames;
}

/* Where the disc says the stream should be, and where it actually is.  Returns
 * false until the disc mapping has been latched for this transport. */
static bool dj_disc_expected_frame(uint8_t deck, uint32_t *expected_out,
                                   uint32_t *current_out, uint32_t *total_out,
                                   uint32_t *sample_rate_out)
{
    if (deck >= DJ_DECK_COUNT || s_dj_disc_anchor_pending[deck]) return false;
    uint32_t current = 0, total = 0, sample_rate = 0;
    uint16_t preset = sd_card_get_wav_preset(deck);
    if (!pcm_get_file_progress(preset, &current, &total, &sample_rate) ||
        sample_rate == 0 || total == 0) {
        return false;
    }
    int64_t expected = (int64_t)s_dj_disc_anchor_frame[deck] +
                       dj_disc_cdeg_to_frames(s_dj_disc_cdeg[deck], sample_rate);
    if (expected < 0) expected = 0;
    if (expected > (int64_t)total) expected = (int64_t)total;
    if (expected_out) *expected_out = (uint32_t)expected;
    if (current_out) *current_out = current;
    if (total_out) *total_out = total;
    if (sample_rate_out) *sample_rate_out = sample_rate;
    return true;
}

/* Error above which a seek is preferred over a rate trim (~20 ms of audio). */
static uint32_t dj_seek_threshold(uint32_t sample_rate)
{
    uint32_t threshold = sample_rate / DJ_POS_SEEK_DIVISOR;
    if (threshold < DJ_POS_SEEK_MIN_FRAMES) {
        threshold = DJ_POS_SEEK_MIN_FRAMES;
    }
    return threshold;
}

/* Jump the streamed file to the exact frame the disc position maps to.  With
 * allow_uncached=false this only moves the play head inside an already-loaded
 * RAM window (zero SD I/O), so fast scratches never stall the DAC. */
static bool dj_align_stream_to_disc(uint8_t deck, uint32_t min_error_frames,
                                    bool allow_uncached)
{
    if (deck >= DJ_DECK_COUNT || !s_dj_loaded[deck]) return false;
    uint32_t expected = 0, current = 0;
    if (!dj_disc_expected_frame(deck, &expected, &current, NULL, NULL)) {
        return false;
    }
    int64_t err = (int64_t)expected - (int64_t)current;
    if (err < 0) err = -err;
    if (err < (int64_t)min_error_frames) return false;
    uint16_t preset = sd_card_get_wav_preset(deck);
    if (!allow_uncached && !pcm_file_frame_cached(preset, expected)) {
        return false;
    }
    pcm_seek_file_preset(preset, expected);
    s_dj_last_seek_us[deck] = esp_timer_get_time();
    return true;
}

/* Runs on the shaft-frame task every ~2 ms (same task as the position servo,
 * so no cross-task state race).  Lands a parked deck's read head on the held
 * cue once the 30 ms gate fade has reached silence. */
static void amy_bridge_dj_service(void)
{
    for (uint8_t deck = 0; deck < DJ_DECK_COUNT; ++deck) {
        if (!s_dj_stop_align_pending[deck]) continue;
        if (s_dj_playing[deck]) {
            s_dj_stop_align_pending[deck] = false;
            continue;
        }
        const uint16_t osc = DJ_DECK_OSC_BASE + deck;
        if (!pcm_osc_gate_is_closed(osc)) continue;
        s_dj_stop_align_pending[deck] = false;
        dj_align_stream_to_disc(deck, DJ_CUE_ALIGN_MIN_FRAMES, true);
    }
}

/* True while the deck's oscillator is actually rendering.  A reverse scrub
 * that runs into frame 0 stops the oscillator without clearing the deck's
 * play state, so a later forward rate has to re-trigger it. */
static bool dj_deck_is_audible(uint8_t deck)
{
    uint16_t osc = DJ_DECK_OSC_BASE + deck;
    return synth[osc] != NULL && synth[osc]->status == SYNTH_AUDIBLE;
}

/* Stop the deck without cutting the waveform.  The oscillator is gated to
 * silence over 30 ms and then left alive (holding its read position) instead
 * of being reset: the reset is deferred to the next transport start, where it
 * is already silent and therefore inaudible.  Resetting here is what clicked
 * whenever a scrub settled or a deck was paused mid-sample. */
static void dj_deck_stop(uint8_t deck)
{
    const uint16_t osc = DJ_DECK_OSC_BASE + deck;
    if (!dj_deck_is_audible(deck)) {
        dj_reset_deck(deck);
        return;
    }
    pcm_osc_gate_open(osc, false);
    dj_apply_rate(deck, 0);              /* freeze the read position */
    s_dj_playing[deck]       = false;
    s_dj_rate_parked[deck]   = false;
    s_dj_rate_permille[deck] = 0;
    s_dj_trim_permille[deck] = 0;
    s_dj_last_trim_us[deck]  = 0;
    s_dj_coasting[deck]      = false;
}

/* Resume a deck that was parked at rate 0 while its oscillator was still
 * alive (gated to zero, oscillator not reset).  The frozen play head and the
 * buffered stream chunk are still valid, so nothing is reset and no SD read
 * is done: the gate ramps back in over 30 ms. */
static void dj_deck_resume(uint8_t deck, int16_t rate_permille)
{
    uint32_t current = 0, total = 0;
    uint16_t preset = sd_card_get_wav_preset(deck);
    const uint16_t osc = DJ_DECK_OSC_BASE + deck;
    /* The disc may have moved while the deck was parked (or the stream may
     * have stopped a few blocks away from the disc mapping).  Re-align the
     * read head to the platter while the gate is still closed; if this is a
     * quick stop/play before the fade finished, skip the seek so the residual
     * audio cannot step.  The position servo corrects any small remainder. */
    const bool silent = pcm_osc_gate_is_closed(osc);
    if (silent) {
        dj_align_stream_to_disc(deck, DJ_CUE_ALIGN_MIN_FRAMES, true);
        if (pcm_get_file_progress(preset, &current, &total, NULL)) {
            /* A pause keeps the forward chunk valid, so this is usually a
             * no-op.  Resuming after a reverse scrub does not: prime the
             * forward half here, while the deck is still silent, instead of
             * letting the render task discover it with synchronous SD reads
             * (tens of ms each).  A reverse resume has no forward chunk to
             * prime — its render path fetches a reversed window on the block
             * after the resume. */
            if (s_dj_direction[deck] > 0 &&
                !pcm_file_stream_covers(preset, current)) {
                pcm_prime_file_stream(preset, current);
            }
        }
    }
    s_dj_stop_align_pending[deck] = false;
    amy_event event = amy_default_event();
    event.osc = osc;
    /* A note-on (velocity > 0) restarts the envelope clock; the stream state
     * and read position are preserved. */
    event.velocity = 1.0f;
    amy_add_event(&event);
    pcm_osc_gate_open(osc, true);
    s_dj_rate_permille[deck] = rate_permille;
    s_dj_trim_permille[deck] = 0;
    s_dj_last_trim_us[deck] = 0;
    dj_apply_rate(deck, rate_permille);
    s_dj_rate_parked[deck] = false;
    s_dj_playing[deck] = true;
    s_dj_coasting[deck] = true;
    s_dj_start_us[deck] = esp_timer_get_time();
}

void amy_bridge_dj_set_rate(uint8_t deck, int16_t rate_permille)
{
    if (deck >= DJ_DECK_COUNT || !s_dj_loaded[deck]) return;
    /* Keeps the platter policy's send gate in step with explicit rate
     * commands too (start/stop/background play). */
    s_dj_shaft_rate_pm[deck] = rate_permille;

    int8_t direction = (rate_permille < 0) ? -1 : 1;
    int16_t speed = (rate_permille < 0) ? (int16_t)(-rate_permille) : rate_permille;
    const int16_t limit = dj_rate_limit_for_deck(deck, direction);
    if (speed > limit) speed = limit;

    if (speed == 0) {
        /* Platter stopped: freeze the audio, keep the file position.  A later
         * non-zero rate resumes from exactly there. */
        if (s_dj_playing[deck]) {
            s_dj_rate_permille[deck] = 0;
            amy_bridge_dj_transport(deck, false);
            s_dj_rate_parked[deck] = true;   /* scratch zero-crossing */
            /* Land the read head exactly on the platter's cue once the 30 ms
             * gate fade has reached silence; amy_bridge_dj_service() does the
             * align then, so it cannot step while audio is still audible. */
            s_dj_stop_align_pending[deck] = true;
        }
        return;
    }

    uint16_t preset = sd_card_get_wav_preset(deck);
    /* Hysteresis: ignore a direction change while the platter is only creeping
     * (velocity noise on the settling disc). */
    int8_t want_direction = direction;
    const int16_t engage_permille = s_dj_coasting[deck]
        ? DJ_DIRECTION_ENGAGE_COASTING_PERMILLE : DJ_DIRECTION_ENGAGE_PERMILLE;
    bool dir_flipped = false;
    if (speed < engage_permille) want_direction = s_dj_direction[deck];
    if (want_direction != s_dj_direction[deck]) {
        /* The platter travel mapping is anchored to the transport, not to
         * the direction, so a turnaround keeps accumulating signed travel.
         * Re-align the stream at the turnaround so the reverse leg starts
         * from the exact frame the disc is at. */
        s_dj_direction[deck] = want_direction;
        s_dj_trim_permille[deck] = 0;
        s_dj_last_trim_us[deck] = 0;
        s_dj_last_dir_flip_us[deck] = esp_timer_get_time();
        dir_flipped = true;
        printf("[DJDBG] d%u direction -> %s (rate=%d)\n", deck,
               want_direction < 0 ? "REV" : "FWD", (int)rate_permille);
    }
    pcm_set_file_direction(preset, s_dj_direction[deck]);
    if (dir_flipped && (s_dj_playing[deck] || s_dj_rate_parked[deck])) {
        uint32_t sample_rate = 0;
        pcm_get_file_progress(preset, NULL, NULL, &sample_rate);
        /* Only a cached (zero-I/O) correction is allowed at a turnaround;
         * an un-buffered seek is deferred until the scratch settles. */
        dj_align_stream_to_disc(deck, sample_rate
            ? dj_seek_threshold(sample_rate) : DJ_POS_SEEK_MIN_FRAMES, false);
    }

    /* An explicitly stopped deck stays stopped — only a transport command may
     * restart it — but one parked at rate 0 (platter settled, scratch
     * zero-crossing) resumes on the next non-zero rate. */
    if (!s_dj_playing[deck] && !s_dj_rate_parked[deck]) return;
    const int64_t now_us = esp_timer_get_time();
    const bool audible = dj_deck_is_audible(deck);
    /* The deck's start/resume deltas take a block or two to run; a rate report
     * arriving in that window must not look like a dead osc. */
    const bool settling =
        (now_us - s_dj_start_us[deck]) < DJ_START_SETTLE_US;
    if (!s_dj_playing[deck] || (!audible && !settling)) {
        /* Paced: a deck that keeps falling silent would otherwise restart on
         * every 20 Hz rate report, which is itself a stream of clicks. */
        if (now_us - s_dj_last_retrigger_us[deck] < DJ_DECK_RETRIGGER_MIN_US) return;
        s_dj_last_retrigger_us[deck] = now_us;
        if (!s_dj_playing[deck] && audible) {
            /* Parked deck, osc still alive: resume in place.  A full
             * transport() reset clicked and its synchronous SD prime stalled
             * the render task for tens of ms (and raced its stream buffer). */
            printf("[DJDBG] d%u resume rate=%d\n", deck, (int)speed);
            dj_deck_resume(deck, speed);
        } else {
            printf("[DJDBG] d%u re-trigger rate=%d\n", deck, (int)speed);
            amy_bridge_dj_transport(deck, true);
            s_dj_trim_permille[deck] = 0;
            s_dj_last_trim_us[deck] = 0;
            s_dj_rate_permille[deck] = speed;
            dj_apply_rate(deck, speed);
        }
        return;
    }
    if (speed != s_dj_rate_permille[deck] || dir_flipped) {
        s_dj_rate_permille[deck] = speed;
        dj_apply_trimmed_rate(deck);
    }
}

/* Raw platter shaft frame relayed from Board B via Board A (CMD_DJ_SHAFT):
 * absolute angle (degrees) and the FOC observer's rate (deg/s), every ~2 ms
 * while the platter is in control of the deck.  This is the platter-follow
 * policy: velocity blend, deg/s → rate, the stop dwell/crawl, and the disc
 * travel that the position servo turns into file frames. */
void amy_bridge_dj_shaft(uint8_t deck, float angle_deg, float rate_deg_s)
{
    if (deck >= DJ_DECK_COUNT || !s_dj_loaded[deck]) return;
    amy_bridge_dj_service();
    const int64_t now_us = esp_timer_get_time();
    float delta = angle_deg - s_dj_shaft_angle[deck];
    if (delta > 180.0f) delta -= 360.0f;
    if (delta < -180.0f) delta += 360.0f;
    const int64_t dt_us = now_us - s_dj_shaft_us[deck];
    /* Board A only relays while the platter owns the deck, so a gap means
     * the platter was doing something else (overlay, browser, spin-up) or
     * Board B dropped frames: re-seat angle and speed instead of servoing
     * the travel across it. */
    const bool stale = (s_dj_shaft_us[deck] == 0) ||
                       (dt_us > DJ_SHAFT_STALE_GAP_US) ||
                       (fabsf(delta) > DJ_SHAFT_MAX_STEP_DEG);
    if (stale) {
        s_dj_shaft_angle[deck] = angle_deg;
        s_dj_shaft_us[deck] = now_us;
        s_dj_shaft_vel[deck] = rate_deg_s;
        return;
    }
    s_dj_shaft_us[deck] = now_us;

    /* Travel: hand the servo whole centidegrees and advance the baseline only
     * by what was sent, so the sub-0.01° remainder is not lost while the disc
     * creeps (advancing to the raw angle would leak up to 1 cdeg per frame
     * and drift a slow drag backwards over time). */
    int32_t travel = (int32_t)lroundf(delta * 100.0f);
    if (travel != 0) {
        s_dj_shaft_angle[deck] += (float)travel / 100.0f;
        amy_bridge_dj_apply_position(deck, travel);
    }

    /* Rate: short blend on Board B's own estimate (already filtered). */
    const float dt = (float)dt_us / 1000000.0f;
    const float alpha = dt / (dt + DJ_SHAFT_VEL_TAU_S);
    s_dj_shaft_vel[deck] += alpha * (rate_deg_s - s_dj_shaft_vel[deck]);
    const float velocity = s_dj_shaft_vel[deck];

    /* Stop case: a nudge that rocks the platter back and forth crosses zero
     * twice per cycle.  Sending rate 0 on each crossing parks the deck (fade
     * out, then a soft resume on the next move); while the disc is still "in
     * motion" (it moved within DJ_STOP_DWELL_US) the rate therefore never
     * becomes exactly 0 — it is held at a 1 permille crawl in the last
     * direction, which keeps the transport up and costs 0.1% of an advance.
     * Once the disc has genuinely settled the deck parks and goes silent. */
    if (fabsf(velocity) >= DJ_RATE_ZERO_DEG_S) {
        s_dj_shaft_motion_us[deck] = now_us;
        s_dj_shaft_sign[deck] = (velocity < 0.0f) ? -1 : 1;
    }
    const bool settled = (s_dj_shaft_motion_us[deck] == 0) ||
        (now_us - s_dj_shaft_motion_us[deck] > DJ_STOP_DWELL_US);
    long rate = lroundf(velocity / DJ_NOMINAL_DEG_S * 1000.0f);
    if (rate > DJ_RATE_MAX_PERMILLE) rate = DJ_RATE_MAX_PERMILLE;
    if (rate < -DJ_RATE_MAX_PERMILLE) rate = -DJ_RATE_MAX_PERMILLE;
    if (rate == 0 && !settled) rate = s_dj_shaft_sign[deck];

    const int16_t target = (int16_t)rate;
    /* A 0 <-> non-zero change is always applied: the 3 permille gate would
     * otherwise swallow the 1 permille crawl that keeps the stream alive, and
     * the deck would stay parked while the disc crept. */
    const bool edge = (target == 0) != (s_dj_shaft_rate_pm[deck] == 0);
    if (edge || labs((long)target - (long)s_dj_shaft_rate_pm[deck]) >= DJ_RATE_MIN_DELTA_PM) {
        s_dj_shaft_rate_pm[deck] = target;
        amy_bridge_dj_set_rate(deck, target);
    }
}

/* Servo the streamed frame position onto the platter's accumulated angle.
 * The rate command already supplies the pitch, but it is an integrator: the
 * 5 deg/s stop deadband, the 0.3% rate quantisation and the EMA lag all leak
 * position, so forward and reverse do not retrace the same span of the file.
 * Board A reports the disc's actual travel instead, and this walks the frame
 * position back to where the disc says it should be.  The signed travel is
 * accumulated even while parked or reversing, so an out-and-back nudge lands
 * on the same cue frame. */
void amy_bridge_dj_apply_position(uint8_t deck, int32_t delta_centidegrees)
{
    if (deck >= DJ_DECK_COUNT || !s_dj_loaded[deck] || delta_centidegrees == 0) return;

    uint32_t current = 0, total = 0, sample_rate = 0;
    uint16_t preset = sd_card_get_wav_preset(deck);
    if (!pcm_get_file_progress(preset, &current, &total, &sample_rate) ||
        sample_rate == 0 || total == 0) return;

    if (s_dj_disc_anchor_pending[deck]) {
        /* Latch the disc mapping on the FIRST position report and drop that
         * report: its travel covers the window between transport and this
         * moment, during which Board A counted nothing (start grace) while
         * the stream already ran at nominal.  Anchoring here makes disc
         * travel and stream position agree from the servo's first step. */
        s_dj_disc_anchor_pending[deck] = false;
        s_dj_disc_anchor_frame[deck] = current;
        s_dj_disc_cdeg[deck] = 0;
        s_dj_last_seek_us[deck] = 0;
        dj_debug_log(deck, esp_timer_get_time(), delta_centidegrees,
                     (int64_t)current, current, sample_rate);
        return;
    }
    s_dj_disc_cdeg[deck] += (int64_t)delta_centidegrees;

    uint32_t expected_u32 = 0;
    if (!dj_disc_expected_frame(deck, &expected_u32, &current, &total,
                                &sample_rate)) {
        return;
    }
    const int64_t expected = (int64_t)expected_u32;
    const int64_t error = expected - (int64_t)current;

    /* A parked deck is silent: keep tracking the disc travel (it is part of
     * the same cue timeline) and let the next resume or stop-align land it. */
    if (!s_dj_playing[deck]) {
        dj_debug_log(deck, esp_timer_get_time(), delta_centidegrees,
                     expected, current, sample_rate);
        return;
    }

    /* While the commanded rate sits on the ±DJ_RATE_MAX_PERMILLE clamp the
     * stream is already running as fast as it can and physically cannot
     * follow the platter; the disc mapping then outruns the audio and every
     * report would yank the stream forward — heard as broken/chopped sound
     * when the disc is spun very fast.  Keep accumulating travel (s_dj_disc_
     * cdeg above stays true) and let the resync happen once, from the full
     * error, when the spin comes back into range. */
    /* Must use the SAME ceiling the rate was clamped to for this direction:
     * comparing a reverse-clamped disc against the forward ceiling would
     * leave the servo live at the clamp, and every report then drags the
     * stream forward — measured as a 16% DAC starvation during hard
     * back-spin. */
    const bool is_mp3 = pcm_file_is_mp3(preset);
    const int64_t now_us = esp_timer_get_time();
    const int16_t susp_limit = dj_rate_limit_for_deck(deck, s_dj_direction[deck]);
    if (s_dj_rate_permille[deck] >= susp_limit) {
        if (is_mp3) {
            s_dj_fast_until_us[deck] = now_us + DJ_MP3_FAST_HOLD_US;
        }
        dj_debug_log(deck, now_us, delta_centidegrees, expected,
                     current, sample_rate);
        return;
    }
    if (is_mp3 && now_us < s_dj_fast_until_us[deck]) {
        dj_debug_log(deck, now_us, delta_centidegrees, expected,
                     current, sample_rate);
        return;
    }

    int64_t abs_error = error < 0 ? -error : error;
    const uint32_t seek_threshold = dj_seek_threshold(sample_rate);
    /* Too far behind/ahead to close smoothly: jump the stream to the cue the
     * disc is at.  While the platter is rapidly reversing only a cached move
     * is allowed (zero SD I/O); an un-buffered seek waits for a calm
     * direction so fast back-and-forth nudging cannot starve the DAC. */
    const bool cached = pcm_file_frame_cached(preset, expected_u32);
    const bool calm = (now_us - s_dj_last_dir_flip_us[deck]) >=
                      DJ_POS_SEEK_CALM_US;
    if (abs_error >= (int64_t)seek_threshold &&
        now_us - s_dj_last_seek_us[deck] >= DJ_POS_SEEK_INTERVAL_US &&
        (cached || calm)) {
        pcm_seek_file_preset(preset, expected_u32);
        s_dj_last_seek_us[deck] = now_us;
        s_dj_last_trim_us[deck] = now_us;
        s_dj_trim_permille[deck] = 0;
        ++s_dj_dbg_seeks[deck];
        if (s_dj_rate_permille[deck] > 0) dj_apply_trimmed_rate(deck);
        current = expected_u32;
        dj_debug_log(deck, now_us, delta_centidegrees, expected,
                     current, sample_rate);
        return;
    }

    /* Small errors: trim the playback rate along the current direction.  In
     * reverse the stream moves backwards, so the correction sign flips with
     * the direction. */
    if (now_us - s_dj_last_trim_us[deck] < DJ_POS_TRIM_INTERVAL_US) {
        dj_debug_log(deck, now_us, delta_centidegrees, expected,
                     current, sample_rate);
        return;
    }
    s_dj_last_trim_us[deck] = now_us;
    float signed_error = (float)error * (float)s_dj_direction[deck];
    int32_t trim = (int32_t)lroundf(signed_error * DJ_POS_TRIM_GAIN);
    if (trim > DJ_POS_TRIM_MAX_PERMILLE) trim = DJ_POS_TRIM_MAX_PERMILLE;
    if (trim < -DJ_POS_TRIM_MAX_PERMILLE) trim = -DJ_POS_TRIM_MAX_PERMILLE;
    if (labs((long)trim - (long)s_dj_trim_permille[deck]) >= 2) {
        s_dj_trim_permille[deck] = trim;
        ++s_dj_dbg_seeks[deck];   /* DJDBG: counts position corrections */
        dj_apply_trimmed_rate(deck);
    }
    dj_debug_log(deck, now_us, delta_centidegrees, expected,
                 current, sample_rate);
}

bool amy_bridge_dj_get_progress(uint8_t deck, uint32_t *current_frame,
                                uint32_t *total_frames, uint32_t *sample_rate)
{
    if (deck >= DJ_DECK_COUNT || !s_dj_loaded[deck]) return false;
    return pcm_get_file_progress(sd_card_get_wav_preset(deck), current_frame,
                                 total_frames, sample_rate) != 0;
}

uint8_t amy_bridge_dj_playing_mask(void)
{
    uint8_t mask = 0;
    for (uint8_t deck = 0; deck < DJ_DECK_COUNT; deck++) {
        uint16_t osc = DJ_DECK_OSC_BASE + deck;
        if (s_dj_playing[deck] && synth[osc] &&
            synth[osc]->status == SYNTH_AUDIBLE) {
            mask |= (uint8_t)(1U << deck);
        }
    }
    return mask;
}

/* ═══════════════════════════════════════════════
 *  Drum & Sequencer Bridge
 * ═══════════════════════════════════════════════ */

void amy_bridge_drum_note_on(uint8_t drum_note, uint8_t velocity)
{
    amy_event e = amy_default_event();
    e.synth       = 10;
    e.midi_note   = drum_note;
    e.velocity    = (float)velocity / 127.0f;
    e.sequence[0] = -1;  /* immediate one-shot — plays even when sequencer stopped */
    amy_add_event(&e);
}

void amy_bridge_set_bpm(uint16_t bpm)
{
    if (bpm < 20) bpm = 20;
    if (bpm > 400) bpm = 400;     /* drum looper's AUX2 editor tops out here */
    amy_event e = amy_default_event();
    e.tempo = (float)bpm;
    amy_add_event(&e);
    printf("[AMY_BRIDGE] BPM → %d\n", bpm);
}

void amy_bridge_sequencer_run(bool on)
{
    /* AMY wire protocol: zY1 = start, zY0 = stop (NOT q1/q0!) */
    if (on) {
        amy_bridge_drums_restore();
    }
    amy_add_message(on ? (char *)"zY1" : (char *)"zY0");
    printf("[AMY_BRIDGE] Sequencer %s\n", on ? "RUN" : "STOP");
}

void amy_bridge_sequencer_clear(void)
{
    /* AMY wire protocol: 'S<mask>' = reset bitmask.  RESET_SEQUENCER = 4096.
     * ('R' is resonance, NOT reset — using R here silently did nothing and
     * left scheduled events running after PAUSE.)  The reset is processed
     * as a delta in the AMY task, so it is safe from any caller thread. */
    amy_add_message((char *)"S4096");
    printf("[AMY_BRIDGE] Sequencer cleared\n");
}

void amy_bridge_drums_off(void)
{
    /* Stop all drum voices but KEEP the instrument — deleting it (i10V0)
     * also drops _SYNTH_FLAGS_MIDI_DRUMS, which makes every drum note
     * sound wrong after the next restore.  Note-offs are ignored while
     * IGNORE_NOTE_OFFS is set, so temporarily clear that flag, fire
     * all-notes-off, then restore the flags. */
    amy_event e = amy_default_event();
    e.synth = 10;
    e.synth_flags = _SYNTH_FLAGS_MIDI_DRUMS;
    amy_add_event(&e);

    e = amy_default_event();
    e.synth = 10;
    e.velocity = 0;
    amy_add_event(&e);

    e = amy_default_event();
    e.synth = 10;
    e.synth_flags = _SYNTH_FLAGS_MIDI_DRUMS | _SYNTH_FLAGS_IGNORE_NOTE_OFFS;
    amy_add_event(&e);
}

void amy_bridge_drums_restore(void)
{
    /* If the GM drum synth still exists, its voices + flags are intact.
     * Rebuild only if it was torn down (e.g. firmware mismatch or an
     * old-style i10V0 from another source). */
    if (!instrument_number_exists(10, NULL)) {
        /* Recreate the GM drum synth with its special flags.  Bare 'i10V6'
         * loses _SYNTH_FLAGS_MIDI_DRUMS, so notes stop mapping to drum PCM
         * (snare etc. sound wrong after a play/pause cycle).  Mirror
         * amy_default_synths()' drum setup exactly. */
        amy_event e = amy_default_event();
        e.synth          = 10;
        e.num_voices     = 6;
        e.oscs_per_voice = 1;
        e.wave           = PCM;
        e.amp_coefs[COEF_CONST] = 5.0f;  /* MIDI drums need to be louder */
        e.synth_flags = _SYNTH_FLAGS_MIDI_DRUMS | _SYNTH_FLAGS_IGNORE_NOTE_OFFS;
        amy_add_event(&e);
    }

    /* Drums must never track the global pitch bend.  amy_global.pitch_bend
     * is fed to EVERY osc whose logfreq_coefs[COEF_BEND] is non-zero
     * (reset_osc_params defaults it to 1.0), and CMD_SET_OCTAVE / M1 BEND
     * from other modes leave it stuck non-zero — transposing the whole
     * drum kit until reboot.  Zero the bend coef on all drum voices. */
    amy_event e = amy_default_event();
    e.synth = 10;
    e.freq_coefs[COEF_BEND] = 0.0f;
    amy_add_event(&e);
}

/* Ticks per sequencer step (PPQ 48): 12 = one 16th note. */
static volatile uint8_t s_step_ticks = 12;

void amy_bridge_schedule_drum(uint8_t step, uint8_t pattern_len,
                               uint8_t drum_note, uint8_t velocity,
                               uint8_t tag)
{
    /* Schedule a drum hit on synth 10 using AMY's internal sequencer.
     * PPQ = 48 ticks/quarter; the step length comes from the page above
     * (12 = one 16th, so 16 steps span one 4/4 bar). */
    uint8_t step_ticks = s_step_ticks ? s_step_ticks : 12;
    uint32_t tick   = (uint32_t)step * step_ticks;
    uint32_t period = (uint32_t)pattern_len * step_ticks;

    amy_event e = amy_default_event();
    e.synth        = 10;
    e.midi_note    = drum_note;
    e.velocity     = (float)velocity / 127.0f;
    e.sequence[0]  = (int32_t)tick;
    e.sequence[1]  = (int32_t)period;
    e.sequence[2]  = (int32_t)tag;
    amy_add_event(&e);
}

void amy_bridge_seq_note(uint8_t step, uint8_t pattern_len, uint8_t note,
                         uint8_t velocity, uint8_t dur_steps,
                         uint8_t target, uint8_t tag, uint8_t tag_off)
{
    /* Sequencer page: melodic note or drum hit on AMY's internal sequencer.
     * PPQ = 48 → 1 step (16th) = 12 ticks; period = pattern_len * 12.
     *
     * IMPORTANT: AMY stores ONE event list per tag — adding an event with
     * an existing tag REPLACES it (sequencer_add_event releases the old
     * deltas).  The note-off therefore MUST use its own tag (tag_off),
     * or it would overwrite the note-on and the note never sounds. */
    uint8_t step_ticks = s_step_ticks ? s_step_ticks : 12;
    uint32_t tick   = (uint32_t)step * step_ticks;
    uint32_t period = (uint32_t)pattern_len * step_ticks;

    uint8_t synth;
    if (target == 0)      synth = 10;                        /* GM drums */
    else if (target == 2) synth = PATCH_SAMPLER_SYNTH;       /* WAV patch sampler */
    else                  synth = s_patch_sampler_on ? PATCH_SAMPLER_SYNTH
                                                     : s_active_synth;

    amy_event e = amy_default_event();
    e.synth        = synth;
    e.midi_note    = note;
    e.velocity     = (float)velocity / 127.0f;
    e.sequence[0]  = (int32_t)tick;
    e.sequence[1]  = (int32_t)period;
    e.sequence[2]  = (int32_t)tag;
    amy_add_event(&e);

    /* Receipt log: one line per rebuild (tag 0 = first event scheduled) */
    if (tag == 0) {
        printf("[SEQ_NOTE] rebuild: step=%u note=%u dur=%u target=%u synth=%u len=%u\n",
               step, note, dur_steps, target, synth, (unsigned)pattern_len);
    }

    if (dur_steps > 0) {
        /* Note-off at (step+dur) — may wrap past the bar end; that is
         * correct: within each cycle ticks fire in order, so an on at
         * the end of the bar is held through the wrap until the off.
         * DEDICATED TAG — never share the note-on's tag. */
        amy_event off = amy_default_event();
        off.synth       = synth;
        off.midi_note   = note;
        off.velocity    = 0.0f;
        off.sequence[0] = (int32_t)(((uint32_t)(step + dur_steps) % pattern_len) * step_ticks);
        off.sequence[1] = (int32_t)period;
        off.sequence[2] = (int32_t)tag_off;
        amy_add_event(&off);
    }
}

/* ═══════════════════════════════════════════════
 *  Beat Sync Hook (500µs hardware timer → Board A)
 * ═══════════════════════════════════════════════ */

static volatile uint8_t  s_beat_step        = 0;
static volatile uint8_t  s_beat_total_steps = 8;  /* default 8-step pattern */
static volatile bool     s_beat_pending     = false;
static volatile uint32_t s_beat_last_tick   = 0;

void amy_bridge_set_pattern_len(uint8_t len)
{
    if (len > 0 && len <= 64) s_beat_total_steps = len;
}

void amy_bridge_set_step_ticks(uint8_t ticks)
{
    /* PPQ = 48.  12 = one 16th note (the step of the drum looper and the
     * pulse grid of the sequencer page). */
    if (ticks >= 1 && ticks <= 96) s_step_ticks = ticks;
}

void amy_bridge_beat_rewind(void)
{
    s_beat_last_tick = UINT32_MAX;
}

void amy_bridge_beat_hook(uint32_t tick_count)
{
    midi_clock_on_tick(tick_count);   /* clock out: a load and a compare */

    /* PPQ = 48; the step length is configurable (12 = one 16th note for
     * both the sequencer page and the drum looper).  Only fire on step
     * boundaries. */
    uint8_t step_ticks = s_step_ticks;
    if (step_ticks == 0) step_ticks = 12;
    if (tick_count % step_ticks != 0) return;
    if (tick_count == s_beat_last_tick) return;  /* dedup */
    s_beat_last_tick = tick_count;

    uint32_t step_index = (tick_count / step_ticks) % s_beat_total_steps;
    s_beat_step    = (uint8_t)step_index;
    s_beat_pending = true;

    /* One-time log on first beat after sequencer start */
    static bool s_first_beat = true;
    if (s_first_beat) {
        s_first_beat = false;
        /* printf is safe here — esp_timer callback runs in task context, not ISR */
        printf("[SYNC] Beat hook active — first tick=%" PRIu32 " step=%" PRIu32 "/%d\n",
               tick_count, step_index, s_beat_total_steps);
    }
}

bool amy_bridge_beat_poll(uint8_t *step, uint8_t *total_steps)
{
    if (!s_beat_pending) return false;
    *step        = s_beat_step;
    *total_steps = s_beat_total_steps;
    s_beat_pending = false;
    return true;
}
