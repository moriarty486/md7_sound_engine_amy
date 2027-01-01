/*
 * amy_bridge.h — UART Protocol → AMY Synth Engine Bridge
 *
 * Replaces ml_synth_bridge.h.  Translates Board A's UART commands
 * (CMD_SET_SOUND_FX, CMD_NOTE_ON, etc.) into AMY events.
 *
 * ES8388 I2C-only init + AMY I2S direct output.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ── Public API ────────────────────────────────── */

/** Initialise AMY engine + ES8388 I2C registers.
 *  Called once from setup() after PSRAM allocation. */
void amy_bridge_init(void);

/** Called from loop() every audio cycle.
 *  AMY renders + pushes to I2S internally. */
void amy_bridge_update(void);

/** Peak |sample| of the rendered audio since the previous call (0..32767).
 *  Read + reset by the UART slave to feed Board A's real VU meter. */
uint16_t amy_bridge_fetch_output_peak(void);

/** Number of short/failed I2S writes since boot (any value > 0 after a bench
 *  test means the DMA underran and the measurement is unreliable). */
uint32_t amy_bridge_i2s_write_errors(void);

/** Blocks handed to the I2S ring.  The ring paces this to 48000/AMY_BLOCK_SIZE
 *  per second; a shortfall over a window is DAC starvation (DMA underrun). */
uint32_t amy_bridge_i2s_block_count(void);

/** Independent peak accumulator for the factory speaker test: survives
 *  concurrent consumers of amy_bridge_fetch_output_peak(). */
void amy_bridge_diag_peak_reset(void);
uint16_t amy_bridge_diag_peak_fetch(void);

/** Current diag peak without resetting it (tone-test diagnostics). */
uint16_t amy_bridge_diag_peak_peek(void);

/** Factory self-test: schedule a steady sine `freq_hz`(40..12000) tone for
 *  `duration_ms`, output on the local I2S path even while USB audio is
 *  streaming.  Non-blocking — the caller waits out the duration and then
 *  clears the override. */
void amy_bridge_diag_tone(uint16_t freq_hz, uint16_t duration_ms);

/** While true, render to the local I2S DAC instead of USB audio.  Used by
 *  the factory speaker test so the tone always reaches the on-board amp. */
void amy_bridge_diag_set_local_output(bool on);

/** Replace the rendered audio with a sine of exactly `amplitude` LSB
 *  (0..32767 = digital full scale).  Used by the output-power test so the
 *  codec can be driven at a level that is known in digital terms. */
void amy_bridge_test_sine(bool on, uint16_t freq_hz, int16_t amplitude);

/** Mean (DC, LSB) and RMS (LSB) of the left output channel since the last
 *  call.  Both are reset by the read.  A DC reading above a few LSB means
 *  the signal carries an offset that heats a speaker without making sound. */
void amy_bridge_measure_fetch(int32_t *dc_lsb, uint32_t *rms_lsb);

/** Snapshot `points` (≤ 128) trigger-aligned samples of the left output
 *  channel as signed 8-bit values for Board A's waveform scope. */
void amy_bridge_capture_waveform(uint8_t *out, int points);

/* ── UART command handlers (called from uart_slave_c.c) ── */
void amy_bridge_note_on(uint8_t note, uint8_t velocity);
void amy_bridge_note_off(uint8_t note);
void amy_bridge_set_sound_fx(uint16_t fx_id);
/** The factory patch last chosen for the keyboard (0-257). */
uint16_t amy_bridge_get_sound_fx(void);
/** Load that patch again because its text changed (patch_edits.h).  Does
 *  nothing while a sample has the keyboard or its synth is released. */
void amy_bridge_reload_sound_fx(void);

/** Enable/disable SD sampler mode (CMD_SAMPLER_MODE).
 *  While enabled, note on/off play the file-backed WAV of SD bank
 *  `bank` (0..3, 0xFF = last loaded), instead of the current AMY patch.
 *  `keytrack`: every key transposes from C4 — press C4 for the tuned
 *  base pitch (freeplay sample playback); false = every key plays the
 *  original pitch (drum-style kit).
 *  One-shot: note-off does not stop the sample. */
void amy_bridge_set_sampler_mode(bool on, uint8_t bank, bool keytrack);

/** Kit map (CMD_SAMPLER_KIT): 13 entries for C4..C-HIGH — the FX slot
 *  and WAV bank each key plays.  slot 0xFFFF = no slot (trim lookup
 *  skipped), bank 0xFF = the default bank from set_sampler_mode().
 *  Keys pointing at a bank with no loaded WAV stay silent. */
void amy_bridge_set_sampler_kit(const uint16_t *slots, const uint8_t *banks);

/** Slot patch sampler (WAV-as-patch): decode the user slot's WAV into a
 *  RAM PCM preset, (re)define user patch 1024 (one PCM osc: preset +
 *  key-tracking freq, base tune from load_info.json) and assign it to a
 *  dedicated multi-voice synth.  Every key then renders through AMY's
 *  regular voice allocator — true polyphony.  Returns 1 on success;
 *  the SD read can take ~0.1-1 s.  Only one slot is armed at a time. */
int amy_bridge_sample_patch_arm(uint16_t slot);

/** Disarm the patch sampler (notes route back to the melodic synth). */
void amy_bridge_sample_patch_off(void);

/** Slot base tune changed — re-apply the freq tuning live when `slot`
 *  is the one currently armed (no reload). */
void amy_bridge_sample_patch_update_tune(uint16_t slot);

void amy_bridge_all_notes_off(void);

/** Stop both DJ decks and every voice: nothing may stream from the card. */
void amy_bridge_stop_samples(void);
void amy_bridge_set_volume(uint8_t volume);
/** Per-source linear Q15 volume: source SRC_GAIN_SYNTH scales buses 0-3
 *  (melodic / sequencer tracks), SRC_GAIN_DECK scales the Turntable deck
 *  bus.  The codec/USB output stage stays at full scale. */
void amy_bridge_set_source_gain(uint8_t source, uint16_t gain_q15);
/** A MIDI host's CC7, CC11 or CC10: param is PARAM_PART_VOLUME,
 *  PARAM_PART_EXPRESSION or PARAM_PART_PAN, value 0..127. */
void amy_bridge_set_part(uint8_t param, uint8_t value);
void amy_bridge_set_sustain(bool on);
void amy_bridge_set_octave(int8_t octave);
void amy_bridge_pitch_bend(uint8_t lo, uint8_t hi);

/* ── AUX3 settings menu (from Board A) ── */
/** Vibrato depth 0..127 (0 = off); rides the global pitch bend. */
void amy_bridge_set_vibrato(uint8_t depth);
/** ADSR parameter (PARAM_ADSR_ATTACK/DECAY/SUSTAIN/RELEASE), 0..127. */
void amy_bridge_set_adsr(uint8_t param, uint8_t value);

/* ── Filter section (applied to every voice's filter-carrier osc) ── */
/** Cutoff 0..127 → 65 Hz .. ~12 kHz (exponential, AMY log-freq domain). */
void amy_bridge_set_filter_cutoff(uint8_t v);
/** Resonance 0..127 → Q 0.7 (=patch baseline) .. ~11. */
void amy_bridge_set_filter_res(uint8_t v);
/** Type: 0=LP12, 1=LP24, 2=BP, 3=HP (AMY filter types). */
void amy_bridge_set_filter_type(uint8_t v);
/** Envelope (eg0) → cutoff depth, 0..127 → 0..5 octaves. */
void amy_bridge_set_filter_env(uint8_t v);
/** Key tracking, 0..127 → 0..1 (full tracking). */
void amy_bridge_set_filter_kbd(uint8_t v);
/** LFO → cutoff depth (silent 5.5 Hz sine mod-source), 0..127 → 0..±2 oct. */
void amy_bridge_set_filter_mod(uint8_t v);

/* ── DJ decks (file-backed WAV presets on SD) ───── */
esp_err_t amy_bridge_dj_load(uint8_t deck, const char *filename);
void amy_bridge_dj_transport(uint8_t deck, bool playing);
void amy_bridge_dj_reanchor(uint8_t deck);
void amy_bridge_dj_set_mix(uint8_t param, uint8_t value);
void amy_bridge_dj_scrub(uint8_t deck, int16_t delta_centidegrees);

/** Raw platter shaft report (CMD_DJ_SHAFT): Board B's absolute platter angle
 *  (degrees) and observer rate (deg/s), relayed by Board A while the platter
 *  is in control of the deck.  Board C owns the platter-follow policy
 *  (velocity blend, rate, stop dwell/crawl, travel → position servo). */
void amy_bridge_dj_shaft(uint8_t deck, float angle_deg, float rate_deg_s);

/** Varispeed the deck to an explicit rate (start/stop/background play).
 *  @param rate_permille  1000 = 33 1/3 RPM (native), negative plays the stream
 *                        backwards, 0 = stop and hold the file position.
 *                        Clamped to +/-2500. */
void amy_bridge_dj_set_rate(uint8_t deck, int16_t rate_permille);

/** Platter travel since the previous message, in centidegrees (signed).
 *  The audio frame position is servoed onto the accumulated angle (within a
 *  few tens of ms of audio) so forward and reverse retrace the same span.
 *  Called from amy_bridge_dj_shaft(); kept as a handler for the legacy
 *  CMD_DJ_POS frame. */
void amy_bridge_dj_apply_position(uint8_t deck, int32_t delta_centidegrees);
uint8_t amy_bridge_dj_playing_mask(void);
bool amy_bridge_dj_get_progress(uint8_t deck, uint32_t *current_frame,
                                uint32_t *total_frames, uint32_t *sample_rate);

/* ── Drum & Sequencer (synth 10 + AMY internal sequencer) ── */
void amy_bridge_drum_note_on(uint8_t drum_note, uint8_t velocity);
void amy_bridge_set_bpm(uint16_t bpm);
void amy_bridge_sequencer_run(bool on);
void amy_bridge_sequencer_clear(void);
void amy_bridge_drums_off(void);  /* silence all drum voices on synth 10 */
void amy_bridge_drums_restore(void);  /* restore synth 10 voices */
void amy_bridge_schedule_drum(uint8_t step, uint8_t pattern_len,
                               uint8_t drum_note, uint8_t velocity,
                               uint8_t tag);

/** Schedule a Sequencer-page note/drum event on AMY's internal sequencer.
 *  @param step        16th-note step index within the pattern
 *  @param pattern_len pattern length in steps (period = len*12 ticks)
 *  @param note        MIDI note (melodic) or GM drum note (target 0)
 *  @param velocity    1-127
 *  @param dur_steps   note length in steps; 0 = no note-off (drums/one-shots)
 *  @param target      0 = GM drums (synth 10), 1 = current melodic synth,
 *                     2 = WAV patch sampler (synth 3)
 *  @param tag         tag for the note-on (must be UNIQUE per event)
 *  @param tag_off     separate tag for the note-off — AMY replaces an
 *                     existing tag's events, so it can never equal tag   */
void amy_bridge_seq_note(uint8_t step, uint8_t pattern_len, uint8_t note,
                         uint8_t velocity, uint8_t dur_steps,
                         uint8_t target, uint8_t tag, uint8_t tag_off);

/* ── Sequencer track channels (4-track sequencer, CMD_SEQ_TRK_*) ──
 * Track k is independent:
 *   NOTES   — dedicated AMY synth (4..7), one factory patch per track,
 *             per-track ADSR / filter / pan.
 *   SAMPLER — per-key sources: user WAV slot (streamed, shared voice
 *             pool) or built-in GM drum sample (synth 10). */
/** Configure a track: type (SEQ_TRACK_*_/SEQ_TRACK_SAMPLER) and — for
 *  NOTES — the factory patch number (0..257). */
void amy_bridge_seq_track_setup(uint8_t track, uint8_t type, uint16_t patch);
/** Per-key sampler map: 13 × {kind, val_lo, val_hi, bank} =
 *  CMD_SEQ_TRK_KIT payload (kind: SEQ_KIT_NONE/WAV/DRUM). */
void amy_bridge_seq_track_kit(uint8_t track, const uint8_t *entries);
/** Note on/off on a track channel.  NOTE number 60+k selects key k of a
 *  SAMPLER track; NOTES tracks play it directly. */
void amy_bridge_seq_track_note(uint8_t track, uint8_t on, uint8_t note,
                               uint8_t velocity);
/** Per-track FX: SEQ_TRK_PARAM_ATK/LPF/HPF/REL/PAN, value 0..127.
 *  (PITCH is applied by Board A when computing note numbers.) */
void amy_bridge_seq_track_param(uint8_t track, uint8_t param, uint8_t value);

/* ── Drum Looper per-voice mixer ──────────────────────────────
 * Each looper voice (0..6) gets its own single-voice MIDI-drum synth so pitch
 * and pan can be set per voice — AMY only carries them per synth.  Volume is
 * not handled here: the looper scales the trigger velocity. */
void amy_bridge_looper_note(uint8_t voice, uint8_t drum_note, uint8_t velocity);

/** Per-voice pan (0..127, 64 = centre) and pitch (semitones + 24, 24 = 0).
 *  voice 0xFF = looper-page ownership flag in `pan` (1 = on) so the shared
 *  track-3 sampler only applies the looper FX while the looper page is up. */
void amy_bridge_looper_voice_fx(uint8_t voice, uint8_t pan, uint8_t pitch);

/* ── Beat sync (500µs hardware timer hook → Board A pulse) ── */
void amy_bridge_beat_hook(uint32_t tick_count);
/** Forget the last beat, so a rewound tick count fires step 0 again. */
void amy_bridge_beat_rewind(void);
bool amy_bridge_beat_poll(uint8_t *step, uint8_t *total_steps);
void amy_bridge_set_pattern_len(uint8_t len);

/** Ticks per sequencer step (PPQ 48): 12 = 16th, 48 = one beat. */
void amy_bridge_set_step_ticks(uint8_t ticks);

/* ── ES8388 I2C-only init (kept separate from AMY) ── */
void es8388_init_i2c(void);


#ifdef __cplusplus
}
#endif
