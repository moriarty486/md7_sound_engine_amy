// pcm.c

#include "amy.h"
#include "transfer.h"
#include "esp_timer.h"      /* reverse-refill stall measurement */
#include <stdatomic.h>

#ifdef __EMSCRIPTEN__
#include "emscripten.h"
#endif

#ifdef AMY_DAISY
#define malloc_caps(a, b) qspi_malloc(a)
#define free(a) qspi_free(a)
#endif


// This is for any in-memory PCM samples.
typedef struct {
    uint8_t type; 
    char filename[MAX_FILENAME_LEN];
    uint8_t channels;
    uint32_t file_handle;
    uint32_t file_bytes_remaining;
    uint32_t file_data_offset;
    uint32_t file_data_bytes;
    _Atomic uint32_t current_frame;
    _Atomic uint32_t pending_seek_frame_plus_one;
    /* One-past-last frame to play (0 = to end of file).  Set by the
     * sampler's trim feature; forward streaming stops here. */
    _Atomic uint32_t play_end_frame;
    /* +1 = play forward, -1 = play in reverse (DJ back-scrubbing). */
    _Atomic int32_t file_direction;
    /* Reversed read-ahead chunk for back-scrubbing, held in sample_ram.  A
     * backward reposition on the SD card costs ~28 ms here whatever the
     * length, so one read-and-flip of the chunk serves many blocks:
     * sample_ram[0] is source frame rev_hi-1.  Unused playing forward. */
    uint32_t rev_hi;
    uint32_t rev_frames;
    bool rev_valid;
    int16_t * sample_ram;
    uint32_t length;
    uint32_t loopstart;
    uint32_t loopend;
    uint8_t midinote;
    uint32_t samplerate;
    float log2sr;
    /* Fractional part of the played-frame count.  The stream position must
     * advance by what the phase consumes, not by the read size (see
     * render_pcm()): the read carries ceil rounding plus one interpolation
     * frame, and counting those skipped that much content every block. */
    float play_frac;
} memorypcm_preset_t;

// linked list of memorypcm presets
typedef struct memorypcm_ll_t{
    memorypcm_preset_t *preset;
    struct memorypcm_ll_t *next;
    uint16_t preset_number;
} memorypcm_ll_t;


memorypcm_ll_t * memorypcm_ll_start;

#define PCM_AMY_LOG2_SAMPLE_RATE log2f(PCM_AMY_SAMPLE_RATE / ZERO_LOGFREQ_IN_HZ)


// Get either memory preset, file preset or baked in preset for preset number.
// For ROM presets, fill the caller-provided rom_local and return it.
memorypcm_preset_t * get_preset_for_preset_number(uint16_t preset_number,
                                                  memorypcm_preset_t *rom_local) {
    // Get the memory preset. If we can't find it, it could be a ROM preset. So copy params in from ROM preset
    memorypcm_ll_t *preset = memorypcm_ll_start;
    while(preset != NULL) {
        if(preset->preset_number == preset_number) {
            if(preset->preset->sample_ram != NULL || preset->preset->file_handle > 0) {
                return preset->preset;
            }
        }
        preset = preset->next;
    }

    // No memory preset found, so try ROM preset. default to 0 if out of range
    if (preset_number >= pcm_samples) preset_number = 0; 
    if (rom_local == NULL) {
        return NULL;
    }
    memset(rom_local, 0, sizeof(*rom_local));
    const pcm_map_t cpreset =  pcm_map[preset_number];
    uint32_t offset = cpreset.offset;
    uint32_t length = cpreset.length;
#ifdef PCM_LENGTH
    if (offset >= PCM_LENGTH) {
        offset = 0;
        length = 0;
    } else if (length > (PCM_LENGTH - offset)) {
        length = PCM_LENGTH - offset;
    }
#endif
    rom_local->sample_ram = (int16_t*)pcm + offset;
    rom_local->length = length;
    rom_local->loopstart = cpreset.loopstart;
    rom_local->loopend = cpreset.loopend;
    if (rom_local->loopstart > rom_local->length) {
        rom_local->loopstart = 0;
    }
    if (rom_local->loopend > rom_local->length) {
        rom_local->loopend = rom_local->length;
    }
    rom_local->midinote = cpreset.midinote;
    rom_local->samplerate = PCM_AMY_SAMPLE_RATE;
    rom_local->log2sr = PCM_AMY_LOG2_SAMPLE_RATE;
    rom_local->type = AMY_PCM_TYPE_ROM;
    rom_local->channels = 1;
    return rom_local;
}

const int16_t *pcm_get_sample_ram_for_preset(uint16_t preset_number, uint32_t *length) {
    memorypcm_preset_t rom_local;
    memorypcm_preset_t *preset = get_preset_for_preset_number(preset_number, &rom_local);
    if (length != NULL) {
        *length = (preset != NULL) ? preset->length : 0;
    }
    if (preset == NULL) {
        return NULL;
    }
    return preset->sample_ram;
}


void pcm_init() {
    memorypcm_ll_start = NULL;
}
void pcm_deinit() {
    pcm_unload_all_presets();
}

// How many bits used for fractional part of PCM table index.
#define PCM_INDEX_FRAC_BITS 8
// The number of bits used to hold the table index.
#define PCM_INDEX_BITS (31 - PCM_INDEX_FRAC_BITS)

/* Streamed files use a finer phase grid than baked ROM tables.  At 8
 * fraction bits the per-output phase step truncates to trunc(fpo*256),
 * which is -0.1% at 44.1 kHz but -0.4% at 16 kHz and -1.6% at 8 kHz —
 * exactly the low-rate ("256 kbps") WAVs.  Combined with the integer
 * position catch-up that skipped ~1 source frame every few 5.3 ms
 * blocks, low-rate files rattled (62-125 Hz grit).  14 bits bounds the
 * step error to <0.02% and the residual seam to sub-microseconds.  The
 * stream window is only AMY_BLOCK_SIZE*PCM_FILE_BUFFER_MULT (2048)
 * frames, so a 2^17 index space is ample. */
#define PCM_FILE_INDEX_FRAC_BITS 14
#define PCM_FILE_INDEX_BITS (31 - PCM_FILE_INDEX_FRAC_BITS)

/* Frames pulled per backward reposition while scrubbing in reverse.  One
 * ~28 ms refill buys ~340 ms of audio at 48 kHz (~64 blocks), so the cost
 * drops to a few percent of the render task instead of saturating it. */
#define PCM_REVERSE_CHUNK_FRAMES (AMY_BLOCK_SIZE * 64)

/* Longest backward refill seen, in microseconds.  That stall is the reason the
 * I2S ring has to be deep (see LOCAL_I2S_DMA_DESC_NUM in amy_bridge.cpp): the
 * DAC must keep playing through it.  Exposed so the depth is chosen from a
 * measurement instead of an estimate. */
static volatile int64_t s_rev_refill_max_us;

int64_t pcm_reverse_refill_max_us(void) { return s_rev_refill_max_us; }

static void fclose_if_file(memorypcm_preset_t *preset) {
    if (preset == NULL) {
        return;
    }
    if (preset->type == AMY_PCM_TYPE_FILE &&
        preset->file_handle != 0 &&
        amy_global.config.amy_external_fclose_hook != NULL) {
        amy_global.config.amy_external_fclose_hook(preset->file_handle);
        preset->file_handle = 0;
    }
}

void pcm_note_on(uint16_t osc) {
    if(AMY_IS_SET(synth[osc]->preset)) {
        memorypcm_preset_t rom_local;
        memorypcm_preset_t *preset =
            get_preset_for_preset_number(synth[osc]->preset, &rom_local);
        if (preset->type == AMY_PCM_TYPE_FILE) {
            if (preset->file_handle != 0) {
                wave_info_t info = {0};
                uint32_t data_bytes = 0;
                amy_global.config.amy_external_fseek_hook(preset->file_handle, 0);
                uint32_t data_offset = 0;
                if (wave_parse_header(preset->file_handle, &info, &data_bytes,
                                      &data_offset)) {
                    preset->channels = info.channels;
                    preset->samplerate = info.sample_rate;
                    preset->log2sr = log2f((float)info.sample_rate / ZERO_LOGFREQ_IN_HZ);
                    preset->file_data_offset = data_offset;
                    preset->file_data_bytes = data_bytes;
                    uint32_t frame = atomic_load_explicit(&preset->current_frame,
                                                          memory_order_acquire);
                    uint32_t total_frames = data_bytes / (info.channels * 2U);
                    if (frame > total_frames) frame = total_frames;
                    uint32_t byte_pos = frame * info.channels * 2U;
                    amy_global.config.amy_external_fseek_hook(
                        preset->file_handle, data_offset + byte_pos);
                    preset->file_bytes_remaining = data_bytes - byte_pos;
                    atomic_store_explicit(&preset->current_frame, frame,
                                          memory_order_release);
                } else {
                    amy_global.config.amy_external_fclose_hook(preset->file_handle);
                }
            }
        } else if (preset->type == AMY_PCM_TYPE_ROM) {
            // baked-in PCM - don't overrun.
            if(synth[osc]->preset >= pcm_samples) synth[osc]->preset = 0;
        }
        
        synth[osc]->phase = 0; // s16.15 index into the table; as if a PHASOR into a 16 bit sample table.
        // Special case: We use the msynth feedback flag to indicate note-off for looping PCM.  As a result, it's explicitly NOT set in amy:hold_and_modify for PCM voices.  Set it here.
        msynth[osc]->feedback = synth[osc]->feedback;

        // Make sure PCM waveforms are excluded from auto-termination, so we don't cut-off samples with silent gaps.
        synth[osc]->terminate_on_silence = 0;
    }
}

void pcm_mod_trigger(uint16_t osc) {
    pcm_note_on(osc);
}


void pcm_note_off(uint16_t osc) {
    if(AMY_IS_SET(synth[osc]->preset)) {
        uint32_t length = 0;
        memorypcm_preset_t rom_local;
        memorypcm_preset_t *preset =
            get_preset_for_preset_number(synth[osc]->preset, &rom_local);
        if(preset != NULL) {
            length = preset->length;
        }
        if(msynth[osc]->feedback == 0) {
            // Non-looping note: Set phase to the end to cause immediate stop.
            synth[osc]->phase = F2P(length / (float)(1 << PCM_INDEX_BITS));
        } else {
            // Looping is requested, disable future looping, sample will play through to end.
            // (sending a second note-off will stop it immediately).
            msynth[osc]->feedback = 0;
        }
    }
}


uint32_t fill_sample_from_file(memorypcm_preset_t *preset_p, uint32_t frames_needed) {
    //fprintf(stderr, "fsff %ld frames\n", frames_needed);
    uint32_t bytes_per_frame = preset_p->channels * 2;
    uint32_t frames_available = 0;
    if (bytes_per_frame > 0) {
        frames_available = preset_p->file_bytes_remaining / bytes_per_frame;
    }
    if (frames_available > 0 && frames_needed > frames_available) {
        frames_needed = frames_available;
    }
    uint32_t frames_read = wave_read_pcm_frames_s16(
        preset_p->file_handle,
        preset_p->channels,
        &preset_p->file_bytes_remaining,
        preset_p->sample_ram,
        frames_needed);
    return frames_read;
}

/* Flip a freshly-read window in place so that playing it forward walks
 * backwards through the file.  Reverse playback still uses a positive step,
 * which is why the direction lives in the buffer order, not in the phase. */
static void reverse_file_buffer(memorypcm_preset_t *preset_p, uint32_t frames) {
    int16_t *ram = preset_p->sample_ram;
    uint8_t channels = preset_p->channels;
    if (ram == NULL || channels == 0) return;
    for (uint32_t i = 0, j = frames; i < j; ++i) {
        --j;
        if (i >= j) break;
        for (uint8_t c = 0; c < channels; ++c) {
            int16_t tmp = ram[i * channels + c];
            ram[i * channels + c] = ram[j * channels + c];
            ram[j * channels + c] = tmp;
        }
    }
}

SAMPLE render_pcm(SAMPLE* buf, uint16_t osc) {
    if(AMY_IS_SET(synth[osc]->preset)) {
        SAMPLE max_value = 0;
        memorypcm_preset_t rom_local;
        memorypcm_preset_t *preset =
            get_preset_for_preset_number(synth[osc]->preset, &rom_local);
        /* Streamed files get the finer phase grid; ROM/other presets keep
         * the historical 8-bit fraction (bit-identical behaviour). */
        const int pcm_bits = (preset->type == AMY_PCM_TYPE_FILE)
                                 ? PCM_FILE_INDEX_BITS : PCM_INDEX_BITS;
        const float pcm_scale = (float)(1 << pcm_bits);
        float logfreq = msynth[osc]->logfreq;
        // If osc[midi_note] is set, shift the freq by the preset's default base_note.
        if (AMY_IS_SET(synth[osc]->midi_note)) {
            logfreq -= logfreq_for_midi_note(preset->midinote);
        }
        float playback_freq = freq_of_logfreq(preset->log2sr + logfreq);
        uint32_t sample_length = preset->length;
        /* Block to render: the stream buffer normally, or a slice of the
         * reversed read-ahead chunk when scrubbing backwards. */
        const int16_t *block_data = preset->sample_ram;
        /* Back-scrubbed into frame 0: hold the deck audible but silent.
         * Reporting SYNTH_OFF here made the DJ layer re-trigger it on the
         * next rate update, and each re-trigger restarted the osc at frame
         * 0 again — an endless click storm at the start of the file. */
        bool silent_hold = false;
        if (preset->type == AMY_PCM_TYPE_FILE) {
            uint32_t seek_plus_one = atomic_exchange_explicit(
                &preset->pending_seek_frame_plus_one, 0, memory_order_acq_rel);
            if (seek_plus_one != 0) {
                uint32_t frame = seek_plus_one - 1U;
                uint32_t total_frames = preset->file_data_bytes /
                                        (preset->channels * 2U);
                if (frame > total_frames) frame = total_frames;
                uint32_t byte_pos = frame * preset->channels * 2U;
                amy_global.config.amy_external_fseek_hook(
                    preset->file_handle, preset->file_data_offset + byte_pos);
                preset->file_bytes_remaining = preset->file_data_bytes - byte_pos;
                atomic_store_explicit(&preset->current_frame, frame,
                                      memory_order_release);
                preset->rev_valid = false;
                preset->play_frac = 0.0f;
            }
            int32_t direction = atomic_load_explicit(&preset->file_direction,
                                                     memory_order_acquire);
            bool reverse = direction < 0;
            /* The phase step stays positive either way: reverse playback reads
             * the window *before* the play head, flips it in RAM, and walks it
             * forward, so the audio comes out time-reversed. */
            float frames_per_output = fabsf(playback_freq) / (float)AMY_SAMPLE_RATE;
            /* Read size vs. played size: ceil + 1 frame is interpolator
             * read-ahead.  The position advances by `played_f` below —
             * walking it by the read size instead dropped one frame of
             * content every block (~0.4%: the track played short, and the
             * position ran ahead of the audio, so the disc-angle servo had
             * to seek it back every few seconds). */
            uint32_t frames_needed = (uint32_t)ceilf(frames_per_output * AMY_BLOCK_SIZE) + 2;
            float played_f = frames_per_output * (float)AMY_BLOCK_SIZE;
            uint32_t max_frames = AMY_BLOCK_SIZE * PCM_FILE_BUFFER_MULT;
            if (frames_needed > max_frames) {
                frames_needed = max_frames;
            }
            bool reached_start = false;
            if (reverse) {
                uint32_t here = atomic_load_explicit(&preset->current_frame,
                                                     memory_order_acquire);
                /* Refill only when this block would run off the bottom of the
                 * chunk: that keeps the expensive backward read to ~3 per
                 * second instead of one per 5 ms block. */
                bool have = preset->rev_valid && here <= preset->rev_hi &&
                            (preset->rev_hi - here) + frames_needed <= preset->rev_frames;
                if (!have) {
                    const int64_t refill_t0 = esp_timer_get_time();
                    uint32_t want = here < PCM_REVERSE_CHUNK_FRAMES
                                        ? here : PCM_REVERSE_CHUNK_FRAMES;
                    uint32_t rstart = here - want;
                    uint32_t byte_pos = rstart * preset->channels * 2U;
                    amy_global.config.amy_external_fseek_hook(
                        preset->file_handle, preset->file_data_offset + byte_pos);
                    preset->file_bytes_remaining = preset->file_data_bytes - byte_pos;
                    uint32_t got = fill_sample_from_file(preset, want);
                    reverse_file_buffer(preset, got);
                    preset->rev_hi = here;
                    preset->rev_frames = got;
                    preset->rev_valid = (got > 0);
                    const int64_t refill_dt = esp_timer_get_time() - refill_t0;
                    if (refill_dt > s_rev_refill_max_us) {
                        s_rev_refill_max_us = refill_dt;
                    }
                }
                uint32_t off = preset->rev_hi - here;
                uint32_t avail = preset->rev_frames - off;
                sample_length = frames_needed < avail ? frames_needed : avail;
                block_data = preset->sample_ram + (size_t)off * preset->channels;
                if (played_f > (float)sample_length) played_f = (float)sample_length;
                preset->play_frac += played_f;
                uint32_t played = (uint32_t)preset->play_frac;
                preset->play_frac -= (float)played;
                uint32_t next_here = here > played ? here - played : 0;
                atomic_store_explicit(&preset->current_frame, next_here,
                                      memory_order_release);
                reached_start = (next_here == 0);
                /* Ran out of audio at the top of the file: the last chunk is
                 * shorter than one block.  Hold silence instead of ending the
                 * note, or the DJ layer re-triggers it every rate update. */
                silent_hold = (avail < frames_needed);
            } else {
                /* Re-seek to the stored position rather than trusting the
                 * sequential file pointer: the position advances by the
                 * consumed amount below, so the read must be derived from it
                 * too (this also makes direction switches and servo seeks
                 * land exactly). */
                uint32_t start = atomic_load_explicit(&preset->current_frame,
                                                      memory_order_acquire);
                /* Trim: stop at the one-past-last frame set by the editor
                 * (0 = whole file).  Limiting frames_needed makes the
                 * standard end-of-file path below stop the note. */
                uint32_t play_end = atomic_load_explicit(&preset->play_end_frame,
                                                         memory_order_acquire);
                if (play_end != 0) {
                    if (start >= play_end) {
                        synth[osc]->status = SYNTH_OFF;
                        return 0;
                    }
                    uint32_t remaining = play_end - start;
                    if (frames_needed > remaining) frames_needed = remaining;
                }
                uint32_t byte_pos = start * preset->channels * 2U;
                amy_global.config.amy_external_fseek_hook(
                    preset->file_handle, preset->file_data_offset + byte_pos);
                preset->file_bytes_remaining = preset->file_data_bytes - byte_pos;
                preset->rev_valid = false;   /* buffer now holds forward audio */
                sample_length = fill_sample_from_file(preset, frames_needed);
                if (played_f > (float)sample_length) played_f = (float)sample_length;
                preset->play_frac += played_f;
                uint32_t played = (uint32_t)preset->play_frac;
                preset->play_frac -= (float)played;
                atomic_store_explicit(&preset->current_frame, start + played,
                                      memory_order_release);
            }
            if((sample_length != frames_needed || reached_start) && !silent_hold) {
                // reached end of file (or, playing in reverse, the start)
                synth[osc]->status = SYNTH_OFF;
            }
            /* Seed the phase with the sub-frame position carried in
             * play_frac so this block starts exactly where the previous
             * block's timeline ended.  Resetting to 0 lost the carry and
             * the integer position catch-up then skipped ~1 source frame
             * every few blocks — a gritty rattle at low sample rates. */
            synth[osc]->phase = reverse ? 0 : F2P(preset->play_frac / pcm_scale);
        }
        if (silent_hold) {
            return 0;
        }
        if (preset->sample_ram == NULL || sample_length == 0) {
            synth[osc]->status = SYNTH_OFF;
            return 0;
        }

        SAMPLE amp = F2S(msynth[osc]->amp);
        PHASOR step = F2P((playback_freq / (float)AMY_SAMPLE_RATE) / pcm_scale);
        const LUTSAMPLE* table = block_data;
        uint32_t base_index = INT_OF_P(synth[osc]->phase, pcm_bits);
        for(uint16_t i=0; i < AMY_BLOCK_SIZE; i++) {
            SAMPLE frac = S_FRAC_OF_P(synth[osc]->phase, pcm_bits);
            LUTSAMPLE b = 0;
            LUTSAMPLE c = 0;
            uint32_t next_index = base_index + 1;
            if (base_index >= sample_length) {
                if (preset->type != AMY_PCM_TYPE_FILE) {
                    synth[osc]->status = SYNTH_OFF;
                }
                buf[i] = 0;
                continue;
            }
            if (preset->channels == 2) {
                uint32_t base_offset = base_index * 2;
                uint32_t next_offset = next_index * 2;
                if (synth[osc]->wave == PCM_LEFT) {
                    b = table[base_offset];
                    c = (next_index < sample_length) ? table[next_offset] : b;
                } else if (synth[osc]->wave == PCM_RIGHT) {
                    b = table[base_offset + 1];
                    c = (next_index < sample_length) ? table[next_offset + 1] : b;
                } else { // PCM or PCM_MIX
                    LUTSAMPLE bl = table[base_offset];
                    LUTSAMPLE br = table[base_offset + 1];
                    b = (LUTSAMPLE)(((int32_t)bl + (int32_t)br) / 2);
                    if (next_index < sample_length) {
                        LUTSAMPLE cl = table[next_offset];
                        LUTSAMPLE cr = table[next_offset + 1];
                        c = (LUTSAMPLE)(((int32_t)cl + (int32_t)cr) / 2);
                    } else {
                        c = b;
                    }
                }
            } else {
                b = table[base_index];
                c = (next_index < sample_length) ? table[next_index] : b;
            }
            SAMPLE sample = L2S(b) + MUL4_SS(L2S(c - b), frac);
            synth[osc]->phase = P_WRAPPED_SUM(synth[osc]->phase, step);
            base_index = INT_OF_P(synth[osc]->phase, pcm_bits);

            if(preset->type != AMY_PCM_TYPE_FILE) {
                // For non-file samples, we have to check for end of sample/looping.
                if(base_index >= sample_length) { // end
                    synth[osc]->status = SYNTH_OFF;// is this right?
                    sample = 0;
                } else {
                    if(msynth[osc]->feedback > 0) { // still looping.  The feedback flag is cleared by pcm_note_off.
                        if(base_index >= preset->loopend) { // loopend
                            // back to loopstart
                            int32_t loop_len = preset->loopend - preset->loopstart;
                            synth[osc]->phase -= F2P(loop_len / (float)(1 << PCM_INDEX_BITS));
                            base_index -= loop_len;
                        }
                    }
                }
            }
            SAMPLE value = buf[i] + MUL4_SS(amp, sample);
            buf[i] = value;   
            if (value < 0) value = -value;
            if (value > max_value) max_value = value;  
        }
        //printf("render_pcm: osc %d preset %d len %d base_ix %d phase %f step %f tablestep %f amp %f\n",
        //       osc, synth[osc]->preset, preset->length, base_index, P2F(synth[osc]->phase), P2F(step), (1 << PCM_INDEX_BITS) * P2F(step), S2F(msynth[osc]->amp));
        return max_value; 
        // i don't believe we ever need to detect silence in a sample. it will shut itself off at the end.
    }
    return 0;
}


SAMPLE compute_mod_pcm(uint16_t osc) {
    if(AMY_IS_SET(synth[osc]->preset)) {
        SAMPLE buf[AMY_BLOCK_SIZE];
        memset(buf, 0, sizeof(buf));
        render_pcm(buf, osc);
        return buf[0];
    }
    return 0;
}


int pcm_load_file() {
    // We pass the inputs to this as aliases in the amy_global structure. This is to not destroy the MP heap for amy->AMYboard
    uint8_t midinote = amy_global.transfer_stored_bytes;
    uint16_t preset_number = amy_global.transfer_file_handle;
    char * filename = amy_global.transfer_filename;

    pcm_unload_preset(preset_number);
    if (filename == NULL || filename[0] == '\0') {
        return 0;
    }
    if (amy_global.config.amy_external_fopen_hook == NULL || amy_global.config.amy_external_fclose_hook == NULL) {
        fprintf(stderr, "fopen hook not enabled on platform\n");
        return 0;
    }
    uint32_t handle = amy_global.config.amy_external_fopen_hook((char *)filename, "rb");
    if (handle == 0) {
        fprintf(stderr, "Could not open file %s\n", filename);
        return 0;
    }
    wave_info_t info = {0};
    uint32_t data_bytes = 0;
    uint32_t data_offset = 0;
    if (!wave_parse_header(handle, &info, &data_bytes, &data_offset)) {
        fprintf(stderr, "Could not parse WAVE file %s\n", filename);
        amy_global.config.amy_external_fclose_hook(handle);
        return 0;
    }
    uint32_t total_frames = 0;
    if (info.channels > 0) {
        total_frames = data_bytes / (info.channels * 2);
    }
    uint32_t buffer_frames = AMY_BLOCK_SIZE * PCM_FILE_BUFFER_MULT;
    memorypcm_ll_t *new_preset_pointer = malloc_caps(
        sizeof(memorypcm_ll_t) + sizeof(memorypcm_preset_t) + buffer_frames * sizeof(int16_t),
        amy_global.config.ram_caps_sample);
    if (new_preset_pointer == NULL) {
        fprintf(stderr, "No RAM left for sample load\n");
        return 0;
    }
    new_preset_pointer->next = memorypcm_ll_start;
    memorypcm_ll_start = new_preset_pointer;
    new_preset_pointer->preset_number = preset_number;
    memorypcm_preset_t *memory_preset =
        (memorypcm_preset_t *)(((uint8_t *)new_preset_pointer) + sizeof(memorypcm_ll_t));
    strncpy(memory_preset->filename, filename, MAX_FILENAME_LEN - 1);
    memory_preset->filename[MAX_FILENAME_LEN - 1] = '\0';
    memory_preset->channels = info.channels;
    memory_preset->samplerate = info.sample_rate;
    memory_preset->log2sr = log2f((float)info.sample_rate / ZERO_LOGFREQ_IN_HZ);
    memory_preset->midinote = midinote;
    memory_preset->length = total_frames;
    memory_preset->type = AMY_PCM_TYPE_FILE;
    memory_preset->file_bytes_remaining = total_frames * info.channels * 2;
    memory_preset->file_data_offset = data_offset;
    memory_preset->file_data_bytes = data_bytes;
    atomic_init(&memory_preset->current_frame, 0);
    atomic_init(&memory_preset->pending_seek_frame_plus_one, 0);
    atomic_init(&memory_preset->file_direction, 1);
    /* "No trim": the preset comes from malloc_caps(), so leaving this
     * uninitialised made the stream stop at a random frame count and the DJ
     * layer restart it forever — heard as continuous crackle. */
    atomic_init(&memory_preset->play_end_frame, 0);
    memory_preset->play_frac = 0.0f;
    memory_preset->rev_hi = 0;
    memory_preset->rev_frames = 0;
    memory_preset->rev_valid = false;
    memory_preset->file_handle = handle;
    /* Room for a whole reverse read-ahead chunk, not just one block: the
     * same buffer doubles as the back-scrub window (see render_pcm()). */
    memory_preset->sample_ram = malloc_caps(PCM_REVERSE_CHUNK_FRAMES * info.channels * sizeof(int16_t),
                                                     amy_global.config.ram_caps_sample);
    if (memory_preset->sample_ram == NULL) {
        fprintf(stderr, "No RAM left for file stream buffer\n");
        amy_global.config.amy_external_fclose_hook(handle);
        memorypcm_ll_start = new_preset_pointer->next;
        free(new_preset_pointer);
        return 0;
    }
    new_preset_pointer->preset = memory_preset;
    printf("[AMY PCM] preset=%u rate=%lu channels=%u frames=%lu file=%s\n",
           preset_number, (unsigned long)info.sample_rate, info.channels,
           (unsigned long)total_frames, filename);
    return 1;
}

int pcm_seek_file_preset(uint16_t preset_number, uint32_t frame)
{
    memorypcm_preset_t *preset = get_preset_for_preset_number(preset_number, NULL);
    if (!preset || preset->type != AMY_PCM_TYPE_FILE || preset->channels == 0) return 0;
    uint32_t total_frames = preset->file_data_bytes / (preset->channels * 2U);
    if (frame > total_frames) frame = total_frames;
    atomic_store_explicit(&preset->current_frame, frame, memory_order_release);
    atomic_store_explicit(&preset->pending_seek_frame_plus_one, frame + 1U,
                          memory_order_release);
    return 1;
}

/* Select forward (+1) or reverse (-1) playout for a streamed file preset.
 * Reverse is implemented by flipping each freshly-read window in RAM, so the
 * preset position (and therefore the reported progress) walks backwards. */
int pcm_set_file_direction(uint16_t preset_number, int8_t direction)
{
    memorypcm_preset_t *preset = get_preset_for_preset_number(preset_number, NULL);
    if (!preset || preset->type != AMY_PCM_TYPE_FILE) return 0;
    atomic_store_explicit(&preset->file_direction, direction < 0 ? -1 : 1,
                          memory_order_release);
    return 1;
}

int pcm_get_file_progress(uint16_t preset_number, uint32_t *current_frame,
                          uint32_t *total_frames, uint32_t *sample_rate)
{
    memorypcm_preset_t *preset = get_preset_for_preset_number(preset_number, NULL);
    if (!preset || preset->type != AMY_PCM_TYPE_FILE || preset->channels == 0) return 0;
    uint32_t total = preset->file_data_bytes / (preset->channels * 2U);
    uint32_t current = atomic_load_explicit(&preset->current_frame,
                                            memory_order_acquire);
    if (current > total) current = total;
    if (current_frame) *current_frame = current;
    if (total_frames) *total_frames = total;
    if (sample_rate) *sample_rate = preset->samplerate;
    return 1;
}

/* Static format info for a streamed file preset (channels included).
 * Returns 1 when the preset is a loaded file. */
int pcm_get_file_info(uint16_t preset_number, uint32_t *sample_rate,
                      uint8_t *channels, uint32_t *total_frames)
{
    memorypcm_preset_t *preset = get_preset_for_preset_number(preset_number, NULL);
    if (!preset || preset->type != AMY_PCM_TYPE_FILE || preset->channels == 0) return 0;
    if (sample_rate)  *sample_rate = preset->samplerate;
    if (channels)     *channels = preset->channels;
    if (total_frames) *total_frames = preset->file_data_bytes / (preset->channels * 2U);
    return 1;
}

/* Trim range for a streamed file preset: playback runs [start, end).
 * end_frame == 0 means "to end of file".  Read at every block by the
 * forward-stream path; the trim editor updates it live. */
void pcm_set_file_trim(uint16_t preset_number, uint32_t start_frame,
                       uint32_t end_frame)
{
    memorypcm_preset_t *preset = get_preset_for_preset_number(preset_number, NULL);
    if (!preset || preset->type != AMY_PCM_TYPE_FILE) return;
    atomic_store_explicit(&preset->play_end_frame, end_frame,
                          memory_order_release);
    (void)start_frame;  /* start is applied by seeking (pcm_seek_file_preset) */
}


// load mono samples (let python parse wave files) into preset # 
// set loopstart, loopend, midinote, samplerate (and log2sr)
// return the allocated sample ram that AMY will fill in.
int16_t * pcm_load(uint16_t preset_number, uint32_t length, uint32_t samplerate, uint8_t channels, uint8_t midinote, uint32_t loopstart, uint32_t loopend) {
    // if preset was already a memorypcm, we need to unload it
    pcm_unload_preset(preset_number); // this is a no-op if preset doesn't exist or is a const pcm
    // now alloc a new LL entry and preset (the old LL entry is removed with pcm_unload_preset)
    memorypcm_ll_t *new_preset_pointer = malloc_caps(sizeof(memorypcm_ll_t) + sizeof(memorypcm_preset_t) + length * channels * sizeof(int16_t),
						     amy_global.config.ram_caps_sample);
    if(new_preset_pointer  == NULL) {
        fprintf(stderr, "No RAM left for sample load\n");
        return NULL; // no ram for sample
    }
    new_preset_pointer->next = memorypcm_ll_start;
    memorypcm_ll_start = new_preset_pointer;
    new_preset_pointer->preset_number = preset_number;
    memorypcm_preset_t *memory_preset = (memorypcm_preset_t *)(((uint8_t *)new_preset_pointer) + sizeof(memorypcm_ll_t));
    memory_preset->samplerate = samplerate;
    memory_preset->log2sr = log2f((float)samplerate / ZERO_LOGFREQ_IN_HZ);
    memory_preset->midinote = midinote;
    memory_preset->loopstart = loopstart;
    memory_preset->length = length;
    memory_preset->channels = channels;
    memory_preset->filename[0] = '\0';
    memory_preset->file_bytes_remaining = 0;
    memory_preset->file_handle = 0;
    atomic_init(&memory_preset->play_end_frame, 0);
    memory_preset->type = AMY_PCM_TYPE_MEMORY;
    memory_preset->sample_ram = (int16_t *)(((uint8_t *)memory_preset) + sizeof(memorypcm_preset_t));
    if(loopend == 0) {  // loop whole sample
        memory_preset->loopend = memory_preset->length-1;
    } else {
        memory_preset->loopend = loopend;
    }
    new_preset_pointer->preset = memory_preset;
    return memory_preset->sample_ram;
}

void pcm_unload_preset(uint16_t preset_number) {
    // run through the LL looking for the preset
    memorypcm_ll_t **preset_pointer = &memorypcm_ll_start;
    while(*preset_pointer != NULL) {
        if((*preset_pointer)->preset_number == preset_number) {
            memorypcm_ll_t *next = (*preset_pointer)->next;
            fclose_if_file((*preset_pointer)->preset);
            if ((*preset_pointer)->preset->type == AMY_PCM_TYPE_FILE) {
                free((*preset_pointer)->preset->sample_ram);
            }
            // free the memory we allocated
            free((*preset_pointer));
            // close up the list
            *preset_pointer = next;
            return;
        } else {
            preset_pointer = &(*preset_pointer)->next;
        }
    }
    //fprintf(stderr, "pcm_unload_preset: preset %d not found\n", preset_number);  // This happens during a routine load_preset.
}

void pcm_unload_all_presets() {
    memorypcm_ll_t *preset_pointer = memorypcm_ll_start;
    while(preset_pointer != NULL) {
        memorypcm_ll_t *next_pointer = preset_pointer->next;
        fclose_if_file(preset_pointer->preset);
        free(preset_pointer);
        // Go to the next one
        preset_pointer = next_pointer;
    }
    memorypcm_ll_start = NULL;
}
