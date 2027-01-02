// pcm.c

#include "amy.h"
#include "transfer.h"
#include "mp3_stream.h"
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
    bool is_mp3;
    mp3_stream_t *mp3;
    uint8_t channels;
    /* Bytes per sample in the streamed file: 2 = 16-bit, 3 = 24-bit,
     * 4 = 32-bit (RAM presets and ROM tables are always 2).  The stream
     * buffer and the render path are 16-bit; wider files are narrowed as
     * they are read (wave_read_pcm_frames_s16). */
    uint8_t bytes_per_sample;
    uint32_t file_handle;
    /* Independent handle for the prefetch task.  FatFs here is reentrant with
     * no duplicate-open lock (FF_FS_REENTRANT=1, FF_FS_LOCK=0), so a second
     * open of the same file has its own position: the render task never has
     * to wait for an in-flight prefetch (which is what made scratching
     * stutter — the seek after a platter reversal queued behind a 40 ms
     * read). */
    uint32_t pf_handle;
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
     * sample_ram[0] is source frame rev_hi.  Unused playing forward. */
    uint32_t rev_hi;
    uint32_t rev_frames;
    bool rev_valid;
    /* Forward read-ahead chunk, sharing the same sample_ram buffer.  Doing
     * one SD seek+read per audio block put a blocking transaction on the
     * render task 187 times a second; the card occasionally took 13-31 ms
     * inside it, measured as ~11 blocks/s overrunning the 5.33 ms budget.
     * fwd_start is the absolute source frame held at sample_ram[0]. */
    uint32_t fwd_start;
    uint32_t fwd_frames;
    bool fwd_valid;
    /* Order of the active half (fwd_base): +1 forward, -1 reversed, 0 empty.
     * A direction change reverses the active half in RAM instead of dropping
     * both buffers and forcing synchronous SD reads on the render task. */
    int8_t buf_dir;
    uint32_t fwd_base;      /* 0 or 1: which half of sample_ram is playing */
    uint32_t pf_start;      /* prefetch chunk: absolute source frame          */
    uint32_t pf_frames;
    uint32_t pf_want;
    volatile int pf_state;  /* PCM_PF_* */
    volatile int8_t pf_dir; /* request direction: +1 forward, -1 reverse */
    /* Bumped whenever a pending prefetch is invalidated (seek, direction
     * change).  A read that was already in flight when it happened must not
     * be published as ready — it may have been written into a half that the
     * reverse path has since taken over. */
    volatile uint32_t pf_gen;
    /* Timestamp of the latest scrub event (a seek that missed the stream
     * buffer or a reverse-playback block) and of the one before it.  While
     * the deck is being scratched those events come back to back, and
     * prefetching through that is counter-productive: the render's own
     * refill then queues behind a prefetch read on the SD host, which
     * starved the DAC (26-100 blocks/s measured while scrubbing).  The
     * 750 ms of calm before prefetching resumes keeps a scratch that pauses
     * for a moment from dragging the card back in.  Only a burst of events
     * holds prefetch off: a fresh play or a single isolated seek (servo
     * correction, restart) is not a scratch, and waiting out 750 ms of
     * synchronous fallback reads there starved the DAC at the start of every
     * play. */
    int64_t scrub_event_us;
    int64_t scrub_prev_event_us;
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

/* Sample width of a preset's file data; 16-bit unless the WAV header said
 * otherwise.  File positions and the frame counts above are computed from
 * this instead of assuming 2 bytes per sample. */
static inline uint32_t pcm_bytes_per_sample(const memorypcm_preset_t *preset) {
    uint8_t b = preset->bytes_per_sample;
    return (b >= 2 && b <= 4) ? (uint32_t)b : 2U;
}

static inline uint32_t pcm_bytes_per_frame(const memorypcm_preset_t *preset) {
    return (uint32_t)preset->channels * pcm_bytes_per_sample(preset);
}

static bool pcm_filename_is_mp3(const char *filename) {
    if (!filename) return false;
    size_t len = strlen(filename);
    if (len < 4) return false;
    const char *ext = filename + len - 4;
    return ext[0] == '.' &&
           (ext[1] == 'm' || ext[1] == 'M') &&
           (ext[2] == 'p' || ext[2] == 'P') &&
           ext[3] == '3';
}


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

/* Stream buffer: allocated once per open file preset, and used both ways —
 * two halves for forward playback + prefetch, one window for back-scrubbing
 * (see render_pcm()). */
#define PCM_STREAM_BUFFER_FRAMES (AMY_BLOCK_SIZE * 192)

/* Forward streaming treats the same buffer as two halves: one is played while
 * the other is refilled by pcm_service_prefetch() from its own task.
 *
 * Doing the read on the audio render task is what it replaced: one read per
 * block (187/s) measured 13-31 ms stalls, and one 64 KB read measured 39 ms
 * average / 47 ms worst — most of the 53 ms I2S ring, i.e. the DAC starves
 * (measured: 22 blocks/s offered to an already-drained ring).  ~1.6 MB/s is
 * all this card delivers, so the read must overlap playback, not preempt it.
 * Each half is 96 blocks = ~512 ms of audio at 1x (~205 ms at 2.5x), and a
 * 96 KB half-chunk read takes ~70-100 ms, so the prefetch has ample margin. */
#define PCM_FWD_HALF_FRAMES (PCM_STREAM_BUFFER_FRAMES / 2)   /* one buffer half */
/* Each new chunk overlaps the previous half by half a chunk, so when the
 * play head enters it, it lands near the middle (~8k frames = ~186 ms at
 * 44.1 kHz of history behind and ahead).  Direction turns during a scratch
 * can then be served from the same RAM window instead of an SD read. */
#define PCM_FWD_OVERLAP_FRAMES (PCM_FWD_HALF_FRAMES / 2)
/* Synchronous read used when a prefetch is not available.  Kept short (4
 * blocks = 4 KB) because this is the stall the DAC has to ride out; the
 * wait-for-prefetch path above covers the case where a bigger read is already
 * in flight. */
#define PCM_FWD_FALLBACK_FRAMES (AMY_BLOCK_SIZE * 4)
/* How much audio remains in the window before the next chunk is requested.
 * 8192 frames is ~186 ms at 44.1 kHz — plenty for a ~96 KB SD read, while
 * leaving a quiet margin below the half-window so rapid scratches that flip
 * direction early do not keep launching cancelled prefetches. */
#define PCM_FWD_PLAY_FRAMES (AMY_BLOCK_SIZE * 32)
/* Reverse streaming uses the same two halves as a double buffer: one plays
 * the current reversed chunk while pcm_service_prefetch() fills the other
 * half with the next lower chunk.  A chunk is a full half (~512 ms at 1x,
 * ~205 ms at the 2.5x reverse ceiling), so a seek+read fits inside the
 * playback time of the chunk it overlaps.  The 8-block chunks this replaces
 * did the read synchronously on the audio task (measured 23-25 ms per read),
 * starving the DAC to ~103 blocks/s against the ideal 187.5. */
#define PCM_REVERSE_CHUNK_FRAMES PCM_FWD_HALF_FRAMES
#define PCM_REVERSE_OVERLAP_FRAMES (PCM_FWD_HALF_FRAMES / 2)
/* Short bridging read while an in-flight reverse prefetch finishes (it runs
 * on the audio task, so it stays short). */
#define PCM_REVERSE_FALLBACK_FRAMES (AMY_BLOCK_SIZE * 16)
/* MP3 uses a double-sized stream buffer: the decoder is much slower than an
 * SD read, and USB-audio host tasks + AMY fill leave only ~60% of a core.  A
 * 49k-frame half (557 ms of runahead) gives the decoder enough slack to ride
 * out CPU jitter and SD-card stalls without silent_hold blocks. */
#define PCM_MP3_STREAM_BUFFER_FRAMES (AMY_BLOCK_SIZE * 384)
#define PCM_MP3_HALF_FRAMES (PCM_MP3_STREAM_BUFFER_FRAMES / 2)
#define PCM_MP3_OVERLAP_FRAMES (PCM_MP3_HALF_FRAMES / 2)
/* First asynchronous chunk after an uncovered MP3 seek or scrub: the new
 * portion of a half chunk, so the following full prefetch can copy this whole
 * window as overlap and decode only the other half while this chunk plays. */
#define PCM_MP3_URGENT_FRAMES (PCM_MP3_HALF_FRAMES - PCM_MP3_OVERLAP_FRAMES)
static inline uint32_t pcm_stream_half_frames(const memorypcm_preset_t *p)
{
    return (p != NULL && p->is_mp3) ? PCM_MP3_HALF_FRAMES : PCM_FWD_HALF_FRAMES;
}
static inline uint32_t pcm_stream_overlap_frames(const memorypcm_preset_t *p)
{
    return (p != NULL && p->is_mp3) ? PCM_MP3_OVERLAP_FRAMES
                                    : PCM_FWD_OVERLAP_FRAMES;
}

#define PCM_PF_IDLE    0
#define PCM_PF_REQUEST 1
#define PCM_PF_READY   2
/* Calm required after a burst of scrub events before forward prefetching
 * resumes, and the window within which two events count as a burst. */
#define PCM_SCRUB_CALM_US 750000

static inline bool pcm_scrub_hold(const memorypcm_preset_t *preset,
                                  int64_t now_us) {
    if (preset->is_mp3) return false;
    if (preset->scrub_event_us == 0) return false;
    if (now_us - preset->scrub_event_us >= PCM_SCRUB_CALM_US) return false;
    return preset->scrub_prev_event_us != 0 &&
           preset->scrub_event_us - preset->scrub_prev_event_us <= PCM_SCRUB_CALM_US;
}

static inline void pcm_note_scrub_event(memorypcm_preset_t *preset,
                                        int64_t now_us) {
    preset->scrub_prev_event_us = preset->scrub_event_us;
    preset->scrub_event_us = now_us;
}

/* Longest backward refill seen, in microseconds.  That stall is the reason the
 * I2S ring has to be deep (see LOCAL_I2S_DMA_DESC_NUM in amy_bridge.cpp): the
 * DAC must keep playing through it.  Exposed so the depth is chosen from a
 * measurement instead of an estimate. */
/* Per-oscillator output gate for the streamed Turntable deck.  At a held stop
 * the frozen PCM sample is a constant (DC) value; fading the oscillator gain
 * to zero across the old one-block envelope ramp still leaves an audible pop.
 * The gate ramps over 30 ms in output-sample time, independently of the
 * playback rate, and is opened/closed only by the DJ transport edges.  It is
 * keyed by oscillator (not preset) because the sampler voices share the same
 * streamed-file preset. */
#define PCM_GATE_OSCS 256
#define PCM_GATE_FULL ((SAMPLE)(1 << S_FRAC_BITS))
#define PCM_GATE_FADE_MS 30
#define PCM_GATE_STEP F2S(1.0f / ((PCM_GATE_FADE_MS / 1000.0f) * (float)AMY_SAMPLE_RATE))
static _Atomic int32_t s_osc_gate_gain[PCM_GATE_OSCS];
static _Atomic int32_t s_osc_gate_target[PCM_GATE_OSCS];
static bool s_osc_gate_ready;
/* A hard seek while the deck is audible moves the waveform to another part
 * of the file in one sample — an audible click (heard at every servo
 * correction and direction-flip align).  Smooth that step over 20 ms with a
 * linearly decaying correction so the first sample after the seek matches
 * the previous output and the true waveform returns seamlessly. */
#define PCM_DECLICK_SAMPLES 960
static SAMPLE s_declick_last_out[PCM_GATE_OSCS];
static SAMPLE s_declick_acc[PCM_GATE_OSCS];
static SAMPLE s_declick_step[PCM_GATE_OSCS];
static uint16_t s_declick_left[PCM_GATE_OSCS];
static bool s_declick_valid[PCM_GATE_OSCS];

static void pcm_osc_gate_init(void)
{
    if (s_osc_gate_ready) return;
    for (int i = 0; i < PCM_GATE_OSCS; ++i) {
        atomic_init(&s_osc_gate_gain[i], (int32_t)PCM_GATE_FULL);
        atomic_init(&s_osc_gate_target[i], (int32_t)PCM_GATE_FULL);
    }
    s_osc_gate_ready = true;
}

void pcm_osc_gate_open(uint16_t osc, bool open)
{
    pcm_osc_gate_init();
    if (osc >= PCM_GATE_OSCS) return;
    atomic_store_explicit(&s_osc_gate_target[osc],
                          open ? (int32_t)PCM_GATE_FULL : 0,
                          memory_order_release);
}

void pcm_osc_gate_reset(uint16_t osc)
{
    pcm_osc_gate_init();
    if (osc >= PCM_GATE_OSCS) return;
    atomic_store_explicit(&s_osc_gate_gain[osc], 0, memory_order_relaxed);
    atomic_store_explicit(&s_osc_gate_target[osc], 0, memory_order_release);
    s_declick_left[osc] = 0;
    s_declick_acc[osc] = 0;
    s_declick_step[osc] = 0;
    s_declick_valid[osc] = false;
}

bool pcm_osc_gate_is_closed(uint16_t osc)
{
    pcm_osc_gate_init();
    if (osc >= PCM_GATE_OSCS) return false;
    return atomic_load_explicit(&s_osc_gate_target[osc], memory_order_acquire) == 0 &&
           atomic_load_explicit(&s_osc_gate_gain[osc], memory_order_relaxed) == 0;
}

/* Guards the stream handle the render task seeks before reading.  The
 * prefetch task uses its own handle (see pf_handle), so this is uncontended
 * in practice and kept only so a future reader on another task cannot
 * interleave a seek with the render's. */
#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
static SemaphoreHandle_t s_file_mutex;
static SemaphoreHandle_t s_buffer_mutex;
static void pcm_file_lock(void) {
    if (s_file_mutex) xSemaphoreTake(s_file_mutex, portMAX_DELAY);
}
static void pcm_file_unlock(void) {
    if (s_file_mutex) xSemaphoreGive(s_file_mutex);
}
/* Protects the active stream buffer from being read for an overlap copy
 * while the render task reverses it in place on a direction flip. */
static void pcm_buffer_lock(void) {
    if (s_buffer_mutex) xSemaphoreTake(s_buffer_mutex, portMAX_DELAY);
}
static void pcm_buffer_unlock(void) {
    if (s_buffer_mutex) xSemaphoreGive(s_buffer_mutex);
}
void pcm_streaming_init(void) {
    if (s_file_mutex == NULL) s_file_mutex = xSemaphoreCreateMutex();
    if (s_buffer_mutex == NULL) s_buffer_mutex = xSemaphoreCreateMutex();
    pcm_osc_gate_init();
}
#else
#define pcm_file_lock()   do {} while (0)
#define pcm_file_unlock() do {} while (0)
#define pcm_buffer_lock() do {} while (0)
#define pcm_buffer_unlock() do {} while (0)
void pcm_streaming_init(void) { pcm_osc_gate_init(); }
#endif

static volatile int64_t s_rev_refill_max_us;

int64_t pcm_reverse_refill_max_us(void) { return s_rev_refill_max_us; }


/* Actual media-read throughput: bytes returned and time spent inside the
 * streamed-file read hook (including 16-bit narrowing).  Used by the
 * Turntable telemetry to verify the card stays above 1 MB/s while streaming. */
static uint64_t s_file_read_bytes;
static int64_t  s_file_read_busy_us;
static uint32_t s_file_read_calls;
#ifdef ESP_PLATFORM
static portMUX_TYPE s_io_stats_mux = portMUX_INITIALIZER_UNLOCKED;
#endif

void pcm_file_read_stats(uint64_t *bytes, int64_t *busy_us, uint32_t *calls)
{
#ifdef ESP_PLATFORM
    portENTER_CRITICAL(&s_io_stats_mux);
#endif
    if (bytes)   *bytes   = s_file_read_bytes;
    if (busy_us) *busy_us = s_file_read_busy_us;
    if (calls)   *calls   = s_file_read_calls;
#ifdef ESP_PLATFORM
    portEXIT_CRITICAL(&s_io_stats_mux);
#endif
}

static void pcm_io_account(uint32_t bytes, int64_t busy_us)
{
#ifdef ESP_PLATFORM
    portENTER_CRITICAL(&s_io_stats_mux);
#endif
    s_file_read_bytes += bytes;
    s_file_read_busy_us += busy_us;
    ++s_file_read_calls;
#ifdef ESP_PLATFORM
    portEXIT_CRITICAL(&s_io_stats_mux);
#endif
}

/* Forward read-ahead census: how often the chunk is refilled and how long the
 * seek+read blocks the render task when it is.  Exposed so the bridge can tell
 * an SD stall apart from a compute stall. */
static volatile int64_t  s_fwd_refill_max_us;
static volatile int64_t  s_fwd_refill_sum_us;
static volatile uint32_t s_fwd_refills;

void pcm_fwd_refill_stats(uint32_t *count, int64_t *max_us, int64_t *avg_us) {
    *count = s_fwd_refills;
    *max_us = s_fwd_refill_max_us;
    *avg_us = s_fwd_refills ? s_fwd_refill_sum_us / (int64_t)s_fwd_refills : 0;
    s_fwd_refills = 0;
    s_fwd_refill_max_us = 0;
    s_fwd_refill_sum_us = 0;
}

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
    if (preset->pf_handle != 0 && amy_global.config.amy_external_fclose_hook != NULL) {
        amy_global.config.amy_external_fclose_hook(preset->pf_handle);
        preset->pf_handle = 0;
    }
}

void pcm_note_on(uint16_t osc) {
    if(AMY_IS_SET(synth[osc]->preset)) {
        memorypcm_preset_t rom_local;
        memorypcm_preset_t *preset =
            get_preset_for_preset_number(synth[osc]->preset, &rom_local);
        if (preset->type == AMY_PCM_TYPE_FILE) {
            if (preset->file_handle != 0) {
                /* This runs on the audio path (every deck re-trigger, via
                 * reset_osc), so it must not touch the card.  It used to
                 * re-parse the WAV header here — several small reads that
                 * queued behind a prefetch and measured as 20 ms inside
                 * amy_execute_deltas(), starving the DAC while scratching.
                 * The load path filled all of this in already; only a preset
                 * that somehow has no format yet falls back to the parse. */
                if (!preset->is_mp3 &&
                    (preset->file_data_offset == 0 || preset->channels == 0)) {
                    wave_info_t info = {0};
                    uint32_t data_bytes = 0;
                    uint32_t data_offset = 0;
                    amy_global.config.amy_external_fseek_hook(preset->file_handle, 0);
                    if (!wave_parse_header(preset->file_handle, &info, &data_bytes,
                                           &data_offset)) {
                        amy_global.config.amy_external_fclose_hook(preset->file_handle);
                        preset->file_handle = 0;
                        data_bytes = 0;
                    }
                    preset->channels = info.channels;
                    preset->samplerate = info.sample_rate;
                    preset->log2sr = log2f((float)info.sample_rate / ZERO_LOGFREQ_IN_HZ);
                    preset->bytes_per_sample = info.bytes_per_sample;
                    preset->file_data_offset = data_offset;
                    preset->file_data_bytes = data_bytes;
                }
                /* No seek either: with read-ahead the file position is
                 * irrelevant (every read seeks explicitly), and the play
                 * head has not moved, so the buffered chunk is still valid.
                 * A re-trigger therefore costs no SD access at all. */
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


static uint32_t fill_sample_from_file_at(memorypcm_preset_t *preset_p,
                                         int16_t *dest, uint32_t frames_needed);

uint32_t fill_sample_from_file(memorypcm_preset_t *preset_p, uint32_t frames_needed) {
    return fill_sample_from_file_at(preset_p, preset_p->sample_ram, frames_needed);
}

static uint32_t fill_sample_from_file_at(memorypcm_preset_t *preset_p,
                                         int16_t *dest, uint32_t frames_needed) {
    //fprintf(stderr, "fsff %ld frames\n", frames_needed);
    if (preset_p->is_mp3) {
        /* MP3 streams are decoded by the reader task into the PCM window;
         * the render task must never decode MPEG frames synchronously. */
        return 0;
    }
    uint32_t bytes_per_frame = pcm_bytes_per_frame(preset_p);
    uint32_t frames_available = 0;
    if (bytes_per_frame > 0) {
        frames_available = preset_p->file_bytes_remaining / bytes_per_frame;
    }
    if (frames_available > 0 && frames_needed > frames_available) {
        frames_needed = frames_available;
    }
    const int64_t read_t0 = esp_timer_get_time();
    uint32_t frames_read = wave_read_pcm_frames_s16(
        preset_p->file_handle,
        preset_p->channels,
        (uint8_t)pcm_bytes_per_sample(preset_p),
        &preset_p->file_bytes_remaining,
        dest,
        frames_needed);
    const int64_t read_dt = esp_timer_get_time() - read_t0;
    const uint32_t read_bytes = frames_read * pcm_bytes_per_frame(preset_p);
    pcm_io_account(read_bytes, read_dt);
    return frames_read;
}

/* Flip a freshly-read window in place so that playing it forward walks
 * backwards through the file.  Reverse playback still uses a positive step,
 * which is why the direction lives in the buffer order, not in the phase. */
static void reverse_file_buffer_at(int16_t *ram, uint8_t channels, uint32_t frames) {
    if (ram == NULL || channels == 0 || frames < 2) return;
    if (channels == 2 && (((uintptr_t)ram) & 3u) == 0) {
        uint32_t *pairs = (uint32_t *)ram;
        uint32_t i = 0, j = frames;
        while (i < --j) {
            uint32_t tmp = pairs[i];
            pairs[i] = pairs[j];
            pairs[j] = tmp;
            ++i;
        }
        return;
    }
    for (uint32_t i = 0, j = frames - 1; i < j; ++i, --j) {
        for (uint8_t c = 0; c < channels; ++c) {
            int16_t tmp = ram[i * channels + c];
            ram[i * channels + c] = ram[j * channels + c];
            ram[j * channels + c] = tmp;
        }
    }
}

/* Copy the part of an MP3 prefetch window that is already decoded in the
 * active half of the stream buffer, so the decoder only produces the new
 * frames.  Keeping a WAV-sized overlap then costs decoder time no more than
 * a contiguous forward stream.  The caller holds pcm_buffer_lock(). */
static uint32_t pcm_mp3_copy_overlap(memorypcm_preset_t *preset, int8_t dir,
                                     uint32_t start, uint32_t want,
                                     int16_t *dest)
{
    if (!preset->is_mp3 || want == 0 ||
        preset->sample_ram == NULL || preset->channels == 0) {
        return 0;
    }
    const size_t frame_bytes = (size_t)preset->channels * sizeof(int16_t);
    if (dir > 0) {
        if (!preset->fwd_valid || preset->buf_dir <= 0 ||
            preset->fwd_frames == 0) {
            return 0;
        }
        const uint32_t active_end = preset->fwd_start + preset->fwd_frames;
        if (start < preset->fwd_start || start >= active_end) return 0;
        uint32_t frames = active_end - start;
        if (frames > want) frames = want;
        if (frames == 0) return 0;
        const uint32_t src_off = start - preset->fwd_start;
        const int16_t *src = preset->sample_ram +
            ((size_t)preset->fwd_base * pcm_stream_half_frames(preset) + src_off) *
                preset->channels;
        memcpy(dest, src, (size_t)frames * frame_bytes);
        return frames;
    }

    if (!preset->rev_valid || preset->buf_dir >= 0 ||
        preset->rev_frames == 0) {
        return 0;
    }
    const uint32_t top = start + want - 1;
    if (top > preset->rev_hi) return 0;
    const uint32_t low = (preset->rev_hi + 1 >= preset->rev_frames)
        ? preset->rev_hi + 1 - preset->rev_frames : 0;
    if (top < low) return 0;
    const uint32_t ov_lo = (start > low) ? start : low;
    if (ov_lo > top) return 0;
    const uint32_t frames = top - ov_lo + 1;
    const uint32_t src_idx = preset->rev_hi - top;
    if (frames > want || src_idx + frames > preset->rev_frames) return 0;
    const int16_t *src = preset->sample_ram +
        ((size_t)preset->fwd_base * pcm_stream_half_frames(preset) + src_idx) *
            preset->channels;
    memcpy(dest, src, (size_t)frames * frame_bytes);
    return frames;
}

/* ── Forward prefetch ─────────────────────────────────────────────────
 * Called from a low-priority task (never from the audio path).  Services one
 * pending request per call and returns true if it did work, so the caller can
 * spin without a delay when a deck is streaming. */
static volatile uint32_t s_pf_reads;
static volatile int64_t  s_pf_read_max_us;

void pcm_prefetch_stats(uint32_t *count, int64_t *max_us) {
    *count = s_pf_reads;
    *max_us = s_pf_read_max_us;
    s_pf_reads = 0;
    s_pf_read_max_us = 0;
}

bool pcm_service_prefetch_mp3(void)
{
    /* MP3 decode is slow compared with a WAV read; hold the file lock across
     * the whole request so pcm_unload_preset() cannot free the decoder state
     * under an in-flight decode.  This runs on its own core-1 task so the
     * USB host tasks on core 0 cannot starve MP3 prefetch. */
    pcm_file_lock();
    for (memorypcm_ll_t *node = memorypcm_ll_start; node != NULL; node = node->next) {
        memorypcm_preset_t *preset = node->preset;
        if (preset == NULL || preset->type != AMY_PCM_TYPE_FILE ||
            !preset->is_mp3 || preset->pf_state != PCM_PF_REQUEST) {
            continue;
        }
        if (preset->sample_ram == NULL || preset->channels == 0) {
            preset->pf_state = PCM_PF_IDLE;
            continue;
        }
        const uint32_t gen = preset->pf_gen;
        const int8_t dir = preset->pf_dir;
        const uint32_t bytes_per_frame = pcm_bytes_per_frame(preset);
        const uint32_t total_frames = bytes_per_frame
            ? preset->file_data_bytes / bytes_per_frame : 0;
        uint32_t start = preset->pf_start;
        uint32_t want = preset->pf_want;
        if (start >= total_frames) want = 0;
        else if (want > total_frames - start) want = total_frames - start;
        int16_t *dest = preset->sample_ram +
            (preset->fwd_base ? 0 : pcm_stream_half_frames(preset)) *
                preset->channels;
        uint32_t got = 0;
        if (want > 0) {
            pcm_buffer_lock();
            const uint32_t copy = pcm_mp3_copy_overlap(preset, dir, start,
                                                       want, dest);
            pcm_buffer_unlock();
            got = copy;
            if (copy < want) {
                int16_t *dec_dest = dest + (size_t)copy * preset->channels;
                const uint32_t dec_start = (dir > 0) ? start + copy : start;
                const uint32_t dec_want = want - copy;
                uint32_t decoded = mp3_stream_read_frames_cancelable(
                    preset->mp3, dec_start, dec_dest, dec_want,
                    &preset->pf_gen, gen);
                if (dir < 0 && decoded > 0) {
                    reverse_file_buffer_at(dec_dest,
                                           (uint8_t)preset->channels,
                                           decoded);
                }
                got = copy + decoded;
            }
        }
        if (gen != preset->pf_gen) {
            pcm_file_unlock();
            return true;
        }
        preset->pf_frames = got;
        preset->pf_state = PCM_PF_READY;
        pcm_file_unlock();
        return true;
    }
    pcm_file_unlock();
    return false;
}

bool pcm_service_prefetch(void)
{
    for (memorypcm_ll_t *node = memorypcm_ll_start; node != NULL; node = node->next) {
        memorypcm_preset_t *preset = node->preset;
        if (preset == NULL || preset->type != AMY_PCM_TYPE_FILE) continue;
        if (preset->is_mp3) continue;
        if (preset->pf_state != PCM_PF_REQUEST) continue;
        if (preset->sample_ram == NULL || preset->channels == 0) {
            preset->pf_state = PCM_PF_IDLE;
            continue;
        }
        const uint32_t gen = preset->pf_gen;
        const int8_t dir = preset->pf_dir;

        const uint32_t bytes_per_frame = pcm_bytes_per_frame(preset);
        const uint32_t total_frames = preset->file_data_bytes / bytes_per_frame;
        uint32_t start = preset->pf_start;
        uint32_t want = preset->pf_want;
        if (start >= total_frames) want = 0;
        else if (want > total_frames - start) want = total_frames - start;

        /* The half that is NOT being played. */
        int16_t *dest = preset->sample_ram +
            (preset->fwd_base ? 0 : PCM_FWD_HALF_FRAMES) * preset->channels;

        uint32_t got = 0;
        if (want > 0 && preset->file_data_offset != 0) {
            if (preset->pf_handle == 0) {
                if (amy_global.config.amy_external_fopen_hook == NULL) {
                    preset->pf_state = PCM_PF_IDLE;
                                return true;
                }
                preset->pf_handle =
                    amy_global.config.amy_external_fopen_hook(preset->filename, "rb");
                if (preset->pf_handle == 0) {
                    /* No second handle: let the render task read instead. */
                    preset->pf_state = PCM_PF_IDLE;
                    return true;
                }
            }
            const int64_t t0 = esp_timer_get_time();
            amy_global.config.amy_external_fseek_hook(
                preset->pf_handle,
                preset->file_data_offset + start * bytes_per_frame);
            uint32_t remaining = preset->file_data_bytes - start * bytes_per_frame;
            const uint32_t avail = remaining / bytes_per_frame;
            const int64_t read_t0 = esp_timer_get_time();
            got = wave_read_pcm_frames_s16(preset->pf_handle, preset->channels,
                                           (uint8_t)pcm_bytes_per_sample(preset),
                                           &remaining, dest,
                                           want < avail ? want : avail);
            const int64_t read_dt = esp_timer_get_time() - read_t0;
            pcm_io_account(got * bytes_per_frame, read_dt);
            const int64_t dt = esp_timer_get_time() - t0;
            if (dt > s_pf_read_max_us) s_pf_read_max_us = dt;
            ++s_pf_reads;
        }
        if (gen != preset->pf_gen) {
            /* Cancelled while reading.  A newer request may already own
             * pf_state (e.g. after a quick direction flip back), so only
             * drop this result and leave the current request state alone. */
            return true;
        }
        if (dir < 0 && got > 0) {
            /* Back-scrub read-ahead: flip the window so playing it forward
             * walks the file backwards (see render_pcm()). */
            reverse_file_buffer_at(dest, (uint8_t)preset->channels, got);
        }
        preset->pf_frames = got;
        preset->pf_state = PCM_PF_READY;
        return true;
    }
    return false;
}

SAMPLE render_pcm(SAMPLE* buf, uint16_t osc) {
    if(AMY_IS_SET(synth[osc]->preset)) {
        SAMPLE max_value = 0;
        memorypcm_preset_t rom_local;
        memorypcm_preset_t *preset =
            get_preset_for_preset_number(synth[osc]->preset, &rom_local);
        const bool gate_tracked = preset->type == AMY_PCM_TYPE_FILE &&
                                  osc < PCM_GATE_OSCS && s_osc_gate_ready;
        /* A held/stopped deck is silent and its position does not advance;
         * skip the render loop without touching its pending seek (applied on
         * resume) or its stream buffer. */
        if (gate_tracked &&
            atomic_load_explicit(&s_osc_gate_gain[osc], memory_order_relaxed) == 0 &&
            atomic_load_explicit(&s_osc_gate_target[osc], memory_order_relaxed) == 0) {
            return 0;
        }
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
        bool seek_applied = false;
        if (preset->type == AMY_PCM_TYPE_FILE) {
            uint32_t seek_plus_one = atomic_exchange_explicit(
                &preset->pending_seek_frame_plus_one, 0, memory_order_acq_rel);
            if (seek_plus_one != 0) {
                seek_applied = true;
                uint32_t frame = seek_plus_one - 1U;
                uint32_t total_frames = preset->file_data_bytes /
                                        pcm_bytes_per_frame(preset);
                if (frame > total_frames) frame = total_frames;
                /* A small correction that lands inside either chunk already
                 * in RAM costs nothing: just move the play head.  The servo
                 * does this several times a second while the platter is
                 * being pitched or scratched, and re-reading for each one
                 * was the 20-40 ms stall left in that path. */
                const bool fwd_in_chunk =
                    preset->fwd_valid && frame >= preset->fwd_start &&
                    frame + 1U <= preset->fwd_start + preset->fwd_frames;
                bool rev_in_chunk = false;
                if (preset->rev_valid && preset->rev_frames > 0) {
                    const uint32_t rev_low =
                        (preset->rev_hi + 1U >= preset->rev_frames)
                            ? preset->rev_hi + 1U - preset->rev_frames : 0;
                    rev_in_chunk = frame >= rev_low && frame <= preset->rev_hi;
                }
                const bool in_chunk = fwd_in_chunk || rev_in_chunk;
                if (!in_chunk) {
                    if (!preset->is_mp3) {
                        uint32_t byte_pos = frame * pcm_bytes_per_frame(preset);
                        amy_global.config.amy_external_fseek_hook(
                            preset->file_handle, preset->file_data_offset + byte_pos);
                        preset->file_bytes_remaining = preset->file_data_bytes - byte_pos;
                    }
                    /* A seek that lands inside the half being prefetched lets
                     * that read stand: the adoption below picks it up when it
                     * is ready.  Only a seek elsewhere cancels it. */
                    const uint32_t pf_end =
                        preset->pf_start +
                        (preset->pf_state == PCM_PF_READY
                             ? preset->pf_frames : preset->pf_want);
                    const bool in_prefetch =
                        preset->pf_dir > 0 &&
                        (preset->pf_state == PCM_PF_REQUEST ||
                         preset->pf_state == PCM_PF_READY) &&
                        frame >= preset->pf_start && frame < pf_end;
                    preset->fwd_valid = false;
                    preset->rev_valid = false;
                    preset->buf_dir = 0;
                    if (!in_prefetch) {
                        preset->pf_state = PCM_PF_IDLE;
                        ++preset->pf_gen;
                    }
                    pcm_note_scrub_event(preset, esp_timer_get_time());
                } else if (fwd_in_chunk) {
                    preset->rev_valid = false;
                    preset->buf_dir = 1;
                } else {
                    preset->fwd_valid = false;
                    preset->buf_dir = -1;
                }
                atomic_store_explicit(&preset->current_frame, frame,
                                      memory_order_release);
                preset->play_frac = 0.0f;
            }
            int32_t direction = atomic_load_explicit(&preset->file_direction,
                                                     memory_order_acquire);
            bool reverse = direction < 0;
            /* Direction turnaround: reuse the active RAM half rather than
             * dropping both buffers and forcing an SD read on the render
             * task.  Rapid back-and-forth nudges then stay entirely in RAM
             * until the play head walks out of the buffered window. */
            const int8_t want_buf_dir = reverse ? -1 : 1;
            if (preset->buf_dir != 0 && preset->buf_dir != want_buf_dir) {
                bool converted = false;
                pcm_buffer_lock();
                if (preset->buf_dir > 0 && preset->fwd_valid &&
                    preset->fwd_frames > 0 && preset->sample_ram != NULL) {
                    int16_t *active = preset->sample_ram +
                        (size_t)(preset->fwd_base * pcm_stream_half_frames(preset)) *
                            preset->channels;
                    reverse_file_buffer_at(active, preset->channels,
                                           preset->fwd_frames);
                    preset->rev_hi = preset->fwd_start + preset->fwd_frames - 1U;
                    preset->rev_frames = preset->fwd_frames;
                    preset->rev_valid = true;
                    preset->fwd_valid = false;
                    preset->buf_dir = -1;
                    converted = true;
                } else if (preset->buf_dir < 0 && preset->rev_valid &&
                           preset->rev_frames > 0 && preset->sample_ram != NULL) {
                    int16_t *active = preset->sample_ram +
                        (size_t)(preset->fwd_base * pcm_stream_half_frames(preset)) *
                            preset->channels;
                    const uint32_t low =
                        (preset->rev_hi + 1U >= preset->rev_frames)
                            ? preset->rev_hi + 1U - preset->rev_frames : 0;
                    reverse_file_buffer_at(active, preset->channels,
                                           preset->rev_frames);
                    preset->fwd_start = low;
                    preset->fwd_frames = preset->rev_frames;
                    preset->fwd_valid = true;
                    preset->rev_valid = false;
                    preset->buf_dir = 1;
                    converted = true;
                }
                if (!converted) {
                    preset->buf_dir = 0;
                }
                pcm_buffer_unlock();
            }
            /* Sub-frame offset of the play head at the start of this block.
             * Must be taken before the position below advances by played_f,
             * otherwise the block renders from where it will end. */
            const float block_start_frac = preset->play_frac;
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
            /* Sub-frame phase offset (in frames) at which the render loop
             * starts, relative to block_data. */
            float block_phase_frames = block_start_frac;
            if (reverse) {
                /* The reverse window lives in the half fwd_base points at (the
                 * forward play half).  pcm_service_prefetch() always writes
                 * the OTHER half, so a prefetch that was in flight when the
                 * direction flipped cannot overwrite audio this path is
                 * reading.  (It used to write sample_ram+0, which is where
                 * this window lived whenever fwd_base was 1 — each such
                 * collision was heard as a burst of noise.) */
                pcm_note_scrub_event(preset, esp_timer_get_time());
                uint32_t here = atomic_load_explicit(&preset->current_frame,
                                                     memory_order_acquire);
                const uint32_t bytes_per_frame = pcm_bytes_per_frame(preset);
                const uint32_t total_frames = bytes_per_frame
                    ? preset->file_data_bytes / bytes_per_frame : 0;
                /* The cursor is the position of the next sample to output
                 * (here + block_start_frac), same as forward.  Walking it
                 * backwards needs the window to reach one frame above `here`,
                 * so rev_hi is the source frame held at rev_buf[0] (normally
                 * here + 1) and the phase carries the fraction.  Without that
                 * carry each block landed on a whole frame, so every block
                 * boundary was off by up to a frame — a steady spray of clicks
                 * while scrubbing and at the forward/reverse turnaround. */
                /* A converted forward window holds up to here-1 when the
                 * flip happens at the top edge; allow that one-frame edge
                 * instead of forcing an SD read. */
                const int32_t rev_above = (int32_t)preset->rev_hi -
                                          (int32_t)here;
                const uint32_t rev_start_idx =
                    rev_above > 0 ? (uint32_t)rev_above : 0U;
                bool have = preset->rev_valid && rev_above >= -1 &&
                            rev_start_idx + frames_needed <= preset->rev_frames;
                if (!have && preset->pf_state == PCM_PF_READY &&
                    preset->pf_dir < 0 && preset->pf_frames > 0) {
                    /* Adopt the other half the prefetch task filled with the
                     * next lower chunk (already reversed). */
                    const uint32_t pf_top =
                        preset->pf_start + preset->pf_frames - 1;
                    if (pf_top >= here + 1 &&
                        (pf_top - here) + frames_needed <= preset->pf_frames) {
                        preset->fwd_base ^= 1;
                        preset->rev_hi = pf_top;
                        preset->rev_frames = preset->pf_frames;
                        preset->rev_valid = true;
                        preset->fwd_valid = false;
                        preset->buf_dir = -1;
                        preset->pf_state = PCM_PF_IDLE;
                        have = true;
                    }
                }
                if (!have) {
                    if (preset->is_mp3) {
                        /* Never decode MP3 on the render task: ask the reader
                         * task for a reversed chunk around the play head and
                         * hold silence until it arrives. */
                        bool keep_pf = false;
                        if ((preset->pf_state == PCM_PF_REQUEST ||
                             preset->pf_state == PCM_PF_READY) &&
                            preset->pf_dir < 0) {
                            keep_pf = true;
                            const uint32_t span =
                                (preset->pf_state == PCM_PF_READY)
                                    ? preset->pf_frames : preset->pf_want;
                            const uint32_t req_top =
                                preset->pf_start + span - 1;
                            if (span == 0 || req_top < here + 1 ||
                                (req_top - here) + frames_needed > span) {
                                keep_pf = false;
                            }
                        }
                        if (!keep_pf) {
                            const uint32_t top = (here + 1 < total_frames)
                                ? here + 1
                                : (total_frames ? total_frames - 1 : 0);
                            uint32_t want = PCM_MP3_URGENT_FRAMES;
                            if (want > top + 1) want = top + 1;
                            preset->pf_state = PCM_PF_IDLE;
                            ++preset->pf_gen;
                            if (want > 0) {
                                preset->pf_start = top + 1 - want;
                                preset->pf_want = want;
                                preset->pf_dir = -1;
                                preset->pf_state = PCM_PF_REQUEST;
                            }
                        }
                        silent_hold = true;
                    } else {
                        /* Any reverse prefetch already in flight is left running
                         * (cancelling it only makes the next read queue behind a
                         * transaction that still holds the SD card).  Always
                         * bridge with a short read: a full-chunk read here is
                         * ~100 ms inside a 5.3 ms render block and empties the I2S
                         * ring (measured as a 135 ms block / crackle on a missed
                         * reverse refill).  The prefetch task fills the next full
                         * chunk asynchronously. */
                        int16_t *fill_buf = preset->sample_ram +
                            (size_t)(preset->fwd_base * pcm_stream_half_frames(preset)) *
                                preset->channels;
                        const int64_t refill_t0 = esp_timer_get_time();
                        uint32_t hi_excl = here + 2;
                        if (total_frames > 0 && hi_excl > total_frames) {
                            hi_excl = total_frames;
                        }
                        const uint32_t fb_frames = PCM_REVERSE_FALLBACK_FRAMES;
                        uint32_t want = hi_excl < fb_frames ? hi_excl : fb_frames;
                        uint32_t rstart = hi_excl - want;
                        uint32_t byte_pos = rstart * bytes_per_frame;
                        pcm_file_lock();
                        amy_global.config.amy_external_fseek_hook(
                            preset->file_handle, preset->file_data_offset + byte_pos);
                        preset->file_bytes_remaining = preset->file_data_bytes - byte_pos;
                        uint32_t got = fill_sample_from_file_at(preset, fill_buf, want);
                        pcm_file_unlock();
                        reverse_file_buffer_at(fill_buf, preset->channels, got);
                        preset->fwd_valid = false;   /* buffer now holds reversed audio */
                        preset->rev_hi = hi_excl - 1;   /* frame held at rev_buf[0] */
                        preset->rev_frames = got;
                        preset->rev_valid = (got > 0);
                        preset->buf_dir = got > 0 ? -1 : 0;
                        const int64_t refill_dt = esp_timer_get_time() - refill_t0;
                        if (refill_dt > s_rev_refill_max_us) {
                            s_rev_refill_max_us = refill_dt;
                        }
                    }
                }
                if (!silent_hold) {
                    int16_t *rev_buf = preset->sample_ram +
                        (size_t)(preset->fwd_base * pcm_stream_half_frames(preset)) *
                            preset->channels;
                    float phase_off = (float)((int32_t)preset->rev_hi - (int32_t)here) -
                                      block_start_frac;
                    if (phase_off < 0.0f) phase_off = 0.0f;
                    uint32_t win_idx = (uint32_t)phase_off;
                    if (win_idx > preset->rev_frames) win_idx = preset->rev_frames;
                    block_phase_frames = phase_off - (float)win_idx;
                    uint32_t avail = preset->rev_frames - win_idx;
                    /* WAV requests the next lower chunk only near the end of
                     * the current window (starting it right after a direction
                     * flip made fast back-and-forth nudges restart 96 KB reads
                     * continuously).  MP3 decoding is much slower, so it queues
                     * the next chunk as soon as the current window is in use. */
                    const uint32_t rev_trigger =
                        preset->is_mp3 ? pcm_stream_half_frames(preset)
                                       : PCM_FWD_PLAY_FRAMES;
                    if (preset->is_mp3 && preset->pf_state == PCM_PF_READY &&
                        preset->pf_dir > 0 && avail <= rev_trigger) {
                        /* A forward prefetch left over from before the
                         * direction flip cannot be used in reverse; release
                         * the other half so the reverse refill can start. */
                        preset->pf_state = PCM_PF_IDLE;
                    }
                    if (preset->rev_valid && preset->pf_state == PCM_PF_IDLE &&
                        avail > 0 && avail <= rev_trigger) {
                        const uint32_t low =
                            (preset->rev_hi + 1 >= preset->rev_frames)
                                ? (preset->rev_hi + 1 - preset->rev_frames) : 0;
                        if (low > 0) {
                            uint32_t top = low + pcm_stream_overlap_frames(preset);
                            if (preset->is_mp3 && top > preset->rev_hi) {
                                top = preset->rev_hi;
                            }
                            if (total_frames > 0 && top >= total_frames) {
                                top = total_frames - 1;
                            }
                            uint32_t want = pcm_stream_half_frames(preset);
                            if (want > top + 1) want = top + 1;
                            preset->pf_start = top + 1 - want;
                            preset->pf_want = want;
                            preset->pf_dir = -1;
                            preset->pf_state = PCM_PF_REQUEST;
                        }
                    }
                    sample_length = frames_needed < avail ? frames_needed : avail;
                    block_data = rev_buf + (size_t)win_idx * preset->channels;
                    if (played_f > (float)sample_length) played_f = (float)sample_length;
                    float next_pos = (float)here + block_start_frac - played_f;
                    uint32_t next_here;
                    if (next_pos <= 0.0f) {
                        next_here = 0;
                        preset->play_frac = 0.0f;
                    } else {
                        next_here = (uint32_t)next_pos;
                        preset->play_frac = next_pos - (float)next_here;
                    }
                    atomic_store_explicit(&preset->current_frame, next_here,
                                          memory_order_release);
                    reached_start = (next_pos <= 0.0f);
                    /* Ran out of audio at the top of the file: the last chunk is
                     * shorter than one block.  Hold silence instead of ending the
                     * note, or the DJ layer re-triggers it every rate update. */
                    silent_hold = (avail < frames_needed);
                }
            } else {
                /* Forward: play from the current half of the buffer while the
                 * prefetch task fills the other half (see PCM_FWD_HALF_FRAMES).
                 * The render task only touches the card when a prefetch did
                 * not arrive in time, which keeps the DAC fed. */
                uint32_t start = atomic_load_explicit(&preset->current_frame,
                                                      memory_order_acquire);
                uint32_t play_end = atomic_load_explicit(&preset->play_end_frame,
                                                         memory_order_acquire);
                if (play_end != 0 && start >= play_end) {
                    synth[osc]->status = SYNTH_OFF;
                    return 0;
                }
                bool covered = preset->fwd_valid && start >= preset->fwd_start &&
                               (start - preset->fwd_start) + frames_needed <=
                                   preset->fwd_frames;
                if (!covered) {
                    /* Adopt the prefetched half when it covers this block.
                     * Chunks overlap by PCM_FWD_OVERLAP_FRAMES so the play
                     * head, which advances by a fractional 256 frames per
                     * block, always lands inside the next chunk instead of a
                     * few frames past its start. */
                    if (preset->pf_state == PCM_PF_READY &&
                        preset->pf_dir > 0 &&
                        start >= preset->pf_start &&
                        start + frames_needed <=
                            preset->pf_start + preset->pf_frames) {
                        /* Adopt the prefetched half and flip. */
                        preset->fwd_base ^= 1;
                        preset->fwd_start = preset->pf_start;
                        preset->fwd_frames = preset->pf_frames;
                        preset->fwd_valid = preset->pf_frames > 0;
                        preset->rev_valid = false;
                        preset->buf_dir = preset->fwd_valid ? 1 : 0;
                        preset->pf_state = PCM_PF_IDLE;
                    } else if (frames_per_output < 0.0005f) {
                        /* The deck is parked (frozen read head).  Hold silent
                         * instead of touching the card for a block that plays
                         * a few thousandths of a frame: that read runs on the
                         * render task and showed up as an over-budget block
                         * while nothing was even audible.  A resume checks
                         * pcm_file_stream_covers() and primes if needed. */
                        silent_hold = true;
                    } else if (preset->is_mp3) {
                        /* Never decode MP3 on the render task.  Keep an
                         * in-flight request that already covers the play head;
                         * otherwise ask the reader task for a short urgent
                         * chunk and hold silence until it arrives. */
                        const uint32_t bytes_per_frame =
                            pcm_bytes_per_frame(preset);
                        const uint32_t total_frames = bytes_per_frame
                            ? preset->file_data_bytes / bytes_per_frame : 0;
                        bool pf_covers = false;
                        if ((preset->pf_state == PCM_PF_REQUEST ||
                             preset->pf_state == PCM_PF_READY) &&
                            preset->pf_dir > 0) {
                            const uint32_t span =
                                (preset->pf_state == PCM_PF_READY)
                                    ? preset->pf_frames : preset->pf_want;
                            if (preset->pf_start <= start &&
                                start + frames_needed <=
                                    preset->pf_start + span) {
                                pf_covers = true;
                            }
                        }
                        if (!pf_covers) {
                            uint32_t want = PCM_MP3_URGENT_FRAMES;
                            if (start >= total_frames) {
                                want = 0;
                            } else if (want > total_frames - start) {
                                want = total_frames - start;
                            }
                            if (play_end != 0 && start < play_end &&
                                want > play_end - start) {
                                want = play_end - start;
                            }
                            preset->pf_state = PCM_PF_IDLE;
                            ++preset->pf_gen;
                            if (want > 0) {
                                preset->pf_start = start;
                                preset->pf_want = want;
                                preset->pf_dir = 1;
                                preset->pf_state = PCM_PF_REQUEST;
                            }
                        }
                        silent_hold = true;
                    } else {
                        /* No usable prefetch (first block, a seek, or the
                         * reader fell behind): read synchronously.  Small on
                         * purpose — while scrubbing this runs on every servo
                         * seek, and a 32 KB read measured 20-30 ms inside a
                         * 53 ms ring.  PCM_FWD_FALLBACK_FRAMES is sized to
                         * cover a prefetch started at the same moment.
                         *
                         * A read whose window still covers the play head is
                         * NOT cancelled: dropping it meant that fallback ran
                         * out before any prefetch could finish, so the deck
                         * fell back forever.  That is not only when the head
                         * is still before the window's start — the fallback
                         * chunks are small, so a read slower than one of them
                         * (24-bit files: 49 KB) only completes after the head
                         * has crossed into the window.  It stays alive until
                         * the head has left the window's end. */
                        const bool pf_still_ahead =
                            preset->pf_state == PCM_PF_REQUEST &&
                            preset->pf_dir > 0 &&
                            preset->pf_start <= start + PCM_FWD_HALF_FRAMES &&
                            start < preset->pf_start + preset->pf_want;
                        if (!pf_still_ahead) {
                            preset->pf_state = PCM_PF_IDLE;
                            ++preset->pf_gen;
                        }
                        uint32_t want = PCM_FWD_FALLBACK_FRAMES;
                        const uint32_t bytes_per_frame =
                            pcm_bytes_per_frame(preset);
                        const uint32_t total_frames = bytes_per_frame
                            ? preset->file_data_bytes / bytes_per_frame : 0;
                        if (start >= total_frames) {
                            want = 0;
                        } else if (want > total_frames - start) {
                            want = total_frames - start;
                        }
                        if (play_end != 0 && want > play_end - start) {
                            want = play_end - start;
                        }
                        if (want > 0) {
                            const int64_t refill_t0 = esp_timer_get_time();
                            int16_t *dest = preset->sample_ram +
                                (preset->fwd_base ? PCM_FWD_HALF_FRAMES : 0) *
                                    preset->channels;
                            uint32_t byte_pos = start * bytes_per_frame;
                            pcm_file_lock();
                            amy_global.config.amy_external_fseek_hook(
                                preset->file_handle,
                                preset->file_data_offset + byte_pos);
                            preset->file_bytes_remaining =
                                preset->file_data_bytes - byte_pos;
                            uint32_t got =
                                fill_sample_from_file_at(preset, dest, want);
                            pcm_file_unlock();
                            const int64_t refill_dt =
                                esp_timer_get_time() - refill_t0;
                            s_fwd_refill_sum_us += refill_dt;
                            if (refill_dt > s_fwd_refill_max_us) {
                                s_fwd_refill_max_us = refill_dt;
                            }
                            ++s_fwd_refills;
                            preset->fwd_start = start;
                            preset->fwd_frames = got;
                            preset->fwd_valid = (got > 0);
                            preset->buf_dir = got > 0 ? 1 : 0;
                        } else {
                            preset->fwd_frames = 0;
                            preset->fwd_valid = false;
                            preset->buf_dir = 0;
                        }
                    }
                    preset->rev_valid = false;   /* buffer now holds forward audio */
                    if (!preset->fwd_valid) preset->buf_dir = 0;
                }
                if (!silent_hold) {
                    uint32_t off = (preset->fwd_valid && start >= preset->fwd_start)
                                       ? start - preset->fwd_start : 0;
                    uint32_t avail = (preset->fwd_frames > off)
                                         ? preset->fwd_frames - off : 0;
                    sample_length = frames_needed < avail ? frames_needed : avail;
                    block_data = preset->sample_ram +
                                 (size_t)(preset->fwd_base * pcm_stream_half_frames(preset) + off) *
                                     preset->channels;
                    if (played_f > (float)sample_length) played_f = (float)sample_length;
                    preset->play_frac += played_f;
                    uint32_t played = (uint32_t)preset->play_frac;
                    preset->play_frac -= (float)played;
                    atomic_store_explicit(&preset->current_frame, start + played,
                                          memory_order_release);
                    /* Kick the next prefetch as soon as a chunk is in use, not
                     * once half of it is gone: the reader then has the whole
                     * chunk to fill the other half.  "Half the chunk" was a
                     * 74 ms budget at 48 kHz, which a 24-bit read (49 KB)
                     * does not reliably fit.  MP3 needs the whole chunk time
                     * for its decoder, so it starts the next half immediately. */
                    const int64_t now_us = esp_timer_get_time();
                    const uint32_t fwd_trigger =
                        preset->is_mp3 ? pcm_stream_half_frames(preset)
                                       : PCM_FWD_PLAY_FRAMES;
                    if (preset->pf_state == PCM_PF_READY && preset->pf_dir < 0 &&
                        (preset->is_mp3 || avail <= PCM_FWD_PLAY_FRAMES)) {
                        preset->pf_state = PCM_PF_IDLE;  /* opposite-direction */
                    }
                    if (preset->pf_state == PCM_PF_IDLE && preset->fwd_valid &&
                        (preset->is_mp3 || !pcm_scrub_hold(preset, now_us)) &&
                        avail <= fwd_trigger) {
                        const uint32_t bytes_per_frame =
                            pcm_bytes_per_frame(preset);
                        const uint32_t total_frames = bytes_per_frame
                            ? preset->file_data_bytes / bytes_per_frame : 0;
                        uint32_t next = preset->fwd_start + preset->fwd_frames;
                        const uint32_t stream_overlap =
                            pcm_stream_overlap_frames(preset);
                        uint32_t overlap;
                        if (preset->is_mp3) {
                            overlap = preset->fwd_frames > stream_overlap
                                ? stream_overlap : preset->fwd_frames;
                        } else {
                            overlap = preset->fwd_frames > stream_overlap
                                ? stream_overlap : 0;
                        }
                        next -= overlap;
                        uint32_t want = pcm_stream_half_frames(preset);
                        if (next < total_frames) {
                            if (want > total_frames - next) want = total_frames - next;
                            if (play_end != 0 && next < play_end &&
                                want > play_end - next) {
                                want = play_end - next;
                            }
                            preset->pf_start = next;
                            preset->pf_want = want;
                            preset->pf_dir = 1;
                            preset->pf_state = PCM_PF_REQUEST;
                        }
                    }
                }
            }
            if((sample_length != frames_needed || reached_start) && !silent_hold) {
                // reached end of file (or, playing in reverse, the start)
                synth[osc]->status = SYNTH_OFF;
            }
            /* Seed the phase with the carried sub-frame position so this
             * block starts exactly where the previous block's timeline ended
             * (both directions, and across a direction flip).  Starting from
             * 0 lost the carry, and the integer position catch-up then
             * skipped ~1 source frame every few blocks — a gritty rattle at
             * low sample rates and a click on every scratch turnaround. */
            synth[osc]->phase = F2P(block_phase_frames / pcm_scale);
        }
        if (silent_hold) {
            return 0;
        }
        if (preset->sample_ram == NULL || sample_length == 0) {
            synth[osc]->status = SYNTH_OFF;
            return 0;
        }

        // msynth amp is the envelope at the end of this block, last_amp where
        // the previous block ended; ramp between them across the block, as
        // render_lut does, so an envelope change is a slope rather than a
        // once-per-block step in the gain.
        SAMPLE amp = F2S(msynth[osc]->last_amp);
        SAMPLE amp_step = SHIFTR(F2S(msynth[osc]->amp) - amp, BLOCK_SIZE_BITS);
        SAMPLE gate = PCM_GATE_FULL;
        SAMPLE gate_target = PCM_GATE_FULL;
        SAMPLE gate_step = 0;
        bool gate_ramping = false;
        if (gate_tracked) {
            gate = (SAMPLE)atomic_load_explicit(&s_osc_gate_gain[osc],
                                                memory_order_relaxed);
            gate_target = (SAMPLE)atomic_load_explicit(&s_osc_gate_target[osc],
                                                       memory_order_relaxed);
            if (gate < 0) gate = 0;
            if (gate > PCM_GATE_FULL) gate = PCM_GATE_FULL;
            if (gate_target < 0) gate_target = 0;
            if (gate_target > PCM_GATE_FULL) gate_target = PCM_GATE_FULL;
            if (gate != gate_target) {
                gate_step = (gate_target > gate) ? PCM_GATE_STEP : -PCM_GATE_STEP;
                gate_ramping = true;
            }
        }
        const bool declick_tracked = preset->type == AMY_PCM_TYPE_FILE &&
                                     osc < PCM_GATE_OSCS;
        bool declick_start = declick_tracked && seek_applied && gate > 0;
        PHASOR step = F2P((playback_freq / (float)AMY_SAMPLE_RATE) / pcm_scale);
        const LUTSAMPLE* table = block_data;
        uint32_t base_index = INT_OF_P(synth[osc]->phase, pcm_bits);
        for(uint16_t i=0; i < AMY_BLOCK_SIZE; i++) {
            SAMPLE frac = S_FRAC_OF_P(synth[osc]->phase, pcm_bits);
            SAMPLE gain = gate_ramping ? MUL4_SS(amp, gate) : amp;
            if (gate_ramping) {
                gate += gate_step;
                if ((gate_step > 0 && gate >= gate_target) ||
                    (gate_step < 0 && gate <= gate_target)) {
                    gate = gate_target;
                }
            }
            LUTSAMPLE b = 0;
            LUTSAMPLE c = 0;
            uint32_t next_index = base_index + 1;
            if (base_index >= sample_length) {
                if (preset->type != AMY_PCM_TYPE_FILE) {
                    synth[osc]->status = SYNTH_OFF;
                }
                buf[i] = 0;
                amp += amp_step;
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
            SAMPLE value = buf[i] + MUL4_SS(gain, sample);
            if (declick_tracked) {
                if (declick_start && i == 0) {
                    if (s_declick_valid[osc]) {
                        SAMPLE acc = s_declick_last_out[osc] - value;
                        s_declick_acc[osc] = acc;
                        s_declick_step[osc] = acc / (SAMPLE)PCM_DECLICK_SAMPLES;
                        s_declick_left[osc] = PCM_DECLICK_SAMPLES;
                    }
                    declick_start = false;
                }
                if (s_declick_left[osc] > 0) {
                    value += s_declick_acc[osc];
                    s_declick_acc[osc] -= s_declick_step[osc];
                    --s_declick_left[osc];
                }
                s_declick_last_out[osc] = value;
                s_declick_valid[osc] = true;
            }
            amp += amp_step;
            buf[i] = value;   
            if (value < 0) value = -value;
            if (value > max_value) max_value = value;  
        }
        if (gate_tracked) {
            atomic_store_explicit(&s_osc_gate_gain[osc], (int32_t)gate,
                                  memory_order_relaxed);
        }
        // Remember last_amp, as the other osc renderers do.
        msynth[osc]->last_amp = msynth[osc]->amp;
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
    const bool is_mp3 = pcm_filename_is_mp3(filename);
    mp3_stream_info_t mp3_info = {0};
    mp3_stream_t *mp3_stream = NULL;
    wave_info_t info = {0};
    uint32_t data_bytes = 0;
    uint32_t data_offset = 0;
    uint32_t total_frames = 0;
    if (is_mp3) {
        mp3_stream = mp3_stream_open(
            handle,
            amy_global.config.amy_external_fseek_hook,
            amy_global.config.amy_external_fread_hook,
            &mp3_info);
        if (mp3_stream == NULL) {
            fprintf(stderr, "Could not parse MP3 file %s\n", filename);
            amy_global.config.amy_external_fclose_hook(handle);
            return 0;
        }
        info.channels = mp3_info.channels;
        info.sample_rate = mp3_info.sample_rate;
        info.bytes_per_sample = 2;
        total_frames = mp3_info.total_frames;
        /* File offsets/byte counts drive the PCM-window bookkeeping; for MP3
         * they describe the decoded 16-bit stream, not the compressed file. */
        data_bytes = (uint32_t)((uint64_t)total_frames * info.channels * 2u);
        data_offset = 1;
    } else {
        if (!wave_parse_header(handle, &info, &data_bytes, &data_offset)) {
            fprintf(stderr, "Could not parse WAVE file %s\n", filename);
            amy_global.config.amy_external_fclose_hook(handle);
            return 0;
        }
        if (info.channels > 0 && info.bytes_per_sample > 0) {
            total_frames = data_bytes / ((uint32_t)info.channels * info.bytes_per_sample);
        }
    }
    uint32_t buffer_frames = AMY_BLOCK_SIZE * PCM_FILE_BUFFER_MULT;
    memorypcm_ll_t *new_preset_pointer = malloc_caps(
        sizeof(memorypcm_ll_t) + sizeof(memorypcm_preset_t) + buffer_frames * sizeof(int16_t),
        amy_global.config.ram_caps_sample);
    if (new_preset_pointer == NULL) {
        fprintf(stderr, "No RAM left for sample load\n");
        if (mp3_stream) mp3_stream_close(mp3_stream);
        amy_global.config.amy_external_fclose_hook(handle);
        return 0;
    }
    new_preset_pointer->preset = NULL;
    new_preset_pointer->next = NULL;
    new_preset_pointer->preset_number = preset_number;
    memorypcm_preset_t *memory_preset =
        (memorypcm_preset_t *)(((uint8_t *)new_preset_pointer) + sizeof(memorypcm_ll_t));
    strncpy(memory_preset->filename, filename, MAX_FILENAME_LEN - 1);
    memory_preset->filename[MAX_FILENAME_LEN - 1] = '\0';
    memory_preset->is_mp3 = is_mp3;
    memory_preset->mp3 = mp3_stream;
    memory_preset->channels = info.channels;
    memory_preset->bytes_per_sample = info.bytes_per_sample;
    memory_preset->samplerate = info.sample_rate;
    memory_preset->log2sr = log2f((float)info.sample_rate / ZERO_LOGFREQ_IN_HZ);
    memory_preset->midinote = midinote;
    memory_preset->length = total_frames;
    memory_preset->type = AMY_PCM_TYPE_FILE;
    memory_preset->file_bytes_remaining =
        total_frames * (uint32_t)info.channels * info.bytes_per_sample;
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
    memory_preset->fwd_start = 0;
    memory_preset->fwd_frames = 0;
    memory_preset->fwd_valid = false;
    memory_preset->buf_dir = 0;
    memory_preset->fwd_base = 0;
    memory_preset->pf_start = 0;
    memory_preset->pf_frames = 0;
    memory_preset->pf_want = 0;
    memory_preset->pf_state = PCM_PF_IDLE;
    memory_preset->pf_dir = 1;
    memory_preset->pf_gen = 0;
    memory_preset->scrub_event_us = 0;
    memory_preset->scrub_prev_event_us = 0;
    memory_preset->file_handle = handle;
    memory_preset->pf_handle = 0;
    /* One stream buffer serves both directions: two halves for forward
     * playback/prefetch, one window for back-scrubbing (see render_pcm()). */
    const uint32_t stream_buffer_frames =
        is_mp3 ? PCM_MP3_STREAM_BUFFER_FRAMES : PCM_STREAM_BUFFER_FRAMES;
    memory_preset->sample_ram = malloc_caps(stream_buffer_frames * info.channels * sizeof(int16_t),
                                                     amy_global.config.ram_caps_sample);
    if (memory_preset->sample_ram == NULL) {
        fprintf(stderr, "No RAM left for file stream buffer\n");
        if (mp3_stream) mp3_stream_close(mp3_stream);
        amy_global.config.amy_external_fclose_hook(handle);
        free(new_preset_pointer);
        return 0;
    }
    pcm_file_lock();
    new_preset_pointer->next = memorypcm_ll_start;
    new_preset_pointer->preset = memory_preset;
    memorypcm_ll_start = new_preset_pointer;
    pcm_file_unlock();
    if (is_mp3) {
        printf("[AMY PCM] preset=%u MP3 rate=%lu channels=%u frames=%lu file=%s\n",
               preset_number, (unsigned long)info.sample_rate, info.channels,
               (unsigned long)total_frames, filename);
    } else {
        printf("[AMY PCM] preset=%u rate=%lu channels=%u frames=%lu file=%s\n",
               preset_number, (unsigned long)info.sample_rate, info.channels,
               (unsigned long)total_frames, filename);
    }
    return 1;
}

int pcm_seek_file_preset(uint16_t preset_number, uint32_t frame)
{
    memorypcm_preset_t *preset = get_preset_for_preset_number(preset_number, NULL);
    if (!preset || preset->type != AMY_PCM_TYPE_FILE || preset->channels == 0) return 0;
    uint32_t total_frames = preset->file_data_bytes / pcm_bytes_per_frame(preset);
    if (frame > total_frames) frame = total_frames;
    atomic_store_explicit(&preset->current_frame, frame, memory_order_release);
    atomic_store_explicit(&preset->pending_seek_frame_plus_one, frame + 1U,
                          memory_order_release);
    return 1;
}

/* True if either loaded RAM half already contains `frame`, so seeking there
 * is a zero-I/O play-head move on the render task. */
bool pcm_file_frame_cached(uint16_t preset_number, uint32_t frame)
{
    memorypcm_preset_t *preset = get_preset_for_preset_number(preset_number, NULL);
    if (!preset || preset->type != AMY_PCM_TYPE_FILE || preset->channels == 0) {
        return false;
    }
    if (preset->fwd_valid && frame >= preset->fwd_start &&
        frame + 1U <= preset->fwd_start + preset->fwd_frames) {
        return true;
    }
    if (preset->rev_valid && preset->rev_frames > 0) {
        const uint32_t low = (preset->rev_hi + 1U >= preset->rev_frames)
            ? preset->rev_hi + 1U - preset->rev_frames : 0;
        if (frame >= low && frame <= preset->rev_hi) return true;
    }
    return false;
}

/* True if the forward read-ahead chunk already holds `frame` with enough
 * room for a block at any deck rate (used to decide whether a resume needs a
 * synchronous prime).  A reversed window does not count. */
bool pcm_file_stream_covers(uint16_t preset_number, uint32_t frame)
{
    memorypcm_preset_t *preset = get_preset_for_preset_number(preset_number, NULL);
    if (!preset || preset->type != AMY_PCM_TYPE_FILE || preset->channels == 0) return false;
    if (atomic_load_explicit(&preset->file_direction, memory_order_acquire) < 0) return false;
    if (!preset->fwd_valid || preset->sample_ram == NULL) return false;
    if (frame < preset->fwd_start) return false;
    return (frame - preset->fwd_start) + 1024U <= preset->fwd_frames;
}

/* Prime the forward half-buffer at `frame` before the deck is started.  Called
 * from the transport command (not from the audio task): without it the first
 * blocks of every play have no chunk and do synchronous SD reads inside the
 * 5.33 ms render budget until the first prefetch lands, which ran the I2S ring
 * dry at the start of every play (measured 43 starved blocks in the first
 * second).  With the buffer primed the render task starts covered and only
 * the prefetch task touches the card. */
int pcm_prime_file_stream(uint16_t preset_number, uint32_t frame)
{
    memorypcm_preset_t *preset = get_preset_for_preset_number(preset_number, NULL);
    if (!preset || preset->type != AMY_PCM_TYPE_FILE || preset->channels == 0 ||
        preset->sample_ram == NULL) return 0;
    const uint32_t bytes_per_frame = pcm_bytes_per_frame(preset);
    if (bytes_per_frame == 0 || preset->file_data_offset == 0) return 0;
    const uint32_t total_frames = preset->file_data_bytes / bytes_per_frame;
    if (frame > total_frames) frame = total_frames;
    /* Drop any prefetch left over from the previous run.  A read already in
     * flight writes the other half and its generation check discards it. */
    preset->pf_state = PCM_PF_IDLE;
    preset->pf_dir = 1;
    ++preset->pf_gen;
    uint32_t want = pcm_stream_half_frames(preset);
    if (want > total_frames - frame) want = total_frames - frame;
    uint32_t got = 0;
    if (want > 0) {
        int16_t *dest = preset->sample_ram +
            (preset->fwd_base ? pcm_stream_half_frames(preset) : 0) *
                preset->channels;
        if (preset->is_mp3) {
            pcm_file_lock();
            got = mp3_stream_read_frames(preset->mp3, frame, dest, want);
            pcm_file_unlock();
        } else {
            const uint32_t byte_pos = frame * bytes_per_frame;
            pcm_file_lock();
            amy_global.config.amy_external_fseek_hook(
                preset->file_handle, preset->file_data_offset + byte_pos);
            preset->file_bytes_remaining = preset->file_data_bytes - byte_pos;
            got = fill_sample_from_file_at(preset, dest, want);
            pcm_file_unlock();
        }
    }
    preset->fwd_start = frame;
    preset->fwd_frames = got;
    preset->fwd_valid = (got > 0);
    preset->rev_valid = false;
    preset->buf_dir = got > 0 ? 1 : 0;
    return (int)got;
}

/* Select forward (+1) or reverse (-1) playout for a streamed file preset.
 * Reverse is implemented by flipping each freshly-read window in RAM, so the
 * preset position (and therefore the reported progress) walks backwards. */
int pcm_set_file_direction(uint16_t preset_number, int8_t direction)
{
    memorypcm_preset_t *preset = get_preset_for_preset_number(preset_number, NULL);
    if (!preset || preset->type != AMY_PCM_TYPE_FILE) return 0;
    const int8_t new_dir = direction < 0 ? -1 : 1;
    const int8_t old_dir = atomic_load_explicit(&preset->file_direction,
                                                memory_order_acquire);
    atomic_store_explicit(&preset->file_direction, new_dir, memory_order_release);
    if (new_dir != old_dir) {
        /* Keep the active RAM half: render_pcm() reverses it in place on the
         * audio task, so tight back-and-forth scratches never wait for SD.
         * Leave any prefetch alone — cancelling it while its SD read is in
         * flight just makes the next render-task refill queue behind it. */
    }
    if (old_dir < 0 && new_dir > 0) {
        /* Scratching is over: let the forward prefetch start at once instead
         * of waiting out the scrub calm-down, which left forward playback
         * running on synchronous 1024-frame fallback reads for 750 ms. */
        preset->scrub_event_us = 0;
        preset->scrub_prev_event_us = 0;
    }
    return 1;
}

int pcm_get_file_progress(uint16_t preset_number, uint32_t *current_frame,
                          uint32_t *total_frames, uint32_t *sample_rate)
{
    memorypcm_preset_t *preset = get_preset_for_preset_number(preset_number, NULL);
    if (!preset || preset->type != AMY_PCM_TYPE_FILE || preset->channels == 0) return 0;
    uint32_t total = preset->file_data_bytes / pcm_bytes_per_frame(preset);
    uint32_t current = atomic_load_explicit(&preset->current_frame,
                                            memory_order_acquire);
    if (current > total) current = total;
    if (current_frame) *current_frame = current;
    if (total_frames) *total_frames = total;
    if (sample_rate) *sample_rate = preset->samplerate;
    return 1;
}

bool pcm_file_is_mp3(uint16_t preset_number)
{
    memorypcm_preset_t *preset = get_preset_for_preset_number(preset_number, NULL);
    return preset != NULL && preset->type == AMY_PCM_TYPE_FILE &&
           preset->is_mp3;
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
    if (total_frames) *total_frames = preset->file_data_bytes / pcm_bytes_per_frame(preset);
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
    memory_preset->is_mp3 = false;
    memory_preset->mp3 = NULL;
    memory_preset->log2sr = log2f((float)samplerate / ZERO_LOGFREQ_IN_HZ);
    memory_preset->midinote = midinote;
    memory_preset->loopstart = loopstart;
    memory_preset->length = length;
    memory_preset->channels = channels;
    memory_preset->bytes_per_sample = 2;   /* RAM presets hold s16 samples */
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
    pcm_file_lock();
    // run through the LL looking for the preset
    memorypcm_ll_t **preset_pointer = &memorypcm_ll_start;
    while(*preset_pointer != NULL) {
        if((*preset_pointer)->preset_number == preset_number) {
            memorypcm_ll_t *next = (*preset_pointer)->next;
            if ((*preset_pointer)->preset &&
                (*preset_pointer)->preset->is_mp3 &&
                (*preset_pointer)->preset->mp3 != NULL) {
                mp3_stream_close((*preset_pointer)->preset->mp3);
                (*preset_pointer)->preset->mp3 = NULL;
            }
            fclose_if_file((*preset_pointer)->preset);
            if ((*preset_pointer)->preset &&
                (*preset_pointer)->preset->type == AMY_PCM_TYPE_FILE) {
                free((*preset_pointer)->preset->sample_ram);
            }
            // free the memory we allocated
            free((*preset_pointer));
            // close up the list
            *preset_pointer = next;
            pcm_file_unlock();
            return;
        } else {
            preset_pointer = &(*preset_pointer)->next;
        }
    }
    pcm_file_unlock();
    //fprintf(stderr, "pcm_unload_preset: preset %d not found\n", preset_number);  // This happens during a routine load_preset.
}

void pcm_unload_all_presets() {
    pcm_file_lock();
    memorypcm_ll_t *preset_pointer = memorypcm_ll_start;
    while(preset_pointer != NULL) {
        memorypcm_ll_t *next_pointer = preset_pointer->next;
        if (preset_pointer->preset && preset_pointer->preset->is_mp3 &&
            preset_pointer->preset->mp3 != NULL) {
            mp3_stream_close(preset_pointer->preset->mp3);
            preset_pointer->preset->mp3 = NULL;
        }
        fclose_if_file(preset_pointer->preset);
        free(preset_pointer);
        // Go to the next one
        preset_pointer = next_pointer;
    }
    memorypcm_ll_start = NULL;
    pcm_file_unlock();
}
