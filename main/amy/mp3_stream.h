#pragma once
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct mp3_stream mp3_stream_t;

typedef void (*mp3_stream_seek_fn)(uint32_t handle, uint32_t pos);
typedef uint32_t (*mp3_stream_read_fn)(uint32_t handle, uint8_t *bytes, uint32_t len);

typedef struct {
    uint32_t sample_rate;
    uint32_t total_frames;      /* decoded PCM frames after gapless trim */
    uint32_t samples_per_frame;
    uint8_t  channels;
} mp3_stream_info_t;

/** Open/parse an MP3 stream using the existing AMY file hooks.  The handle is
 *  retained by the stream but remains owned by the caller (closed by pcm.c). */
mp3_stream_t *mp3_stream_open(uint32_t handle, mp3_stream_seek_fn seek_fn,
                              mp3_stream_read_fn read_fn,
                              mp3_stream_info_t *info);

/** Decode `frames` decoded PCM frames starting at absolute frame `start_frame`
 *  into interleaved int16_t stereo/mono PCM.  Not safe for the audio render
 *  task: a mid-stream seek pre-rolls and decodes MPEG frames synchronously. */
uint32_t mp3_stream_read_frames(mp3_stream_t *stream, uint32_t start_frame,
                                int16_t *dest, uint32_t frames);

/** Same as mp3_stream_read_frames(), but aborts when `*gen_ptr` no longer
 *  equals `gen_expected`, so a canceled prefetch cannot hold up the next one. */
uint32_t mp3_stream_read_frames_cancelable(mp3_stream_t *stream,
                                           uint32_t start_frame,
                                           int16_t *dest, uint32_t frames,
                                           const volatile uint32_t *gen_ptr,
                                           uint32_t gen_expected);

void mp3_stream_close(mp3_stream_t *stream);

void mp3_stream_preinit(void);

#ifdef __cplusplus
}
#endif
