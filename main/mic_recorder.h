/*
 * mic_recorder.h — USB mic take recorder (Beat & Sampler · FX loader AUX3)
 *
 * Records the USB microphone (48 kHz 16-bit mono, captured by
 * usb_audio_host.c) into a WAV file on the SD card root as
 * MIC_TAKE_NN.WAV.  Board A drives it over CMD_MIC_REC and the slot
 * record is set separately via CMD_SLOT_SET, so a take behaves exactly
 * like a file loaded through the SD browser.
 *
 * Threading: mic_recorder_push() taps the audio task (after
 * usb_audio_host_read_mic), a small ring decouples the SD writes into a
 * lower-priority task.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MIC_REC_RATE        48000
#define MIC_REC_MAX_SECONDS 30                       /* design: "/ 0:30 max" */
#define MIC_REC_MAX_FRAMES  (MIC_REC_RATE * MIC_REC_MAX_SECONDS)
#define MIC_NAME_MAX        32

/* Wire state codes (CMD_MIC_RESP byte 0) */
#define MIC_ST_IDLE    0   /* mic ready, not recording */
#define MIC_ST_REC     1   /* recording */
#define MIC_ST_NO_MIC  2   /* no compatible USB mic streaming */
#define MIC_ST_SAVED   3   /* take saved (name valid) — until cleared */
#define MIC_ST_ERROR   4   /* file error */
#define MIC_ST_SAVING  5   /* stop requested, finalizing */

/** Create the recorder task + ring buffer (call once from app_main). */
void mic_recorder_init(void);

/** Start a take: picks the next MIC_TAKE_NN.WAV name, opens the file and
 *  arms capture.  Refuses without a streaming mic / while busy. */
esp_err_t mic_recorder_start(void);

/** Stop → drain, patch the WAV header, close → state MIC_ST_SAVED. */
void mic_recorder_stop(void);

/** Stop and DELETE the take (design: AUX2 = CANCEL while recording). */
void mic_recorder_cancel(void);

/** Drop the saved result (state back to IDLE/NO_MIC). */
void mic_recorder_clear_result(void);

/** Audio-task tap — append captured mono frames (call every block). */
void mic_recorder_push(const int16_t *frames, size_t n);

/** Snapshot for the status response.  All pointers optional.
 *  `name` is filled while recording and after save. */
void mic_recorder_get_state(uint8_t *state, uint8_t *level, uint8_t *peak,
                            uint16_t *secs, char *name, size_t name_len);

#ifdef __cplusplus
}
#endif
