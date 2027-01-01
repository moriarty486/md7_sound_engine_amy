#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

bool usb_audio_host_is_enabled(void);
bool usb_audio_host_is_streaming(void);
/** True while a compatible 48 kHz mono USB microphone is streaming. */
bool usb_audio_host_mic_is_streaming(void);
/** Latest microphone peak level, normalized to 0-100. */
uint8_t usb_audio_host_get_mic_level(void);
uint8_t usb_audio_host_get_status(void);
uint16_t usb_audio_host_get_error(void);
void usb_audio_host_get_diagnostics(uint8_t *status, uint16_t *error);
/** Mic path diagnostics: stream stage in low byte, esp_err_t in bits 8+. */
void usb_audio_host_get_mic_diagnostics(uint8_t *status, uint16_t *error);
/** Previous mic-path diagnostics value (one record of history). */
void usb_audio_host_get_mic_prev_diagnostics(uint8_t *status, uint16_t *error);
/** Drive the USB-C Data port 5V enable from the persisted USB audio role:
 *  HIGH when USB audio is enabled, LOW otherwise.  Call right after NVS init
 *  so a connected device is powered before usb_host_install() runs. */
void usb_audio_host_power_prepare(void);
esp_err_t usb_audio_host_start(void);
esp_err_t usb_audio_host_set_enabled(bool enabled);
/** Track the selected mode's USB volume (0-100) for status and inline headset
 *  button reports.  The UAC feature-unit volume stays at full scale; Board A
 *  applies the actual per-source level as an AMY gain. */
esp_err_t usb_audio_host_set_volume(uint8_t pct);
uint8_t usb_audio_host_get_volume(void);
/** USB mic input volume 0-100 — drives the chip's UAC capture feature unit
 *  (SET_CUR; the same control macOS exposes as input volume). Applied live
 *  while streaming, persisted board-side via CMD_SET_MIC_VOL. */
void usb_audio_host_set_mic_volume(uint8_t pct);
uint8_t usb_audio_host_adjust_volume(int8_t delta);
/** Queue one rendered block for the USB speaker.  When wait is true a full
 *  queue blocks (up to 20 ms per retry) — USB-only mode uses that to pace the
 *  render loop.  With Dual Audio Output ON the local I2S output shares the
 *  same pump, so wait is false there: a full queue drops the USB block
 *  instead of holding up the local speaker/headphones. */
bool usb_audio_host_write(const int16_t *samples, size_t bytes, bool wait);
/** Read up to max_frames captured mono 16-bit frames without blocking. */
size_t usb_audio_host_read_mic(int16_t *samples, size_t max_frames);

#ifdef __cplusplus
}
#endif
