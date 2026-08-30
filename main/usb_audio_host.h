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
uint8_t usb_audio_host_get_status(void);
uint16_t usb_audio_host_get_error(void);
void usb_audio_host_get_diagnostics(uint8_t *status, uint16_t *error);
esp_err_t usb_audio_host_start(void);
esp_err_t usb_audio_host_set_enabled(bool enabled);
esp_err_t usb_audio_host_set_volume(uint8_t pct);
bool usb_audio_host_write(const int16_t *samples, size_t bytes);

#ifdef __cplusplus
}
#endif
