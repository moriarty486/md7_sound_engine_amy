#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t usb_headset_hid_start(void);
uint8_t usb_headset_hid_get_status(void);
uint8_t usb_headset_hid_get_report_count(void);
uint8_t usb_headset_hid_get_last_mask(void);

#ifdef __cplusplus
}
#endif