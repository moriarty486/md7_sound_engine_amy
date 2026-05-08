/*
 * es8388_driver.h — ES8388 Audio Codec Driver
 *
 * Board C initializes the ES8388 autonomously at boot.
 * I²C bus: IO21 (SDA), IO47 (SCL) — private bus, not shared.
 */
#pragma once
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Initialize ES8388 codec (I²C + I²S config).
 *  Called once at boot. Board C does NOT require a
 *  start command from Board A.
 */
esp_err_t es8388_init(void);

#ifdef __cplusplus
}
#endif