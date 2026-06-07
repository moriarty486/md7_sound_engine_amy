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

/** Set speaker output volume (ROUT2/LOUT2).
 *  pct: 0–100 (maps to 0.0–1.0 on ES8388) */
void es8388_set_speaker_vol(uint8_t pct);

/** Set headphone output volume (ROUT1/LOUT1).
 *  pct: 0–100 (maps to 0.0–1.0 on ES8388) */
void es8388_set_hp_vol(uint8_t pct);

#ifdef __cplusplus
}
#endif