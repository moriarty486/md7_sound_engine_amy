/*
 * es8388_driver.h — ES8388 Audio Codec Driver
 *
 * Board C initializes the ES8388 autonomously at boot.
 * I²C bus: IO21 (SDA), IO47 (SCL) — private bus, not shared.
 */
#pragma once
#include <stdbool.h>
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
 *  pct: 0–100, cached and applied through DAC digital attenuation. */
void es8388_set_speaker_vol(uint8_t pct);

/** Set headphone output volume (ROUT1/LOUT1).
 *  pct: 0–100, cached and applied through DAC digital attenuation. */
void es8388_set_hp_vol(uint8_t pct);

/** Select which cached volume drives the shared DAC digital attenuator. */
void es8388_set_headphone_active(bool active);

/** Unmute the DAC after I2S/MCLK are stable and silence is preloaded. */
void es8388_start_playback(void);

/** Ramp the shared DAC volume to -96 dB while preserving the active DAC path. */
void es8388_enter_idle(void);

/** Apply the user-guide mute after the idle volume ramp has completed. */
void es8388_finish_idle(void);

/** Ramp the shared DAC volume back to the selected output volume. */
void es8388_exit_idle(void);

#ifdef __cplusplus
}
#endif