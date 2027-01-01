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

/** Access ES8388 registers through the codec's private I2C device. */
esp_err_t es8388_write_register(uint8_t reg, uint8_t value);
esp_err_t es8388_read_register(uint8_t reg, uint8_t *value);

/** Set speaker output volume (ROUT2/LOUT2).
 *  pct: 0–100, cached and applied through DAC digital attenuation. */
void es8388_set_speaker_vol(uint8_t pct);

/** Set headphone output volume (ROUT1/LOUT1).
 *  pct: 0 selects minimum OUT1 gain plus DAC mute; 1–100 spans the
 *  full OUT1 analog range while the DAC remains at 0 dB. */
void es8388_set_hp_vol(uint8_t pct);

/** Select and apply the cached speaker or headphone volume path. */
void es8388_set_headphone_active(bool active);

/** Dual output: when enabled the speaker amplifier stays on and OUT2 is
 *  driven alongside OUT1 while headphones are plugged, so both outputs play.
 *  Disabled (default) restores the exclusive speaker-or-headphone behaviour.
 *  Board A owns the persisted setting and pushes it at boot and on change. */
void es8388_set_dual_out(bool enabled);
bool es8388_get_dual_out(void);

/** Restore the persisted Dual Out setting (NVS) before the jack task applies
 *  the first plug state.  Board A pushes the authoritative value later. */
void es8388_dual_out_init(void);

/** Re-apply the output routing and volume.  Called when the USB-audio stream
 *  starts/stops: with Dual Audio Output ON the local speaker/headphones then
 *  play alongside USB using the same AMY per-source gains. */
void es8388_refresh_output(void);

/** Last hardware output percentages (100% in normal use — user volume is
 *  applied in AMY per-source) — saved/restored by the factory speaker test
 *  so the tone plays at a known level. */
uint8_t es8388_get_speaker_vol(void);
uint8_t es8388_get_hp_vol(void);

/** Unmute the DAC after I2S/MCLK are stable and silence is preloaded. */
void es8388_start_playback(void);

#ifdef __cplusplus
}
#endif