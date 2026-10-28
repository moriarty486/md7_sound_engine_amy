/*
 * es8388_bridge.cpp — ES8388 Volume Control
 *
 * Volume registers from ES8388 datasheet (via ML_SynthTools reference implementation).
 * Uses I2C bus (initialized in amy_bridge.cpp).
 */
#include "es8388_driver.h"
#include <cmath>   /* std::lround in volume_to_out1_reg */
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "ES8388_BRIDGE";
#define ES8388_DACCONTROL3 0x19
#define ES8388_DACCONTROL4 0x1A
#define ES8388_DACCONTROL5 0x1B
#define ES8388_DACCONTROL24 0x2E
#define ES8388_DACCONTROL25 0x2F
#define ES8388_DACCONTROL26 0x30   /* LOUT2 — speaker amplifier left  */
#define ES8388_DACCONTROL27 0x31   /* ROUT2 — speaker amplifier right */
/* Speaker protection ceiling (see es8388_init_i2c in amy_bridge.cpp):
 * 0x13 = -11 dB, the loudest value validated with the 8 ohm / 1 W speaker.
 * The user volume control is allowed to move OUT2 only BETWEEN 0x00 and
 * this ceiling, so no volume setting can overdrive the amplifier. */
#define ES8388_OUT2_CEILING 0x13
#define ES8388_OUT2_FLOOR   0x00
#define ES8388_DAC_MUTED    0x26
#define ES8388_DAC_ACTIVE   0x22
#define ES8388_OUT1_MIN     0x00
#define ES8388_OUT1_MAX     0x21

static SemaphoreHandle_t s_codec_mutex;
static uint8_t s_speaker_pct = 80;
static uint8_t s_headphone_pct = 60;
static bool s_headphone_active;
static bool s_playback_started;

static esp_err_t es8388_wr(uint8_t reg, uint8_t val)
{
    return es8388_write_register(reg, val);
}

static SemaphoreHandle_t codec_mutex(void)
{
    if (!s_codec_mutex) s_codec_mutex = xSemaphoreCreateMutex();
    return s_codec_mutex;
}

/* Speaker volume -> OUT2 register, 0x00 (-30 dB) … 0x13 (-11 dB).
 * The taper is quadratic in the remaining range so that normal listening
 * settings sit next to the ceiling: 100 % = 0x13, 80 % = 0x12 (1 dB down),
 * 50 % = 0x0E, 0 % = 0x00.  Keeping the attenuation here (analogue) rather
 * than in the DAC's digital volume means the digital path always runs at
 * full scale — better SNR and no patch loses level to a hidden digital
 * gain. */
static constexpr uint8_t volume_to_out2_reg(uint8_t pct)
{
    if (pct >= 100) return ES8388_OUT2_CEILING;
    const uint32_t span = ES8388_OUT2_CEILING - ES8388_OUT2_FLOOR;   /* 19 dB */
    const uint32_t left = 100u - pct;
    uint32_t atten = (left * left * span + 5000u) / 10000u;           /* rounded */
    if (atten > span) atten = span;
    return (uint8_t)(ES8388_OUT2_CEILING - atten);
}

static_assert(volume_to_out2_reg(0) == ES8388_OUT2_FLOOR,
              "0% must clamp to the OUT2 floor");
static_assert(volume_to_out2_reg(100) == ES8388_OUT2_CEILING,
              "100% must reach exactly the speaker ceiling");

static constexpr uint8_t volume_to_out1_reg(uint8_t pct)
{
    return pct >= 100 ? ES8388_OUT1_MAX
                      : (uint8_t)(((uint16_t)pct * ES8388_OUT1_MAX + 50) / 100);
}

static_assert(volume_to_out1_reg(0) == ES8388_OUT1_MIN, "0% must select minimum OUT1 gain");
static_assert(volume_to_out1_reg(100) == ES8388_OUT1_MAX, "100% must select maximum OUT1 gain");

/*
 * DIGITAL VOLUME INVARIANT
 * ------------------------
 * DACCONTROL4/5 (the DAC's digital volume) is ALWAYS at 0 dB (0x00) — only
 * the mute path writes 0xC0.  Both output paths attenuate in the analogue
 * domain instead:
 *      speaker      -> OUT2 (LOUT2/ROUT2), 0x00 … 0x13 ceiling
 *      headphones   -> OUT1 (LOUT1/ROUT1), full analogue range
 * so the DAC always receives full-scale samples and no patch can be made
 * quiet by a stray digital gain.  The volume control is the only thing that
 * changes the level the user hears.
 */
static void apply_active_volume_locked(void)
{
    const uint8_t pct = s_headphone_active ? s_headphone_pct : s_speaker_pct;
    const bool muted = !s_playback_started || pct == 0;
    esp_err_t ret = ESP_OK;

    if (muted) ret |= es8388_wr(ES8388_DACCONTROL3, ES8388_DAC_MUTED);
    ret |= es8388_wr(ES8388_DACCONTROL4, muted ? 0xC0 : 0x00);   /* 0 dB */
    ret |= es8388_wr(ES8388_DACCONTROL5, muted ? 0xC0 : 0x00);   /* 0 dB */

    if (s_headphone_active) {
        const uint8_t out1_reg = volume_to_out1_reg(pct);
        ret |= es8388_wr(ES8388_DACCONTROL24, out1_reg);
        ret |= es8388_wr(ES8388_DACCONTROL25, out1_reg);
    } else {
        /* Speaker: attenuate the analogue stage, never past the ceiling. */
        const uint8_t out2_reg = volume_to_out2_reg(pct);
        ret |= es8388_wr(ES8388_DACCONTROL26, out2_reg);
        ret |= es8388_wr(ES8388_DACCONTROL27, out2_reg);
    }
    if (!muted) ret |= es8388_wr(ES8388_DACCONTROL3, ES8388_DAC_ACTIVE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Volume update failed: %s", esp_err_to_name(ret));
    } else {
        /* Log the applied path once per change: the DAC number here must
         * always be 0.0 dB (or "muted"), which is the invariant above. */
        ESP_LOGI(TAG, "volume path: %s %u%%%s → DAC digital %s, %s=0x%02X",
                 s_headphone_active ? "headphone" : "speaker", pct,
                 muted ? " (muted)" : "",
                 muted ? "-96 dB" : "0.0 dB",
                 s_headphone_active ? "OUT1" : "OUT2",
                 s_headphone_active ? volume_to_out1_reg(pct)
                                    : volume_to_out2_reg(pct));
    }
}

extern "C" {

void es8388_set_speaker_vol(uint8_t pct)
{
    if (pct > 100) pct = 100;
    SemaphoreHandle_t mutex = codec_mutex();
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    s_speaker_pct = pct;
    if (!s_headphone_active) apply_active_volume_locked();
    xSemaphoreGive(mutex);
    ESP_LOGI(TAG, "SPK volume: %u%% → OUT2=0x%02X (DAC digital 0 dB)",
             pct, volume_to_out2_reg(pct));
}

void es8388_set_hp_vol(uint8_t pct)
{
    if (pct > 100) pct = 100;
    SemaphoreHandle_t mutex = codec_mutex();
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    s_headphone_pct = pct;
    bool applied = s_headphone_active;
    if (s_headphone_active) apply_active_volume_locked();
    xSemaphoreGive(mutex);
    ESP_LOGI(TAG, "HP volume: %u%% (OUT1=0x%02x%s)%s", pct,
             volume_to_out1_reg(pct), pct == 0 ? ", muted" : "",
             applied ? "" : " [stored — HP path not active, jacks unplugged?]");
}

void es8388_set_headphone_active(bool active)
{
    SemaphoreHandle_t mutex = codec_mutex();
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    s_headphone_active = active;
    apply_active_volume_locked();
    xSemaphoreGive(mutex);
}

uint8_t es8388_get_speaker_vol(void)
{
    return s_speaker_pct;
}

uint8_t es8388_get_hp_vol(void)
{
    return s_headphone_pct;
}

void es8388_start_playback(void)
{
    SemaphoreHandle_t mutex = codec_mutex();
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    s_playback_started = true;
    apply_active_volume_locked();
    xSemaphoreGive(mutex);
}

}  /* extern "C" */
