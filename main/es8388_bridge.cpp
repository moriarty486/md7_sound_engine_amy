/*
 * es8388_bridge.cpp — ES8388 Volume Control
 *
 * Volume registers from ES8388 datasheet (via ML_SynthTools reference implementation).
 * Uses I2C bus (initialized in amy_bridge.cpp).
 */
#include "es8388_driver.h"
#include "usb_audio_host.h"
#include "pin_config_c.h"
#include <cmath>   /* std::lround in volume_to_out1_reg */
#include "driver/gpio.h"
#include "nvs.h"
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
static uint8_t s_speaker_pct = 100;
static uint8_t s_headphone_pct = 100;
static bool s_headphone_active;
static bool s_playback_started;
/* Dual output: keep the speaker alive while headphones are plugged.  Board A
 * owns the switch and pushes it at boot and on every change; the local NVS
 * copy below only covers a Board C reboot with no Board A restart. */
static bool s_dual_out;
static bool s_dual_out_known;   /* Board A pushed it, or NVS restored it */

/* Board A owns the Dual Out setting and replays it at boot, but Board C also
 * persists it: toggling USB-Audio reboots C on its own, and without a local
 * copy the speaker would revert to muted-while-plugged until Board A restarts.
 * Same namespace/key style as usb_audio_host.c. */
#define DUAL_OUT_NVS_NAMESPACE "system"
#define DUAL_OUT_NVS_KEY       "dual_out"

static esp_err_t es8388_wr(uint8_t reg, uint8_t val)
{
    return es8388_write_register(reg, val);
}

static bool dual_out_nvs_load(void)
{
    nvs_handle_t handle;
    uint8_t enabled = 0;
    if (nvs_open(DUAL_OUT_NVS_NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
        nvs_get_u8(handle, DUAL_OUT_NVS_KEY, &enabled);
        nvs_close(handle);
    }
    return enabled != 0;
}

static void dual_out_nvs_save(bool enabled)
{
    nvs_handle_t handle;
    if (nvs_open(DUAL_OUT_NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) return;
    nvs_set_u8(handle, DUAL_OUT_NVS_KEY, enabled ? 1 : 0);
    nvs_commit(handle);
    nvs_close(handle);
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

/* USB-Audio host streaming with Dual Audio Output ON: the USB device and the
 * local codec play the same block together, but the local side is the normal
 * jack-switched output (headphones take over from the speaker, not speaker +
 * headphones together).  Both carry the same per-source gains already applied
 * in the AMY mix, so the local side stays at its full-scale codec setting. */
static bool usb_dual_active(void)
{
    return s_dual_out && usb_audio_host_is_streaming();
}

/* Dual Audio Output's speaker+headphones-together applies to the local codec
 * only; while USB-Audio streams, "dual" pairs the USB device with whichever
 * local output the headphone jack has selected. */
static bool local_dual_both(void)
{
    return s_dual_out && !usb_audio_host_is_streaming();
}

/* Dual output drives the speaker amplifier from the same jack decision as the
 * codec path, so the amp has to follow a settings change immediately (not on
 * the next plug event) — hence it lives here.  A 5 ms settle before enabling
 * keeps the original unplug sequence: write the OUT2 gain first, let the codec
 * settle, then unmute the amp, which avoids a pop. */
static void apply_output_gate_locked(void)
{
    const bool want_amp = local_dual_both() || !s_headphone_active;
    static bool s_amp_on = false;
    static bool s_pin_ready = false;
    if (!s_pin_ready) {
        gpio_set_direction(PIN_AMP_EN, GPIO_MODE_OUTPUT);
        s_pin_ready = true;
    }
    if (want_amp && !s_amp_on) vTaskDelay(pdMS_TO_TICKS(5));
    gpio_set_level(PIN_AMP_EN, want_amp ? 1 : 0);
    s_amp_on = want_amp;
}

/*
 * DIGITAL VOLUME INVARIANT
 * ------------------------
 * DACCONTROL4/5 (the DAC's digital volume) is ALWAYS at 0 dB (0x00) — only
 * the mute path writes 0xC0.  Both output paths attenuate in the analogue
 * domain instead:
 *      speaker      -> OUT2 (LOUT2/ROUT2), 0x00 … 0x13 ceiling
 *      headphones   -> OUT1 (LOUT1/ROUT1), full analogue range
 * so the DAC always receives full-scale samples and no patch can be made
 * quiet by a stray digital gain.  The user volume is the AMY per-source
 * mixer gain (see amy_bridge_set_source_gain); this stage is normally held
 * at 100 % (full scale / OUT2 ceiling), and only the factory speaker test
 * moves it to a known level.
 */
static void apply_active_volume_locked(void)
{
    const bool dual_both = local_dual_both();
    const bool usb_dual = usb_dual_active();
    /* The output stage runs at full scale: per-mode volumes are applied as
     * per-source gains in the AMY mixer (Board A's source-gain commands), so
     * attenuating the codec here would also attenuate the background
     * Turntable WAV.  Diagnostic tones still use set_speaker/hp_vol to pick
     * their known test level. */
    const uint8_t pct = s_headphone_active ? s_headphone_pct : s_speaker_pct;
    const bool muted = !s_playback_started || pct == 0;
    esp_err_t ret = ESP_OK;

    if (muted) ret |= es8388_wr(ES8388_DACCONTROL3, ES8388_DAC_MUTED);
    ret |= es8388_wr(ES8388_DACCONTROL4, muted ? 0xC0 : 0x00);   /* 0 dB */
    ret |= es8388_wr(ES8388_DACCONTROL5, muted ? 0xC0 : 0x00);   /* 0 dB */

    /* Both stages are written from the ACTIVE path's percentage.  A dual-out
     * speaker on its own cached level would jump to whatever it last held the
     * moment the amp came up, while the nav knob moved only the headphones —
     * one knob has to own everything the user hears.  OUT2 still passes
     * through volume_to_out2_reg(), so the ceiling above always applies. */
    const bool want_out1 = s_headphone_active || dual_both;
    const bool want_out2 = !s_headphone_active || dual_both;
    const uint8_t out1_reg = volume_to_out1_reg(pct);
    const uint8_t out2_reg = volume_to_out2_reg(pct);
    if (want_out1) {
        ret |= es8388_wr(ES8388_DACCONTROL24, out1_reg);
        ret |= es8388_wr(ES8388_DACCONTROL25, out1_reg);
    }
    if (want_out2) {
        /* Speaker: attenuate the analogue stage, never past the ceiling. */
        ret |= es8388_wr(ES8388_DACCONTROL26, out2_reg);
        ret |= es8388_wr(ES8388_DACCONTROL27, out2_reg);
    }
    apply_output_gate_locked();
    if (!muted) ret |= es8388_wr(ES8388_DACCONTROL3, ES8388_DAC_ACTIVE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Volume update failed: %s", esp_err_to_name(ret));
    } else {
        /* Log the applied path once per change: the DAC number here must
         * always be 0.0 dB (or "muted"), which is the invariant above. */
        ESP_LOGI(TAG, "volume path: %s%s %u%%%s → DAC digital %s, OUT1=0x%02X OUT2=0x%02X",
                 s_headphone_active ? "headphone" : "speaker",
                 usb_dual ? "+usb-dual" : (dual_both ? "+dual" : ""), pct,
                 muted ? " (muted)" : "",
                 muted ? "-96 dB" : "0.0 dB", out1_reg, out2_reg);
    }
}

extern "C" {

void es8388_set_speaker_vol(uint8_t pct)
{
    if (pct > 100) pct = 100;
    SemaphoreHandle_t mutex = codec_mutex();
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    s_speaker_pct = pct;
    /* Dual output writes OUT2 too, so apply whenever the speaker is audible
     * rather than only when the headphones are out. */
    if (!s_headphone_active || s_dual_out) apply_active_volume_locked();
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
    bool applied = s_headphone_active || s_dual_out;
    if (applied) apply_active_volume_locked();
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

void es8388_set_dual_out(bool enabled)
{
    SemaphoreHandle_t mutex = codec_mutex();
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    bool changed = (s_dual_out != enabled);
    s_dual_out = enabled;
    s_dual_out_known = true;
    apply_active_volume_locked();
    xSemaphoreGive(mutex);
    if (changed) {
        dual_out_nvs_save(enabled);
        ESP_LOGI(TAG, "Dual output %s — speaker %s with headphones",
                 enabled ? "ON" : "OFF",
                 enabled ? "stays on" : "mutes");
    }
}

void es8388_dual_out_init(void)
{
    /* Board A can beat this to the punch with a boot-time push; its value
     * wins, so don't clobber it with the stored copy. */
    if (s_dual_out_known) {
        ESP_LOGI(TAG, "Dual output: %s (pushed by Board A)",
                 s_dual_out ? "ON" : "OFF");
        return;
    }
    s_dual_out = dual_out_nvs_load();
    s_dual_out_known = true;
    ESP_LOGI(TAG, "Dual output: %s (restored)", s_dual_out ? "ON" : "OFF");
}

bool es8388_get_dual_out(void)
{
    return s_dual_out;
}

/* Re-apply routing/volume after the USB-audio stream starts/stops or its
 * volume changes: with Dual Audio Output ON the local codec then follows the
 * USB-Audio volume and the jack-switched speaker/headphone route. */
void es8388_refresh_output(void)
{
    SemaphoreHandle_t mutex = codec_mutex();
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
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
