/*
 * amy_bridge.cpp — UART Protocol → AMY Synth Engine Bridge
 *
 * Translates Board A's UART commands into AMY events.
 * ES8388 gets I2C register init only; AMY handles I2S audio directly.
 */

#include "amy_bridge.h"
#include "pin_config_c.h"

extern "C" {
#include "amy/amy.h"
}

#include <stdio.h>

/* ── ES8388 register definitions (from datasheet + ML_SynthTools) ── */
#define ES8388_ADDR           0x10
#define ES8388_CONTROL1        0x00
#define ES8388_CONTROL2        0x01
#define ES8388_CHIPPOWER       0x02
#define ES8388_ADCPOWER        0x03
#define ES8388_DACPOWER        0x04
#define ES8388_MASTERMODE      0x08
#define ES8388_DACCONTROL1     0x17
#define ES8388_DACCONTROL2     0x18
#define ES8388_DACCONTROL3     0x19
#define ES8388_DACCONTROL4     0x1a
#define ES8388_DACCONTROL5     0x1b
#define ES8388_DACCONTROL6     0x1c
#define ES8388_DACCONTROL16    0x26
#define ES8388_DACCONTROL17    0x27
#define ES8388_DACCONTROL20    0x2a
#define ES8388_DACCONTROL21    0x2b
#define ES8388_DACCONTROL23    0x2d
#define ES8388_DACCONTROL24    0x2e
#define ES8388_DACCONTROL25    0x2f
#define ES8388_DACCONTROL26    0x30
#define ES8388_DACCONTROL27    0x31

#include <driver/i2c.h>
#include <driver/i2s_std.h>

#define I2C_MASTER_NUM       I2C_NUM_0
#define I2C_MASTER_FREQ_HZ   400000

static esp_err_t es8388_write_reg(uint8_t reg, uint8_t val)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (ES8388_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, val, true);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    return ret;
}

static esp_err_t es8388_read_reg(uint8_t reg, uint8_t *val)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (ES8388_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (ES8388_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read_byte(cmd, val, I2C_MASTER_NACK);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    return ret;
}

/* ── ES8388 I2C initialisation (verified Arduino synth sequence) ── */
void es8388_init_i2c(void)
{
    i2c_config_t conf = {};
    conf.mode             = I2C_MODE_MASTER;
    conf.sda_io_num       = PIN_ES8388_SDA;
    conf.scl_io_num       = PIN_ES8388_SCL;
    conf.sda_pullup_en    = GPIO_PULLUP_ENABLE;
    conf.scl_pullup_en    = GPIO_PULLUP_ENABLE;
    conf.master.clk_speed = I2C_MASTER_FREQ_HZ;
    i2c_param_config(I2C_MASTER_NUM, &conf);
    i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);

    /* ── Chip reset ── */
    es8388_write_reg(ES8388_CONTROL1, 0x80);
    vTaskDelay(pdMS_TO_TICKS(10));
    es8388_write_reg(ES8388_CONTROL1, 0x06);
    es8388_write_reg(ES8388_CONTROL2, 0x50);

    /* Verify chip responds */
    uint8_t id1 = 0, id2 = 0;
    es8388_read_reg(ES8388_CONTROL1, &id1);
    es8388_read_reg(ES8388_CONTROL2, &id2);
    printf("[ES8388] Reset: CONTROL1=0x%02x CONTROL2=0x%02x %s\n",
           id1, id2, (id1==0x06 && id2==0x50) ? "OK" : "FAIL!");

    /*
     * Verified register sequence from ES8388_Setup()
     * (esp32_s3_test_es8388_fuck_me / Arduino synth — known working)
     */

    /* ── Slave mode ── */
    es8388_write_reg(ES8388_MASTERMODE, 0x00);

    /* ── Power down before config ── */
    es8388_write_reg(ES8388_CHIPPOWER, 0xFF);
    vTaskDelay(pdMS_TO_TICKS(10));

    /* ── VMID & references ── */
    es8388_write_reg(ES8388_CONTROL1, 0x36);   /* vmidsel=50k, enRef, SeqEn */
    es8388_write_reg(ES8388_CONTROL2, 0x72);   /* analog references */

    /* ── DAC power: LOUT1 + ROUT1 on ── */
    es8388_write_reg(ES8388_DACPOWER, 0x3C);

    /* ── ADC off ── */
    es8388_write_reg(ES8388_ADCPOWER, 0xFF);

    /* ── I2S format: 16-bit Philips ── */
    es8388_write_reg(ES8388_DACCONTROL1, 0x18);   /* 16-bit I2S */

    /* ── DAC single speed ── */
    es8388_write_reg(ES8388_DACCONTROL2, 0x02);

    /* ── DAC volume: 0x00 = 0 dB (max, Arduino reference) ── */
    es8388_write_reg(ES8388_DACCONTROL4, 0x00);
    es8388_write_reg(ES8388_DACCONTROL5, 0x00);

    /* ── Mixer: DAC → outputs ── */
    es8388_write_reg(ES8388_DACCONTROL16, 0x00);   /* LMIXSEL=LIN1, RMIXSEL=RIN1 */
    es8388_write_reg(ES8388_DACCONTROL17, 0x90);   /* LD2LO=1, LI2LO=0 */
    es8388_write_reg(ES8388_DACCONTROL20, 0x90);   /* RD2RO=1, RI2RO=0 */

    /* ── Output volumes: Arduino reference 0x21 ── */
    es8388_write_reg(ES8388_DACCONTROL24, 0x21);   /* LOUT1 */
    es8388_write_reg(ES8388_DACCONTROL25, 0x21);   /* ROUT1 */
    es8388_write_reg(ES8388_DACCONTROL26, 0x21);   /* LOUT2 */
    es8388_write_reg(ES8388_DACCONTROL27, 0x21);   /* ROUT2 */

    /* ── DAC soft-ramp (bit5) + slowest rate (bits6-7=3), unmuted (bit2=0) ── */
    es8388_write_reg(ES8388_DACCONTROL3, 0xE0);   /* soft-ramp on, 128 LRCK rate */

    /* ── Click-free enable (DACCONTROL6 bit3) ── */
    es8388_write_reg(ES8388_DACCONTROL6, 0x08);   /* eliminates ticks */

    /* ── Power up everything ── */
    es8388_write_reg(ES8388_CHIPPOWER, 0x00);
    vTaskDelay(pdMS_TO_TICKS(50));

    printf("[ES8388] Init OK\n");
}

/* ── Sound FX ID → AMY patch mapping ──────────── */
struct fx_map_t {
    uint16_t synth_type;   /* 0 = Juno-6, 1 = DX7, 2 = piano, 3 = PCM */
    uint16_t patch_number;
    uint8_t  num_voices;
    const char *name;
};

static const fx_map_t s_fx_map[] = {
    /* 0-4: MultiSawSynth → Juno-6 patches */
    { 0, 0,   6, "Juno Saw" },
    { 0, 12,  6, "Juno Poly" },
    { 0, 24,  6, "Robbo" },
    { 0, 5,   6, "SawSquare" },
    { 0, 87,  6, "Shutter" },
    /* 5-12: EasySynth → DX7 + Juno patches */
    { 1, 5,   4, "Vibes" },       /* DX7 vibraphone */
    { 0, 18,  6, "Brass" },
    { 1, 71,  4, "Clarinet" },
    { 1, 46,  4, "Harp" },
    { 0, 49,  6, "Strings" },
    { 0, 87,  6, "Lead" },
    { 1, 14,  4, "Bell" },
    { 0, 53,  6, "Organ" },
    /* 13-17: ML_EPiano → Piano partials + DX7 */
    { 2, 0,   8, "E.Piano" },
    { 1, 1,   4, "FM EP" },
    { 3, 0,   8, "Ac Piano" },
    { 1, 5,   4, "Vibes 2" },
    { 1, 15,  4, "OceanPad" },
    /* 18-22: FmSynth → DX7 patches */
    { 1, 19,  4, "Organ 2" },
    { 1, 29,  4, "Harmonica" },
    { 1, 32,  4, "Guitar" },
    { 1, 48,  4, "Strings 2" },
    { 1, 55,  4, "Brass 2" },
    /* 23-27: Sampler → PCM drum kits */
    { 3, 128, 8, "808 Kit" },      /* GM drum bank */
    { 3, 130, 8, "909 Kit" },
    { 0, 64,  6, "Juno Bass" },
    { 0, 67,  6, "Juno Pad" },
    { 1, 88,  4, "DX7 Bass" },
    /* 28-30: Bonus */
    { 0, 10,  6, "Juno Str" },
    { 1, 11,  4, "DX7 MusicBox" },
    { 3, 0,   8, "Grand Piano" },
    /* 31: Sampler (default when sampler mode active) */
    { 0, 0,   6, "Sampler" },
};
#define NUM_FX_MAP (sizeof(s_fx_map) / sizeof(s_fx_map[0]))

static uint8_t s_active_synth = 1;  /* AMY synth number (MIDI ch 1) */

/* ── Initialisation ───────────────────────────── */

/* Our own I2S TX handle — AMY renders, we write to I2S */
static i2s_chan_handle_t s_tx_handle = NULL;

void amy_bridge_init(void)
{
    amy_config_t cfg = amy_default_config();

    /* ── AMY renders to buffer (we handle I2S ourselves) ── */
    cfg.audio      = AMY_AUDIO_IS_NONE;

    /* ── MIDI enabled (needed for note routing to synths) ── */
    cfg.midi       = AMY_MIDI_IS_UART;
    cfg.midi_in    = -1;   /* don't use hardware UART pin */

    /* ── Voice / osc budget ── */
    cfg.max_voices = 32;
    cfg.max_oscs   = 120;

    /* ── Enable effects + startup bleep ── */
    cfg.features.chorus  = 1;
    cfg.features.reverb  = 1;
    cfg.features.echo    = 1;
    cfg.features.default_synths = 1;  /* Juno-6 on ch1, GM drums on ch10 */
    cfg.features.startup_bleep = 1;

    /* ── Use both cores ── */
    cfg.platform.multicore   = 1;
    cfg.platform.multithread = 1;

    amy_start(cfg);

    /* ── Set up our OWN I2S driver (32-bit slots, MCLK from APLL) ── */
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = 12;   /* more DMA buffers → ~60ms buffer */
    i2s_new_channel(&chan_cfg, &s_tx_handle, NULL);

    i2s_std_config_t std_cfg = {
        .clk_cfg = {
            .sample_rate_hz = 48000,
            .clk_src = I2S_CLK_SRC_DEFAULT,           /* PLL_160M → MCLK */
            .mclk_multiple = I2S_MCLK_MULTIPLE_256,   /* 256 × fs = 12.288 MHz */
        },
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = (gpio_num_t)PIN_I2S_MCLK,
            .bclk = (gpio_num_t)PIN_I2S_BCLK,
            .ws   = (gpio_num_t)PIN_I2S_LRCK,
            .dout = (gpio_num_t)PIN_I2S_DOUT,
            .din  = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv   = false,
            },
        },
    };
    i2s_channel_init_std_mode(s_tx_handle, &std_cfg);

    /* ── Pre-fill DMA with silence to prevent startup underruns ── */
    {
        int16_t silence[AMY_BLOCK_SIZE * 2];
        memset(silence, 0, sizeof(silence));
        for (int i = 0; i < 12; i++) {
            size_t w;
            i2s_channel_preload_data(s_tx_handle, silence, sizeof(silence), &w);
        }
    }

    i2s_channel_enable(s_tx_handle);

    printf("[AMY_BRIDGE] I2S: 48kHz 16-bit, bclk=%d lrc=%d dout=%d mclk=%d\n",
           PIN_I2S_BCLK, PIN_I2S_LRCK, PIN_I2S_DOUT, PIN_I2S_MCLK);

    s_active_synth = 1;
    printf("[AMY_BRIDGE] AMY ready (synth 1 = Juno-6, synth 0 = bleeper)\n");
}

void amy_bridge_update(void)
{
    int16_t *buf = amy_update();

    /* ── Dither: prevent absolute-zero output to avoid cap discharge pop ── */
    {
        static uint8_t s_dither;  /* LFSR for noise shaping */
        s_dither = (s_dither << 1) ^ ((s_dither >> 7) ? 0x1D : 0);
        int16_t d = (int16_t)(s_dither & 3) - 1;  /* -1, 0, +1, +2 LSB */
        for (int i = 0; i < AMY_BLOCK_SIZE * 2; i++) {
            if (buf[i] == 0) buf[i] = d;
        }
    }

    /* Write rendered audio to our I2S driver */
    if (s_tx_handle) {
        size_t written;
        i2s_channel_write(s_tx_handle, buf,
                          AMY_BLOCK_SIZE * 2 * sizeof(int16_t),
                          &written, portMAX_DELAY);
    }
}

/* ── UART command handlers ─────────────────────── */

void amy_bridge_note_on(uint8_t note, uint8_t velocity)
{
    amy_event e = amy_default_event();
    e.synth    = s_active_synth;
    e.midi_note = note;
    e.velocity  = (float)velocity / 127.0f;
    amy_add_event(&e);
}

void amy_bridge_note_off(uint8_t note)
{
    amy_event e = amy_default_event();
    e.synth    = s_active_synth;
    e.midi_note = note;
    e.velocity  = 0.0f;
    amy_add_event(&e);
}

void amy_bridge_set_sound_fx(uint8_t fx_id)
{
    if (fx_id >= NUM_FX_MAP) fx_id = 0;
    const fx_map_t *fx = &s_fx_map[fx_id];

    /* Map synth_type → AMY synth number */
    uint8_t amy_synth;
    switch (fx->synth_type) {
        default:
        case 0: amy_synth = 1;  break;  /* Juno-6 */
        case 1: amy_synth = 2;  break;  /* DX7 */
        case 2: amy_synth = 0;  break;  /* Partials/bleeper (needs custom setup) */
        case 3: amy_synth = 10; break;  /* PCM/Drums */
    }
    s_active_synth = amy_synth;

    amy_event e = amy_default_event();
    e.synth        = amy_synth;
    e.patch_number = fx->patch_number;
    e.num_voices   = fx->num_voices;
    if (fx->synth_type == 2) {
        /* Partials/piano: set wave type + preset for custom PCM */
        e.wave   = PARTIAL;
        e.preset = fx->patch_number;
    }
    amy_add_event(&e);

    printf("[AMY_BRIDGE] FX %d → %s (type=%d synth=%d patch=%d voices=%d)\n",
           fx_id, fx->name, fx->synth_type, amy_synth, fx->patch_number, fx->num_voices);
}

void amy_bridge_all_notes_off(void)
{
    /* Stop all voices by sending velocity=0 to all notes */
    for (int n = 0; n < 128; n++) {
        amy_event e = amy_default_event();
        e.synth    = s_active_synth;
        e.midi_note = n;
        e.velocity  = 0.0f;
        amy_add_event(&e);
    }
}

void amy_bridge_set_volume(uint8_t volume)
{
    /* AMY bus volume: 0.0 – 1.0 */
    float vol = (float)volume / 127.0f;
    amy_event e = amy_default_event();
    e.volume[0] = vol;  /* bus 0 volume */
    amy_add_event(&e);
}

void amy_bridge_set_sustain(bool on)
{
    amy_event e = amy_default_event();
    e.synth = s_active_synth;
    e.pedal = on ? 1 : 0;
    amy_add_event(&e);
}

void amy_bridge_set_octave(int8_t octave)
{
    /* Pitch bend: +/- octaves mapped to +/- 12 semitones per octave */
    float bend = (float)octave;
    amy_event e = amy_default_event();
    e.synth      = s_active_synth;
    e.pitch_bend = bend;  /* in semitones */
    amy_add_event(&e);
}
