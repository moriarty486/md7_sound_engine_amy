/*
 * outpwr_test.c — ES8388 speaker-path output-power characterisation
 *
 * TEMPORARY bench tool.  Answers "how much power does this board actually
 * put into an 8 Ω speaker, and where is the limit?".
 *
 * The power stage on this board is NOT the codec: LOUT2/ROUT2 are line-level
 * outputs that feed 330 Ω → 1 µF → 30 kΩ into an NS4150C class-D amplifier,
 * and the speaker hangs on PA_OUTL±/PA_OUTR±.  Everything below therefore
 * measures the whole chain (digital → DAC volume → OUT2 gain → NS4150C).
 *
 * The test drives a sine of exactly known digital amplitude (bypassing the
 * synth engine's bus volume), sweeps it in 0.5 dB-accurate steps, and prints
 * what the digital path and the codec registers are doing.  Connect a DMM
 * (AC volts, or a scope) across the speaker terminals — the printed ladder is
 * the time base for the readings, and the voltage at which the reading stops
 * rising is the clipping point, i.e. the maximum output power.
 *
 * Procedure
 *   1. Nothing plugged into the 3.5 mm jack (otherwise the speaker amp is
 *      switched off), speaker connected, free air.
 *   2. Reset Board C; the sweep starts OUTPWR_START_DELAY_MS after boot.
 *   3. Note the AC voltage for every printed step.
 *   4. Put the largest "0 dBFS, OUT2=0x21" reading into OUTPWR_CAL_MVRMS,
 *      rebuild: the table then also prints absolute Vrms and watts.
 *
 * P = Vrms² / 8 Ω.
 */
#include "outpwr_test.h"

#include "amy_bridge.h"
#include "es8388_driver.h"
#include "pin_config_c.h"

#include "driver/gpio.h"
#include "driver/temperature_sensor.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <math.h>
#include <stdio.h>

/* ── configuration ─────────────────────────────────────────────────── */
#define OUTPWR_FREQ_HZ        400      /* DMM-friendly, near the 8 Ω minimum */
#define OUTPWR_START_DELAY_MS 6000
#define OUTPWR_STEP_MS        2200     /* per ladder step (settle + measure) */
#define OUTPWR_SETTLE_MS      300
#define OUTPWR_SOAK_MS        12000    /* held at maximum level */
#define OUTPWR_SOAK_REPORT_MS 2000
#define OUTPWR_SPEAKER_OHM    8.0f

/* Set to the AC voltage measured across the speaker at 0 dBFS with
 * OUT2 = 0x21 (the last step) to get absolute watts below.  0 = raw only. */
#define OUTPWR_CAL_MVRMS      0

/* Full-scale sine RMS used as the digital reference. */
#define OUTPWR_FS_RMS         23170

/* ── ES8388 registers touched by this test ─────────────────────────── */
#define REG_DAC_L        0x1A   /* LDAC digital volume: 0x00 = 0 dB, 0.5 dB/LSB */
#define REG_DAC_R        0x1B
#define REG_DACPOWER     0x04
#define REG_DACCTRL3     0x19
#define REG_OUT2_L       0x30   /* LOUT2 volume: 0x00 = -30 dB, 0x1E = 0 dB */
#define REG_OUT2_R       0x31
#define OUT2_APP_VALUE   0x13   /* value es8388_init_i2c() programs:
                                 * the speaker protection ceiling (-11 dB) */
#define OUT2_0DB         0x1E

static uint8_t rd(uint8_t reg)
{
    uint8_t v = 0xFF;
    (void)es8388_read_register(reg, &v);
    return v;
}

static void wr(uint8_t reg, uint8_t val)
{
    if (es8388_write_register(reg, val) != ESP_OK) {
        printf("[OUTPWR] write %02X=%02X FAILED\n", reg, val);
    }
}

/* Datasheet/esp-adf mapping: DAC digital volume 0.5 dB per LSB, 0 dB at 0x00.
 * OUT2 volume 1 dB per LSB with 0x1E = 0 dB (0x00 = -30 dB, 0x21 = +3 dB). */
static float dac_db(uint8_t reg)  { return -0.5f * (float)(reg & 0x3F); }
static float out2_db(uint8_t reg) { return (float)(reg & 0x3F) - 30.0f; }

static void set_out2(uint8_t val)
{
    wr(REG_OUT2_L, val);
    wr(REG_OUT2_R, val);
}

static int16_t dbfs_to_amp(float dbfs)
{
    float amp = 32767.0f * powf(10.0f, dbfs / 20.0f);
    if (amp < 0) amp = 0;
    if (amp > 32767.0f) amp = 32767.0f;
    return (int16_t)lrintf(amp);
}

/* One measured step: hold the level, then report what actually came out. */
static void measure_step(const char *phase, int idx, int total,
                         float dbfs, uint8_t out2)
{
    const uint8_t dac = rd(REG_DAC_L);
    amy_bridge_test_sine(true, OUTPWR_FREQ_HZ, dbfs_to_amp(dbfs));
    vTaskDelay(pdMS_TO_TICKS(OUTPWR_SETTLE_MS));
    amy_bridge_measure_fetch(NULL, NULL);            /* drop the transient */
    amy_bridge_diag_peak_fetch();                    /* drop the stale peak */
    vTaskDelay(pdMS_TO_TICKS(OUTPWR_STEP_MS - OUTPWR_SETTLE_MS));

    int32_t  dc  = 0;
    uint32_t rms = 0;
    amy_bridge_measure_fetch(&dc, &rms);
    const uint32_t peak = amy_bridge_diag_peak_fetch();
    const float crest = (rms > 0) ? (float)peak / (float)rms : 0.0f;
    const float rel_db = dac_db(dac) + (out2_db(out2) - out2_db(OUT2_APP_VALUE));

    printf("[OUTPWR] %s %d/%d dig=%+.1fdBFS out2=0x%02X(%+.1fdB) dac=0x%02X(%+.1fdB)"
           " | peak=%u rms=%u crest=%.2f dc=%+d\n",
           phase, idx, total, (double)dbfs, out2, (double)out2_db(out2),
           dac, (double)(dac_db(dac) + 0.0f), (unsigned)peak, (unsigned)rms,
           (double)crest, (int)dc);

    if (crest > 0.0f && crest < 1.30f) {
        printf("[OUTPWR]   ^ clipped or limited in the DIGITAL domain "
               "(crest %.2f, a clean sine is 1.41)\n", (double)crest);
    }
    const int32_t dc_limit = 32767 / 500;        /* 0.2 % FS */
    if (dc > dc_limit || dc < -dc_limit) {
        printf("[OUTPWR]   ^ %+d LSB DC offset (%.2f%% FS) — a DC offset heats "
               "the voice coil without making sound\n",
               (int)dc, 100.0 * (double)dc / 32767.0);
    }
#if OUTPWR_CAL_MVRMS > 0
    {
        const float v = (float)OUTPWR_CAL_MVRMS / 1000.0f
                        * ((float)rms / (float)OUTPWR_FS_RMS)
                        * powf(10.0f, rel_db / 20.0f);
        const float w = v * v / OUTPWR_SPEAKER_OHM;
        printf("[OUTPWR]   est: %.2f Vrms into %.0f ohm = %.3f W%s\n",
               (double)v, (double)OUTPWR_SPEAKER_OHM, (double)w,
               (w > 1.0f) ? "  <-- ABOVE the 1 W speaker rating" : "");
    }
#else
    (void)rel_db;
#endif
}

/* Enable the speaker amps for the measurement and make AMP_EN readable.
 * (HP_DET cannot be read here: the jack-detect task owns that pad through the
 * ADC, which puts it in analogue mode and disables the digital input.) */
static void amps_on(void)
{
    gpio_set_direction(PIN_AMP_EN, GPIO_MODE_INPUT_OUTPUT);
    gpio_set_level(PIN_AMP_EN, 1);
    vTaskDelay(pdMS_TO_TICKS(5));
}

static temperature_sensor_handle_t s_temp;
static float temp_c(void)
{
    float c = 0.0f;
    if (s_temp && temperature_sensor_get_celsius(s_temp, &c) == ESP_OK) return c;
    return -999.0f;
}

static void outpwr_task(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(OUTPWR_START_DELAY_MS));

    /* Die temperature is only a proxy for the board warming up; the speaker's
     * own temperature cannot be read from firmware. */
    {
        temperature_sensor_config_t cfg =
            TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
        if (temperature_sensor_install(&cfg, &s_temp) == ESP_OK) {
            temperature_sensor_enable(s_temp);
        } else {
            s_temp = NULL;
        }
    }

    const uint8_t saved_vol = es8388_get_speaker_vol();
    const uint8_t out2_app  = rd(REG_OUT2_L);

    printf("[OUTPWR] ==== output power test: %u Hz, %u ms/step, %u ms soak ====\n",
           (unsigned)OUTPWR_FREQ_HZ, (unsigned)OUTPWR_STEP_MS,
           (unsigned)OUTPWR_SOAK_MS);
    amps_on();
    printf("[OUTPWR] LOUT2/ROUT2 are line-level (330 R + 30 k into the "
           "NS4150C); the power stage is the amplifier\n");
    printf("[OUTPWR] speaker amps forced ON (AMP_EN=%d) — unplug headphones "
           "before running, they would get the same full-level tone\n",
           gpio_get_level(PIN_AMP_EN));
    printf("[OUTPWR] app setting: dac=0x%02X(%+.1fdB) out2=0x%02X(%+.1fdB) "
           "dacpower=0x%02X dacctrl3=0x%02X  die=%.1fC\n",
           rd(REG_DAC_L), (double)(dac_db(rd(REG_DAC_L)) + 0.0f),
           out2_app, (double)out2_db(out2_app),
           rd(REG_DACPOWER), rd(REG_DACCTRL3), (double)temp_c());
    if (rd(REG_DACPOWER) == 0xC0) {
        printf("[OUTPWR] WARNING: DAC/outputs are powered down (0xC0) — "
               "no signal can reach the amplifier\n");
    }

    /* The test owns the output path while it runs. */
    amy_bridge_diag_set_local_output(true);
    es8388_set_speaker_vol(100);      /* DAC 0 dB + unmuted */
    set_out2(OUT2_APP_VALUE);

    /* Phase 1 — digital ladder with the analogue gain at the app setting.
     * This is the range the firmware can use without touching the codec. */
    static const float ladder[] = { -40.0f, -20.0f, -12.0f, -6.0f,
                                    -3.0f, -1.0f, 0.0f };
    const int ladder_n = (int)(sizeof(ladder) / sizeof(ladder[0]));
    printf("[OUTPWR] --- phase 1: digital level (OUT2 fixed at 0x%02X) ---\n",
           OUT2_APP_VALUE);
    for (int i = 0; i < ladder_n; i++) {
        measure_step("P1", i + 1, ladder_n, ladder[i], OUT2_APP_VALUE);
    }

    /* Phase 2 — analogue OUT2 ladder at digital full scale.  Comparing the
     * DMM readings of consecutive steps gives the real dB per register step
     * (the mapping above is the datasheet's, not a measurement). */
    static const uint8_t out2_ladder[] = { 0x21, 0x1E, 0x1B, 0x18,
                                           0x15, 0x12, 0x0C, 0x00 };
    const int out2_n = (int)(sizeof(out2_ladder) / sizeof(out2_ladder[0]));
    printf("[OUTPWR] --- phase 2: OUT2 gain at 0 dBFS ---\n");
    for (int i = 0; i < out2_n; i++) {
        set_out2(out2_ladder[i]);
        measure_step("P2", i + 1, out2_n, 0.0f, out2_ladder[i]);
    }

    /* Phase 3 — thermal soak at the maximum the board can produce.  Watch the
     * die temperature and confirm the output does not drift. */
    set_out2(OUT2_APP_VALUE);
    amy_bridge_test_sine(true, OUTPWR_FREQ_HZ, dbfs_to_amp(0.0f));
    vTaskDelay(pdMS_TO_TICKS(OUTPWR_SETTLE_MS));
    amy_bridge_measure_fetch(NULL, NULL);
    printf("[OUTPWR] --- phase 3: soak at 0 dBFS / OUT2=0x%02X ---\n",
           OUT2_APP_VALUE);
    for (int t = 0; t < OUTPWR_SOAK_MS; t += OUTPWR_SOAK_REPORT_MS) {
        vTaskDelay(pdMS_TO_TICKS(OUTPWR_SOAK_REPORT_MS));
        int32_t dc = 0;
        uint32_t rms = 0;
        amy_bridge_measure_fetch(&dc, &rms);
        printf("[OUTPWR] soak t=%5ums rms=%u dc=%+d die=%.1fC\n",
               (unsigned)(t + OUTPWR_SOAK_REPORT_MS), (unsigned)rms, (int)dc,
               (double)temp_c());
    }

    /* Restore the application's configuration. */
    amy_bridge_test_sine(false, OUTPWR_FREQ_HZ, 0);
    set_out2(out2_app ? out2_app : OUT2_APP_VALUE);
    es8388_set_speaker_vol(saved_vol);
    amy_bridge_diag_set_local_output(false);

    gpio_set_direction(PIN_AMP_EN, GPIO_MODE_OUTPUT);   /* amps on: jack empty */
    gpio_set_level(PIN_AMP_EN, 1);
    printf("[OUTPWR] done: restored dac=0x%02X out2=0x%02X vol=%u%%\n",
           rd(REG_DAC_L), rd(REG_OUT2_L), (unsigned)saved_vol);
    printf("[OUTPWR] 1 W into %.0f ohm = %.2f Vrms; the NS4150C on 5 V cannot "
           "exceed roughly 1.3-1.5 W into 8 ohm, so full level is above the "
           "speaker's rating — attenuate OUT2 (0x%02X = 0 dB is %.1f dB below "
           "the app setting)\n",
           (double)OUTPWR_SPEAKER_OHM,
           (double)sqrtf(1.0f * OUTPWR_SPEAKER_OHM), OUT2_0DB,
           (double)(out2_db(OUT2_APP_VALUE) - out2_db(OUT2_0DB)));
    if (s_temp) {
        temperature_sensor_disable(s_temp);
        temperature_sensor_uninstall(s_temp);
    }
    vTaskDelete(NULL);
}

void outpwr_test_start(void)
{
    xTaskCreate(outpwr_task, "outpwr", 4096, NULL, 2, NULL);
}
