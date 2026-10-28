/*
 * raw_pwr_test.c — constant max-RMS output with a live OUT2 control
 *
 * TEMPORARY bench tool.  It sends ONE thing and nothing else: a 400 Hz sine
 * at digital full scale (0 dBFS = maximum RMS the DAC can produce), written
 * straight to I2S by the audio pump.  AMY never contributes a sample, so the
 * signal that reaches the speaker is exactly  int16 → I2S → ES8388 DAC →
 * OUT2 gain → NS4150C  and nothing else.  The DAC digital volume is forced
 * to 0 dB and the DAC unmuted, which makes the OUT2 register the only
 * attenuation in the whole path.
 *
 * You then pick the OUT2 level from Board C's serial console and the tone
 * keeps running at that level, so the speaker can be watched/measured/timed
 * at a constant power for as long as you like.
 *
 *   o<hex>   OUT2 gain register   o13 (default = the -11 dB speaker ceiling)
 *                                   o00 (-30 dB) … o1e (0 dB) … o21 (+3 dB)
 *            Values above 0x13 exceed the 1 W speaker rating; the test
 *            allows them (limit finding) but warns on every change.
 *   d<hex>   DAC digital volume   d00 (0 dB)  d04 (-2 dB)  dc0 (-96 dB)
 *   f<n>     tone frequency Hz    f400
 *   a<n>     level in dBFS        a0 (max RMS, default)  a-6
 *   Up/Down  raise / lower OUT2 by one register step (1 dB), 0x00..0x21
 *   x|stop   silence the output, keeping the codec at the chosen OUT2
 *   r|start  resume the tone at the selected level
 *   m1 / m0  raw output on / off  (m0 hands the output back to AMY)
 *   s        status: registers, sent RMS/DC, I2S errors, die temperature
 *   h|help   help
 *
 * Input is line based with local echo: type the whole command, Enter sends
 * it, backspace corrects it.  (The USB-Serial-JTAG console delivers one
 * keystroke per read, so a naive fgets() would treat every keypress as a
 * separate command.)
 *
 * Every 5 s it also prints a status line, so a soak can be followed without
 * typing anything.  Typical console session:
 *
 *     o1e           -> 0 dB, +11 dB louder than the ceiling set in the app
 *     ...listen / measure...
 *     o13           -> back to -11 dB
 *
 * Headphones must be unplugged: the speaker amplifier is forced on here.
 */
#include "raw_pwr_test.h"

#include "amy_bridge.h"
#include "es8388_driver.h"
#include "pin_config_c.h"

#include "driver/gpio.h"
#include "driver/temperature_sensor.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "amy/amy.h"          /* AMY_BLOCK_SIZE / AMY_SAMPLE_RATE */

#include <math.h>
#include <string.h>
#include <unistd.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

/* ── configuration ─────────────────────────────────────────────────── */
#define RAW_FREQ_HZ         400      /* DMM-friendly, near the 8 Ω minimum */
#define RAW_FREQ_MIN        20
#define RAW_FREQ_MAX        12000
#define RAW_START_DELAY_MS  6000
#define RAW_REPORT_MS       5000
#define RAW_SPEAKER_OHM     8.0f

/* ── ES8388 registers ──────────────────────────────────────────────── */
#define REG_DAC_L        0x1A   /* LDAC volume: 0x00 = 0 dB, 0.5 dB/LSB */
#define REG_DAC_R        0x1B
#define REG_DACPOWER     0x04
#define REG_DACCTRL3     0x19
#define REG_OUT2_L       0x30   /* LOUT2: 0x00 = -30 dB, 0x1E = 0 dB */
#define REG_OUT2_R       0x31
#define OUT2_MAX         0x21   /* datasheet / esp-adf maximum (+3 dB) */
#define OUT2_DEFAULT     0x13   /* -11 dB — the speaker protection ceiling
                                 * programmed by es8388_init_i2c() */
/* Raising OUT2 above this is a deliberate over-stress test: it exceeds the
 * 8 ohm / 1 W speaker's rating.  The test allows it (that is the point of a
 * limit-finding bench tool) but says so loudly every time. */
#define OUT2_SPEAKER_SAFE 0x13

static uint8_t rd(uint8_t reg)
{
    uint8_t v = 0xFF;
    (void)es8388_read_register(reg, &v);
    return v;
}

static void wr(uint8_t reg, uint8_t val)
{
    if (es8388_write_register(reg, val) != ESP_OK) {
        printf("[RAWPWR] write %02X=%02X FAILED\n", reg, val);
    }
}

/* 1 dB per LSB with 0x1E = 0 dB (esp-adf mapping). */
static float out2_db(uint8_t reg) { return (float)(reg & 0x3F) - 30.0f; }
static float dac_db(uint8_t reg)  { return -0.5f * (float)(reg & 0x3F); }

/* ── the signal (generated in the I2S pump, must be fast) ──────────── */
static volatile bool     s_owns_output;
static volatile uint16_t s_freq_hz = RAW_FREQ_HZ;
static volatile int16_t  s_amp = 32767;      /* what the pump emits now */
static volatile int16_t  s_req_amp = 32767;  /* level the user asked for */
static float             s_phase;
static int16_t           s_block[AMY_BLOCK_SIZE * 2];

/* What was actually put in the blocks since the last report. */
static volatile int64_t  s_sum;
static volatile int64_t  s_sumsq;
static volatile uint32_t s_n;

bool raw_pwr_test_owns_output(void)
{
    return s_owns_output;
}

int16_t *raw_pwr_test_fill_block(void)
{
    const float step = 2.0f * (float)M_PI * (float)s_freq_hz /
                       (float)AMY_SAMPLE_RATE;
    const float amp = (float)s_amp;
    float phase = s_phase;
    int64_t sum = 0, sumsq = 0;

    for (int i = 0; i < AMY_BLOCK_SIZE; i++) {
        const int16_t v = (int16_t)lrintf(sinf(phase) * amp);
        s_block[i * 2]     = v;
        s_block[i * 2 + 1] = v;
        sum   += v;
        sumsq += (int64_t)v * v;
        phase += step;
        if (phase >= 2.0f * (float)M_PI) phase -= 2.0f * (float)M_PI;
    }
    s_phase = phase;
    s_sum   += sum;
    s_sumsq += sumsq;
    s_n     += AMY_BLOCK_SIZE;
    return s_block;
}

static void raw_measure_fetch(int32_t *dc, uint32_t *rms)
{
    const int64_t sum   = s_sum;
    const int64_t sumsq = s_sumsq;
    const int64_t n     = s_n;
    s_sum = 0;
    s_sumsq = 0;
    s_n = 0;
    if (dc)  *dc  = n ? (int32_t)(sum / n) : 0;
    if (rms) *rms = n ? (uint32_t)sqrt((double)sumsq / (double)n) : 0;
}

/* ── board state ───────────────────────────────────────────────────── */
static temperature_sensor_handle_t s_temp;
static float temp_c(void)
{
    float c = 0.0f;
    if (s_temp && temperature_sensor_get_celsius(s_temp, &c) == ESP_OK) return c;
    return -999.0f;
}

static int s_amp_restore = 1;
/* Forcing the amplifier on also makes AMP_EN readable (ESP-IDF disables the
 * input path of a plain GPIO_MODE_OUTPUT pin). */
static void amps_force_on(void)
{
    gpio_set_direction(PIN_AMP_EN, GPIO_MODE_INPUT_OUTPUT);
    s_amp_restore = gpio_get_level(PIN_AMP_EN);
    gpio_set_level(PIN_AMP_EN, 1);
    vTaskDelay(pdMS_TO_TICKS(5));
}

/* Values to put back when the raw output is switched off. */
static uint8_t s_saved_dac_l, s_saved_dac_r, s_saved_out2, s_saved_ctrl3;

static void app_codec_restore(void)
{
    wr(REG_OUT2_L, s_saved_out2);
    wr(REG_OUT2_R, s_saved_out2);
    wr(REG_DAC_L, s_saved_dac_l);
    wr(REG_DAC_R, s_saved_dac_r);
    wr(REG_DACCTRL3, s_saved_ctrl3);
}

static void set_out2(uint8_t val)
{
    wr(REG_OUT2_L, val);
    wr(REG_OUT2_R, val);
    const char *warn =
        (val > OUT2_SPEAKER_SAFE)
            ? "  *** ABOVE THE SPEAKER CEILING 0x13 (-11 dB): beyond the 1 W "
              "rating — expect the voice coil to heat up ***"
            : "";
    printf("[RAWPWR] OUT2 -> 0x%02X (%+.1f dB)%s\n", val,
           (double)(out2_db(val) + 0.0f), warn);
}

static void status_line(const char *why)
{
    int32_t  dc = 0;
    uint32_t rms = 0;
    raw_measure_fetch(&dc, &rms);
    const float fs_pct = 100.0f * (float)rms / 23170.0f;
    const float req_db = (s_req_amp > 0)
        ? 20.0f * log10f((float)s_req_amp / 32767.0f) + 0.0f : -99.0f;
    printf("[RAWPWR] %s raw=%s req=%+.1fdBFS f=%uHz dac=0x%02X(%+.1fdB) "
           "out2=0x%02X(%+.1fdB) | sent rms=%u (%.1f%% FS, %+.1f dBFS) "
           "dc=%+d i2s_err=%u die=%.1fC\n",
           why, s_owns_output ? "ON" : "off", (double)req_db,
           (unsigned)s_freq_hz,
           rd(REG_DAC_L), (double)(dac_db(rd(REG_DAC_L)) + 0.0f),
           rd(REG_OUT2_L), (double)(out2_db(rd(REG_OUT2_L)) + 0.0f),
           (unsigned)rms, (double)fs_pct,
           (rms > 0) ? (double)(20.0f * log10f((float)rms / 23170.0f) + 0.0f)
                     : -99.0,
           (int)dc, (unsigned)amy_bridge_i2s_write_errors(), (double)temp_c());
}

/* One arrow-key press = one OUT2 register step = 1 dB.  OUT2 is the only
 * stage the operator changes: digital level, DAC volume, DAC mute state and
 * the amplifiers all stay at maximum. */
static void out2_step(int delta)
{
    /* Everything except OUT2 stays at maximum: DAC digital volume 0 dB and
     * the DAC unmuted.  Re-asserted here so no earlier command can leave a
     * hidden attenuation in the chain while the level is trimmed. */
    if (rd(REG_DAC_L) != 0x00) wr(REG_DAC_L, 0x00);
    if (rd(REG_DAC_R) != 0x00) wr(REG_DAC_R, 0x00);
    if (rd(REG_DACCTRL3) & 0x04) {
        wr(REG_DACCTRL3, (uint8_t)(rd(REG_DACCTRL3) & ~0x04));
    }

    int v = rd(REG_OUT2_L) & 0x3F;
    v += delta;
    if (v < 0) v = 0;
    if (v > OUT2_MAX) v = OUT2_MAX;
    if ((uint8_t)v == (rd(REG_OUT2_L) & 0x3F)) {
        printf("[RAWPWR] OUT2 already at the %s limit (0x%02X)\n",
               delta > 0 ? "maximum" : "minimum", v);
        return;
    }
    set_out2((uint8_t)v);
}

/* Status for the state a command just created: throw the pre-change samples
 * away and measure a 250 ms window (100 whole 400 Hz periods), so the line
 * never mixes old and new levels. */
static void status_now(void)
{
    raw_measure_fetch(NULL, NULL);
    vTaskDelay(pdMS_TO_TICKS(250));
    status_line("now:");
}

static void help_text(void)
{
    printf("[RAWPWR] constant max-RMS test — commands (type + Enter):\n"
           "[RAWPWR]   o<hex>  OUT2 gain  o00=-30dB o13=-11dB(default/CEILING) o1e=0dB\n"
           "[RAWPWR]   d<hex>  DAC volume      d00=0dB d04=-2dB\n"
           "[RAWPWR]   f<n>    tone frequency  f400\n"
           "[RAWPWR]   a<n>    level in dBFS   a0=max RMS a-6=-6dBFS\n"
           "[RAWPWR]   Up/Down  OUT2 -/+ 1 dB (only this stage is adjustable)\n"
           "[RAWPWR]   x|stop   silence the output (codec stays configured)\n"
           "[RAWPWR]   r|start  resume the tone at the selected level\n"
           "[RAWPWR]   m1/m0    raw output on/off   s=status  h=help\n"
           "[RAWPWR] type freely, Enter sends the line, backspace corrects\n");
}

/* ── console ───────────────────────────────────────────────────────── */
/*
 * The USB-Serial-JTAG console returns whatever bytes are available, so a
 * read() can deliver a single keystroke.  fgets() treats such a short read
 * as end-of-file and hands back the fragment, which made every keypress act
 * as its own command ("o", "2", "1" instead of "o21").  This assembles a
 * whole line first, dispatches only on Enter, and echoes what was typed.
 */
static void raw_handle_line(const char *line);

static void raw_console_task(void *arg)
{
    (void)arg;
    char line[32];
    size_t len = 0;
    bool swallow_lf = false;          /* CRLF arrives as two characters */
    int  esc = 0;                     /* 0 none, 1 after ESC, 2 after ESC [ */

    for (;;) {
        char c;
        if (read(STDIN_FILENO, &c, 1) != 1) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        /* Cursor keys arrive as ESC [ A (up) / ESC [ B (down).  They adjust
         * OUT2 directly, so the level can be trimmed while listening. */
        if (esc == 1) {
            esc = (c == '[') ? 2 : 0;
            continue;
        }
        if (esc == 2) {
            esc = 0;
            if (c == 'A')      out2_step(+1);
            else if (c == 'B') out2_step(-1);
            continue;
        }
        if (c == 0x1b) {
            esc = 1;
            continue;
        }

        if (c == '\n' && swallow_lf) { swallow_lf = false; continue; }
        swallow_lf = false;

        if (c == '\r' || c == '\n') {
            swallow_lf = (c == '\r');
            printf("\n");
            fflush(stdout);
            if (len > 0) {
                line[len] = '\0';
                raw_handle_line(line);
                len = 0;
            }
            continue;
        }
        if (c == 0x7f || c == 0x08) {          /* backspace */
            if (len > 0) {
                len--;
                printf("\b \b");
                fflush(stdout);
            }
            continue;
        }
        if (c >= 0x20 && c < 0x7f && len + 1 < sizeof(line)) {
            line[len++] = c;
            printf("%c", c);                   /* local echo */
            fflush(stdout);
        }
    }
}

static void raw_handle_line(const char *line)
{
    const char cmd = line[0];
    const char *argstr = line + 1;
    const bool has_arg = (argstr[0] != '\0');
    const long arg = strtol(argstr, NULL,
                            (cmd == 'o' || cmd == 'd') ? 16 : 10);

    /* Word aliases, so "stop"/"start"/"help" work as typed. */
    if (strcmp(line, "stop") == 0) {
        s_amp = 0;
        printf("[RAWPWR] output STOPPED — digital silence, codec still on "
               "OUT2=0x%02X\n", rd(REG_OUT2_L));
        status_now();
        return;
    }
    if (strcmp(line, "start") == 0) {
        if (!s_owns_output) {
            printf("[RAWPWR] raw output is off — send 'm1' first\n");
            return;
        }
        s_amp = s_req_amp;
        printf("[RAWPWR] output STARTED at %+.1f dBFS\n",
               (s_req_amp > 0)
                   ? (double)(20.0f * log10f((float)s_req_amp / 32767.0f) + 0.0f)
                   : -99.0);
        status_now();
        return;
    }
    if (strcmp(line, "help") == 0) { help_text(); return; }

    switch (cmd) {
    case 'x':                       /* stop: exact digital silence */
        if (!s_owns_output) {
            printf("[RAWPWR] raw output is off — nothing of the test plays\n");
            break;
        }
        s_amp = 0;
        printf("[RAWPWR] output STOPPED — digital silence (keeps OUT2=0x%02X, "
               "'r' resumes)\n", rd(REG_OUT2_L));
        break;
    case 'r':                       /* resume the tone */
        if (!s_owns_output) {
            printf("[RAWPWR] raw output is off — send 'm1' first\n");
            break;
        }
        s_amp = s_req_amp;
        printf("[RAWPWR] output RESUMED (%d samples, %+.1f dBFS)\n",
               s_req_amp,
               (s_req_amp > 0)
                   ? (double)(20.0f * log10f((float)s_req_amp / 32767.0f) + 0.0f)
                   : -99.0);
        break;
    case 'o':
        if (!has_arg) { printf("[RAWPWR] usage: o<hex> e.g. o0f\n"); break; }
        set_out2((uint8_t)(arg > 0x3F ? 0x3F : arg));
        break;
    case 'd':
        if (!has_arg) { printf("[RAWPWR] usage: d<hex> e.g. d04\n"); break; }
        wr(REG_DAC_L, (uint8_t)(arg > 0xC0 ? 0xC0 : arg));
        wr(REG_DAC_R, (uint8_t)(arg > 0xC0 ? 0xC0 : arg));
        printf("[RAWPWR] DAC volume -> 0x%02X (%+.1f dB)\n",
               rd(REG_DAC_L), (double)(dac_db(rd(REG_DAC_L)) + 0.0f));
        break;
    case 'f':
        if (!has_arg || arg < RAW_FREQ_MIN || arg > RAW_FREQ_MAX) {
            printf("[RAWPWR] frequency must be %d..%d Hz\n",
                   RAW_FREQ_MIN, RAW_FREQ_MAX);
            break;
        }
        s_freq_hz = (uint16_t)arg;
        printf("[RAWPWR] tone -> %ld Hz\n", arg);
        break;
    case 'a': {
        if (!has_arg) { printf("[RAWPWR] usage: a<n> e.g. a0 or a-6\n"); break; }
        float dbfs = (float)arg;
        if (dbfs > 0.0f) dbfs = 0.0f;
        if (dbfs < -96.0f) dbfs = -96.0f;
        float amp = 32767.0f * powf(10.0f, dbfs / 20.0f);
        if (amp < 0.0f) amp = 0.0f;
        s_req_amp = (int16_t)lrintf(amp);
        if (s_owns_output) s_amp = s_req_amp;
        printf("[RAWPWR] level -> %+.1f dBFS (amp %d)\n",
               (double)dbfs, s_req_amp);
        break;
    }
    case 'm': {
        if (!has_arg) { printf("[RAWPWR] usage: m1 (on) or m0 (off)\n"); break; }
        const bool on = (argstr[0] == '1');
        printf("[RAWPWR] raw output %s\n", on ? "ON" : "OFF");
        if (on) {
            /* Re-entering raw mode: put the codec back on the maximum
             * analogue path, otherwise the volume restored by 'm0' would
             * silently stay in place and skew the measurement. */
            wr(REG_DAC_L, 0x00);
            wr(REG_DAC_R, 0x00);
            wr(REG_DACCTRL3, (uint8_t)(rd(REG_DACCTRL3) & ~0x04));
            set_out2(rd(REG_OUT2_L) ? rd(REG_OUT2_L) : OUT2_DEFAULT);
            s_amp = s_req_amp;
            s_owns_output = true;
        } else {
            s_amp = 0;
            vTaskDelay(pdMS_TO_TICKS(20));
            app_codec_restore();
            s_owns_output = false;
            printf("[RAWPWR] raw output off — AMY controls the codec again\n");
        }
        break;
    }
    case 's': status_line("status:"); break;
    case 'h': help_text(); break;
    case '\n': case '\r': case '\0': break;
    default: printf("[RAWPWR] unknown '%c' — 'h' for help\n", cmd); break;
    }

    if (cmd != 's') status_now();
}

/* ── start-up ──────────────────────────────────────────────────────── */
static void raw_report_task(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(RAW_REPORT_MS));
        status_line("soak:");
    }
}

static void raw_setup_task(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(RAW_START_DELAY_MS));

    {
        temperature_sensor_config_t cfg =
            TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
        if (temperature_sensor_install(&cfg, &s_temp) == ESP_OK) {
            temperature_sensor_enable(s_temp);
        } else {
            s_temp = NULL;
        }
    }

    /* Take the output away from AMY first, so no note or FX tail can mix in. */
    s_amp = 0;
    s_owns_output = true;
    vTaskDelay(pdMS_TO_TICKS(50));
    amps_force_on();

    /* Maximum analogue path: DAC at 0 dB and unmuted, so OUT2 is the only
     * attenuation between the DAC and the amplifier. */
    s_saved_dac_l = rd(REG_DAC_L);
    s_saved_dac_r = rd(REG_DAC_R);
    s_saved_out2  = rd(REG_OUT2_L);
    s_saved_ctrl3 = rd(REG_DACCTRL3);

    printf("[RAWPWR] saved app state: dac=0x%02X/0x%02X out2=0x%02X "
           "ctrl3=0x%02X\n", s_saved_dac_l, s_saved_dac_r, s_saved_out2,
           s_saved_ctrl3);

    wr(REG_DAC_L, 0x00);
    wr(REG_DAC_R, 0x00);
    wr(REG_DACCTRL3, (uint8_t)(rd(REG_DACCTRL3) & ~0x04));   /* unmute */
    set_out2(OUT2_DEFAULT);
    vTaskDelay(pdMS_TO_TICKS(20));

    s_req_amp = 32767;      /* 0 dBFS — maximum RMS */
    s_amp = s_req_amp;
    s_freq_hz = RAW_FREQ_HZ;

    printf("[RAWPWR] ==== constant max-RMS output, AMY bypassed ====\n");
    printf("[RAWPWR] path: int16(0 dBFS) -> I2S -> DAC(0dB) -> OUT2 -> NS4150C "
           "-> %.0f ohm\n", (double)RAW_SPEAKER_OHM);
    printf("[RAWPWR] dacpower=0x%02X dacctrl3=0x%02X (0x3C/0x22 = DACs + all "
           "outputs on, unmuted)\n", rd(REG_DACPOWER), rd(REG_DACCTRL3));
    if (rd(REG_DACPOWER) != 0x3C) {
        printf("[RAWPWR] WARNING: DAC/outputs not fully powered — no signal "
               "can reach the amplifier\n");
    }
    printf("[RAWPWR] speaker amps forced ON — unplug headphones!\n");
    printf("[RAWPWR] amp_en read-back at start: %d (restore value %d)\n",
           gpio_get_level(PIN_AMP_EN), s_amp_restore);
    help_text();
    status_line("start:");

    xTaskCreate(raw_console_task, "raw_console", 4096, NULL, 2, NULL);
    xTaskCreate(raw_report_task, "raw_report", 3072, NULL, 1, NULL);
    vTaskDelete(NULL);
}

void raw_pwr_test_start(void)
{
    xTaskCreate(raw_setup_task, "raw_pwr", 4096, NULL, 2, NULL);
}
