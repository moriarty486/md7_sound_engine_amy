/*
 * uart_slave_c.c — UART Receiver for Sound Engine (Board C)
 *
 * Replaces the former I²C slave.  Board A now sends framed packets
 * over UART2 at 115200 baud using the same GPIOs (39=RX, 38=TX).
 *
 * Frame format: see md7_uart_frame.h.
 * Protocol: see md7_protocol.h (shared component).
 *   CMD_NOTE_ON        0x30  + note(1) + velocity(1)
 *   CMD_NOTE_OFF       0x31  + note(1) + velocity(1)
 *   CMD_SET_PARAM      0x33  + param_id(1) + value(1)
 *   CMD_ALL_NOTES_OFF  0x3A
 *   CMD_REQ_STATUS     0x37
 *   CMD_PING            0xFF
 */

#include <string.h>
#include <stdio.h>
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "midi_in.h"
#include "midi_out.h"
#include "midi_clock_esp.h"
#include "uart_slave_c.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include "esp_heap_caps.h"

/* Shared protocol — the one md7_protocol.h all three boards build */
#include "fw_version.h"
#include "md7_protocol.h"
#include "md7_uart_frame.h"

/* Board C pin definitions */
#include "../pin_config_c.h"

/* C→C++ bridge — forwards commands to the AMY synth engine */
#include "../amy_bridge.h"
#include "../usb_audio_host.h"
#include "../usb_headset_hid.h"
#include "../usb_update_mode.h"

/* ES8388 codec volume control */
#include "../es8388_driver.h"

/* SD card bridge — file listing and sample loading */
#include "../sd_card_bridge.h"
#include "esp_vfs_fat.h"   /* esp_vfs_fat_info — factory SD speed test */

_Static_assert(SD_LIST_MAX_ENTRIES == MD7_SD_LIST_PAGE,
               "Board C pages the SD list by the size the protocol states");

/* AMY engine API (trim setters, preset info) */
#include "../amy/amy.h"

/* SD load-info JSON — persist slot loads for automatic boot restore */
#include "../load_info.h"
#include "../mic_recorder.h"

static const char *TAG = "UART_SLAVE_C";

/* ── Forward declarations ───────────────────────────── */
static esp_err_t uart_slave_send_framed_response(uint8_t cmd,
                                                  const uint8_t *data,
                                                  uint8_t data_len);

/* ── Board C onboard buttons ──────────────────────────── */
static bool s_muted = false;  /* Phase 1.1: mute local notes */

/* ── Real VU feed — Board A enables this while the Free Play page is shown ── */
static bool s_vu_stream_enabled = false;
static int64_t s_vu_last_send_us = 0;
#define VU_SEND_PERIOD_US 20000     /* ~50 Hz */
/* The meter's 100% mark is digital full scale.  It used to be 5120 (-16
 * dBFS), calibrated when AMY's output was much quieter; after the bus
 * calibration went up, a SINGLE piano voice measures 8444 and a five-note
 * chord 14536 of 32767, so every note pegged the meter at 100 and it read
 * full all the time.  The sqrt curve keeps the low end readable. */
#define VU_PEAK_REF       32767.0f

/* ── Waveform feed — 128 trigger-aligned samples per 30 Hz tick ── */
static bool s_wave_stream_enabled = false;
static uint8_t s_wave_tx[128];

/* ── Frame buffer sizing ─────────────────────────────────── */
/* UART_FRAME_MAX_TOTAL from md7_uart_frame.h */

/* ── Track driver state ──────────────────────────────────── */
static bool s_initialised = false;

/* The Power In relay can keep the line busy without a break. The driver's
 * default leaves 8 bytes (0.2 ms) to empty the UART in time, too little
 * while the card is being written: take it at 32 bytes, 2 ms to spare, and
 * hold 90 ms for a receive task that is kept waiting. */
#define RX_BUFFER        4096
#define RX_THRESHOLD     32
static int64_t s_last_ping_rx_us = 0;
#define PING_TIMEOUT_US (2 * 1000 * 1000)  /* 2 seconds */

/* ── Helper: build & send a framed UART response ─────────── */
esp_err_t uart_slave_send_framed_response(uint8_t cmd,
                                                  const uint8_t *data,
                                                  uint8_t data_len)
{
    if (data_len > UART_FRAME_MAX_DATA) return ESP_ERR_INVALID_ARG;

    uint8_t frame[UART_FRAME_MAX_TOTAL];
    uint8_t pos = 0;
    uint8_t len = 1 + data_len;  /* CMD + DATA bytes */

    frame[pos++] = UART_FRAME_SYNC;
    frame[pos++] = len;
    frame[pos++] = cmd;

    uint8_t cs = len;  /* checksum accumulator */
    cs ^= cmd;

    for (uint8_t i = 0; i < data_len; i++) {
        frame[pos] = data[i];
        cs ^= data[i];
        pos++;
    }
    frame[pos++] = cs;

    /* Hex dump only for low-rate frames — building it costs ~133
     * snprintf() for every 30 Hz waveform frame otherwise. */
    if (cmd != CMD_PONG && cmd != CMD_BTN_EVENT && cmd != CMD_VU_LEVEL &&
        cmd != CMD_WAVE_DATA && cmd != CMD_MIDI_IN && cmd != CMD_RELAY_TO_A) {
        char hex_buf[256];
        size_t off = 0;
        for (uint8_t i = 0; i < pos && off < sizeof(hex_buf) - 4; i++) {
            off += snprintf(hex_buf + off, sizeof(hex_buf) - off,
                            "%02X ", frame[i]);
        }
        ESP_LOGD(TAG, "TX cmd=0x%02X frame[%d]: %s", cmd, (int)pos, hex_buf);
    }

    int sent = uart_write_bytes(UART_PORT, (const char *)frame, pos);
    if (sent != pos) {
        ESP_LOGE(TAG, "short write on response: %d/%d", sent, (int)pos);
        return ESP_FAIL;
    }
    return ESP_OK;
}

/* ── Fast VU helper: one-byte level frame (30 Hz while enabled) ─ */
static void uart_slave_send_vu_level(uint8_t level)
{
    uart_slave_send_framed_response(CMD_VU_LEVEL, &level, 1);
}

/* ── Forward the status response via UART TX ──────────────── */
static esp_err_t uart_slave_send_status_response(void)
{
    uint8_t usb_status;
    uint16_t usb_error;
    usb_audio_host_get_diagnostics(&usb_status, &usb_error);
    uint8_t data[5];
    data[0] = 0;  /* CPU load — AMY doesn't expose this easily */
    data[1] = 0;  /* no underrun */
    data[2] = usb_status;
    data[3] = (uint8_t)usb_error;
    data[4] = (uint8_t)(usb_error >> 8);
    return uart_slave_send_framed_response(CMD_REQ_STATUS, data, 5);
}

/* ── Forward the PONG response with status bytes ─────────── */
static esp_err_t uart_slave_send_pong(void)
{
    /* Piggyback CPU load and underrun status onto the PONG response */
    uint8_t usb_status;
    uint16_t usb_error;
    usb_audio_host_get_diagnostics(&usb_status, &usb_error);
    uint8_t data[34] = {0};
    data[0] = 0;  /* CPU load */
    data[1] = 0;  /* no underrun */
    data[2] = usb_status;
    data[3] = (uint8_t)usb_error;
    data[4] = (uint8_t)(usb_error >> 8);
    data[5] = amy_bridge_dj_playing_mask();
    for (uint8_t deck = 0; deck < 2; deck++) {
        uint32_t current = 0, total = 0;
        amy_bridge_dj_get_progress(deck, &current, &total, NULL);
        uint8_t offset = (uint8_t)(6 + deck * 8);
        data[offset + 0] = (uint8_t)current;
        data[offset + 1] = (uint8_t)(current >> 8);
        data[offset + 2] = (uint8_t)(current >> 16);
        data[offset + 3] = (uint8_t)(current >> 24);
        data[offset + 4] = (uint8_t)total;
        data[offset + 5] = (uint8_t)(total >> 8);
        data[offset + 6] = (uint8_t)(total >> 16);
        data[offset + 7] = (uint8_t)(total >> 24);
    }
    data[22] = usb_audio_host_mic_is_streaming() ? 1 : 0;
    data[23] = usb_audio_host_get_mic_level();
    data[24] = usb_headset_hid_get_status();
    data[25] = usb_headset_hid_get_report_count();
    data[26] = usb_headset_hid_get_last_mask();
    data[27] = usb_audio_host_get_volume();
    uint8_t mic_status;
    uint16_t mic_error;
    usb_audio_host_get_mic_diagnostics(&mic_status, &mic_error);
    data[28] = mic_status;
    data[29] = (uint8_t)mic_error;
    data[30] = (uint8_t)(mic_error >> 8);
    uint8_t mic_prev_status;
    uint16_t mic_prev_error;
    usb_audio_host_get_mic_prev_diagnostics(&mic_prev_status, &mic_prev_error);
    data[31] = mic_prev_status;
    data[32] = (uint8_t)mic_prev_error;
    data[33] = (uint8_t)(mic_prev_error >> 8);
    return uart_slave_send_framed_response(CMD_PONG, data, sizeof(data));
}

static esp_err_t uart_slave_send_dj_status(void)
{
    /* mask + per-deck (current, total) frames + per-deck sample rate: Board A
     * turns frames into the elapsed/total time readout with the rate. */
    uint8_t data[25] = { amy_bridge_dj_playing_mask() };
    for (uint8_t deck = 0; deck < 2; deck++) {
        uint32_t current = 0, total = 0, rate = 0;
        amy_bridge_dj_get_progress(deck, &current, &total, &rate);
        uint8_t offset = (uint8_t)(1 + deck * 8);
        data[offset + 0] = (uint8_t)current;
        data[offset + 1] = (uint8_t)(current >> 8);
        data[offset + 2] = (uint8_t)(current >> 16);
        data[offset + 3] = (uint8_t)(current >> 24);
        data[offset + 4] = (uint8_t)total;
        data[offset + 5] = (uint8_t)(total >> 8);
        data[offset + 6] = (uint8_t)(total >> 16);
        data[offset + 7] = (uint8_t)(total >> 24);
        uint8_t roff = (uint8_t)(17 + deck * 4);
        data[roff + 0] = (uint8_t)rate;
        data[roff + 1] = (uint8_t)(rate >> 8);
        data[roff + 2] = (uint8_t)(rate >> 16);
        data[roff + 3] = (uint8_t)(rate >> 24);
    }
    return uart_slave_send_framed_response(CMD_DJ_STATUS, data, sizeof(data));
}

static esp_err_t uart_slave_send_midi_status(void)
{
    midi_out_status_t st;
    midi_out_get_status(&st);
    uint8_t data[10] = {
        st.ble_enabled ? 1 : 0,
        st.usb_enabled ? 1 : 0,
        st.ble_advertising ? 1 : 0,
        st.ble_connected ? 1 : 0,
        st.usb_mounted ? 1 : 0,
        st.channel,
        (uint8_t)st.notes_sent,
        (uint8_t)(st.notes_sent >> 8),
        st.ble_stage,
        st.ble_error,
    };
    return uart_slave_send_framed_response(CMD_MIDI_STATUS, data, sizeof(data));
}

/* ── Beat pulse to Board A ────────────────────────────────── */
esp_err_t uart_slave_c_send_beat(uint8_t step, uint8_t total_steps)
{
    uint8_t data[2] = { step, total_steps };
    return uart_slave_send_framed_response(CMD_BEAT_PULSE, data, 2);
}

/* ── MIDI received from a host, to Board A ────────────────── */
esp_err_t uart_slave_c_send_midi_in(uint8_t source, const uint8_t *msg,
                                    uint8_t len)
{
    if (!msg || len == 0 || len > 3) return ESP_ERR_INVALID_ARG;
    uint8_t data[4] = { source };
    memcpy(&data[1], msg, len);
    return uart_slave_send_framed_response(CMD_MIDI_IN, data, (uint8_t)(1 + len));
}

esp_err_t uart_slave_c_send_clock_state(uint8_t state, uint16_t bpm)
{
    uint8_t data[3] = { state, (uint8_t)(bpm & 0xFF), (uint8_t)(bpm >> 8) };
    return uart_slave_send_framed_response(CMD_MIDI_CLOCK_STATE, data, sizeof(data));
}

/* ── Host SysEx tunnel and card sync, to Board A ──────────── */
esp_err_t uart_slave_c_send_host_req(const uint8_t *data, uint8_t len)
{
    return uart_slave_send_framed_response(CMD_HOST_REQ, data, len);
}

esp_err_t uart_slave_c_send_host_sync(uint8_t state)
{
    return uart_slave_send_framed_response(CMD_HOST_SYNC, &state, 1);
}

esp_err_t uart_slave_c_send_relay(const uint8_t *data, uint8_t len)
{
    return uart_slave_send_framed_response(CMD_RELAY_TO_A, data, len);
}

/* ── Headphone detect status to Board A ───────────────────── */
esp_err_t uart_slave_c_send_hp_status(uint8_t plugged)
{
    uint8_t data[1] = { plugged ? 1 : 0 };
    return uart_slave_send_framed_response(CMD_HP_STATUS, data, 1);
}

/* ── SD card-detect status to Board A ──────────────────────── */
esp_err_t uart_slave_c_send_sd_status(uint8_t mounted)
{
    uint8_t data[1] = { mounted ? 1 : 0 };
    return uart_slave_send_framed_response(CMD_SD_STATUS, data, 1);
}

esp_err_t uart_slave_c_send_usb_headset_report(const uint8_t *report,
                                                uint8_t report_len,
                                                uint8_t volume)
{
    if (!report || report_len == 0 || report_len > 64) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t data[66];
    data[0] = report_len;
    memcpy(&data[1], report, report_len);
    data[report_len + 1] = volume;
    return uart_slave_send_framed_response(CMD_USB_HEADSET_REPORT, data,
                                            report_len + 2);
}

/* ── Debug helpers ────────────────────────────────────────── */

static void print_rx_hex_dump(const uint8_t *buf, size_t len)
{
    if (len == 0) return;

    char hex_buf[256];
    size_t off = 0;
    size_t dump_len = (len > 64) ? 64 : len;

    for (size_t i = 0; i < dump_len && off < sizeof(hex_buf) - 4; i++) {
        off += snprintf(hex_buf + off, sizeof(hex_buf) - off,
                        "%02X ", buf[i]);
    }

    if (len > 64) {
        ESP_LOGI(TAG, "RX[%d] (first 64): %s...", (int)len, hex_buf);
    } else {
        ESP_LOGI(TAG, "RX[%d]: %s", (int)len, hex_buf);
    }
}

/* ── Key-bitmask diffing state (for CMD_KEYPRESS_BITS) ────── */
static uint16_t s_prev_key_mask = 0;
/* When the previous bitmask frame arrived.  Board A stops sending the mask in
 * modes that play notes one by one (Free Play, Looper, Sequencer, Turntable),
 * so the baseline goes stale; the first frame after a gap must therefore be
 * adopted, not diffed.  Otherwise every key that is down (or the Fn button
 * being released as the mode changes) looks like a fresh press and the engine
 * plays a note just because a mode was switched. */
static int64_t  s_key_mask_last_us = 0;
#define KEY_MASK_RESYNC_US 250000

/* MIDI note map for 12 piano keys (C4–B4) — must mirror piano_keyboard.c */
static const uint8_t s_key_note_map[12] = {
    60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70, 71
};

/* ── Factory diagnostics (CMD_DIAG_CODEC / CMD_DIAG_TONE) ─── */

#define DIAG_CODEC_REG_COUNT  4

typedef struct {
    uint16_t freq_hz;
    uint16_t duration_ms;
} diag_tone_req_t;

static volatile bool s_diag_tone_running = false;
static diag_tone_req_t s_diag_tone_req;

/* Tone task: schedules the beep on the local DAC, waits it out, then
 * reports the rendered peak back to Board A.  Runs off the RX task so a
 * 1–2 s test never stalls UART command processing. */
/* LDAC/RDAC digital volume (DACCONTROL4/5) — 0xC0 is the mute code the
 * volume helper uses. */
#define DIAG_TONE_LDAC_REG  0x1A
#define DIAG_TONE_RDAC_REG  0x1B
#define DIAG_TONE_MUTE      0xC0
#define DIAG_TONE_MIN_PEAK  200

/* Play one tone burst and return the rendered |sample| peak. */
static uint16_t diag_tone_play(const diag_tone_req_t *req)
{
    amy_bridge_diag_peak_reset();
    amy_bridge_diag_tone(req->freq_hz, req->duration_ms);

    /* Sample the render peak while the tone plays (an all-zero trace means
     * the note never started in AMY). */
    uint32_t waited = 0;
    for (int i = 0; i < 8 && (waited + 200) <= req->duration_ms; i++) {
        vTaskDelay(pdMS_TO_TICKS(200));
        waited += 200;
        ESP_LOGD(TAG, "DIAG tone t=%ums peak_so_far=%u", (unsigned)waited,
                 (unsigned)amy_bridge_diag_peak_peek());
    }
    if (req->duration_ms + 200 > waited) {
        vTaskDelay(pdMS_TO_TICKS(req->duration_ms + 200 - waited));
    }
    return amy_bridge_diag_peak_fetch();
}

/* Warn when a channel that must stay muted came back during the tone. */
static void diag_tone_check_muted(uint8_t reg)
{
    uint8_t value = 0;
    if (es8388_read_register(reg, &value) == ESP_OK &&
        value != DIAG_TONE_MUTE) {
        ESP_LOGW(TAG, "DIAG tone: DAC 0x%02X unmuted mid-tone (0x%02X)",
                 reg, value);
    }
}

/* Mute one DAC channel so the operator hears the other side on its own.
 * Returns the saved value (0xFF when it could not be read). */
static uint8_t diag_tone_mute_dac(uint8_t reg)
{
    uint8_t saved = 0;
    if (es8388_read_register(reg, &saved) != ESP_OK) saved = 0xFF;
    if (es8388_write_register(reg, DIAG_TONE_MUTE) != ESP_OK) return 0xFF;
    uint8_t verify = 0;   /* prove the mute is live while the tone plays */
    if (es8388_read_register(reg, &verify) == ESP_OK &&
        verify != DIAG_TONE_MUTE) {
        ESP_LOGW(TAG, "DIAG tone: DAC 0x%02X mute did not stick (0x%02X)",
                 reg, verify);
    }
    return saved;
}

static void diag_tone_unmute_dac(uint8_t reg, uint8_t saved)
{
    if (saved != 0xFF) es8388_write_register(reg, saved);
}

static void diag_tone_task(void *arg)
{
    (void)arg;
    diag_tone_req_t req = s_diag_tone_req;

    amy_bridge_diag_set_local_output(true);  /* speaker path, not USB */

    /* Play at a known level — a user-muted volume must not fail the test. */
    uint8_t spk_save = es8388_get_speaker_vol();
    uint8_t hp_save  = es8388_get_hp_vol();
    es8388_set_speaker_vol(80);
    es8388_set_hp_vol(80);

    /* Two attempts as a safety net for transient engine states (e.g. an AMY
     * block boundary swallowing the note-on).  Each attempt plays the tone on
     * the LEFT channel alone (right DAC muted) and then on the RIGHT channel
     * alone (left DAC muted), so the operator hears the two sides
     * individually. */
    uint16_t peak_l = 0, peak_r = 0;
    uint8_t attempts = 0;
    while (attempts < 2 && (peak_l <= DIAG_TONE_MIN_PEAK ||
                            peak_r <= DIAG_TONE_MIN_PEAK)) {
        attempts++;

        const uint8_t r_saved = diag_tone_mute_dac(DIAG_TONE_RDAC_REG);
        peak_l = diag_tone_play(&req);
        diag_tone_check_muted(DIAG_TONE_RDAC_REG);
        diag_tone_unmute_dac(DIAG_TONE_RDAC_REG, r_saved);
        ESP_LOGI(TAG, "DIAG tone LEFT  attempt %u → peak %u (R DAC muted)",
                 (unsigned)attempts, (unsigned)peak_l);

        const uint8_t l_saved = diag_tone_mute_dac(DIAG_TONE_LDAC_REG);
        peak_r = diag_tone_play(&req);
        diag_tone_check_muted(DIAG_TONE_LDAC_REG);
        diag_tone_unmute_dac(DIAG_TONE_LDAC_REG, l_saved);
        ESP_LOGI(TAG, "DIAG tone RIGHT attempt %u → peak %u (L DAC muted)",
                 (unsigned)attempts, (unsigned)peak_r);

        if ((peak_l > DIAG_TONE_MIN_PEAK && peak_r > DIAG_TONE_MIN_PEAK) ||
            attempts >= 2) {
            break;
        }
        ESP_LOGW(TAG, "DIAG tone silent — retrying once");
        vTaskDelay(pdMS_TO_TICKS(150));
    }

    es8388_set_speaker_vol(spk_save);
    es8388_set_hp_vol(hp_save);
    amy_bridge_diag_set_local_output(false);

    const uint16_t peak = (peak_l > peak_r) ? peak_l : peak_r;
    uint8_t data[9] = {
        (uint8_t)((peak_l > DIAG_TONE_MIN_PEAK && peak_r > DIAG_TONE_MIN_PEAK)
                  ? 1 : 0),
        (uint8_t)(peak >> 8),
        (uint8_t)(peak & 0xFF),
        (uint8_t)(usb_audio_host_is_streaming() ? 1 : 0),
        attempts,
        (uint8_t)(peak_l >> 8), (uint8_t)(peak_l & 0xFF),
        (uint8_t)(peak_r >> 8), (uint8_t)(peak_r & 0xFF)
    };
    ESP_LOGI(TAG, "DIAG tone %u Hz %u ms → L %u R %u (%u attempt%s)",
             (unsigned)req.freq_hz, (unsigned)req.duration_ms,
             (unsigned)peak_l, (unsigned)peak_r,
             (unsigned)attempts, attempts == 1 ? "" : "s");
    uart_slave_send_framed_response(CMD_DIAG_TONE, data, sizeof(data));
    s_diag_tone_running = false;
    vTaskDelete(NULL);
}

/* ── Factory SD speed test (CMD_DIAG_SD) ─────────────────────────────
 * Writes a pattern file through a sector-aligned internal DMA bounce buffer,
 * reads it back verifying the content, reports both throughputs and removes
 * the file again.  ESP32-S3 SDMMC cannot DMA from PSRAM and silently falls
 * back to 512-byte single-sector transfers there, so the test uses the same
 * direct VFS + internal DMA path as the audio SD reader. */

#define DIAG_SD_PATH          "/sdcard/diag_sd.tmp"
#define DIAG_SD_CHUNK         8192
#define DIAG_SD_FALLBACK_CHUNK 4096
#define DIAG_SD_DEFAULT_KB    1024

static volatile bool s_diag_sd_running = false;
static uint16_t s_diag_sd_req_kb = DIAG_SD_DEFAULT_KB;

static uint8_t diag_sd_pattern(size_t i)
{
    return (uint8_t)(i * 31u + (i >> 8) + 0x5Au);
}

/* One pattern-file write pass; returns false on any I/O error.  The chunk
 * content is keyed by absolute offset so the later read-back can verify it.
 * *out_us is set only on success. */
static bool diag_sd_write_pass(uint8_t *buf, size_t chunk,
                               uint32_t total_bytes, uint32_t *out_us)
{
    const int fd = open(DIAG_SD_PATH, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (fd < 0) return false;
    const int64_t t0 = esp_timer_get_time();
    uint32_t written = 0;
    bool failed = false;
    while (written < total_bytes) {
        size_t want = total_bytes - written;
        if (want > chunk) want = chunk;
        for (size_t i = 0; i < want; i++) {
            buf[i] = diag_sd_pattern(written + i);
        }
        size_t off = 0;
        while (off < want) {
            const ssize_t n = write(fd, buf + off, want - off);
            if (n > 0) {
                off += (size_t)n;
            } else if (n < 0 && errno == EINTR) {
                continue;
            } else {
                failed = true;
                break;
            }
        }
        if (failed) break;
        written += (uint32_t)want;
    }
    if (close(fd) != 0) failed = true;      /* flushes to the card */
    if (failed) return false;
    if (out_us) *out_us = (uint32_t)(esp_timer_get_time() - t0);
    return true;
}

static void diag_sd_task(void *arg)
{
    (void)arg;

    /* A card can be inserted after boot — retry the mount on demand. */
    if (!sd_card_is_mounted()) {
        ESP_LOGI(TAG, "DIAG sd: retrying mount");
        sd_card_init();
    }
    uint8_t mounted = sd_card_is_mounted() ? 1 : 0;
    uint8_t ok = 0;
    uint8_t verified = 0;
    uint16_t wr_kbps = 0, rd_kbps = 0;
    uint32_t size_kb = s_diag_sd_req_kb;
    uint32_t free_mb = 0;

    uint64_t total = 0, free_bytes = 0;
    if (mounted && esp_vfs_fat_info("/sdcard", &total, &free_bytes) == ESP_OK) {
        free_mb = (uint32_t)(free_bytes / (1024 * 1024));
    }

    uint8_t *buf = (uint8_t *)heap_caps_aligned_alloc(
        512, DIAG_SD_CHUNK, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    size_t chunk = DIAG_SD_CHUNK;
    if (!buf) {
        buf = (uint8_t *)heap_caps_aligned_alloc(
            512, DIAG_SD_FALLBACK_CHUNK, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
        chunk = DIAG_SD_FALLBACK_CHUNK;
    }
    if (!mounted) {
        ESP_LOGE(TAG, "DIAG sd: no card mounted");
    } else if (!buf) {
        ESP_LOGE(TAG, "DIAG sd: internal DMA buffer allocation failed");
    } else {
        const uint32_t total_bytes = size_kb * 1024u;

        /* ── write ──
         * The first write after a mount / file delete can pay one-off FAT
         * allocation costs, so up to three measured passes run and the best
         * one is reported; a healthy card stops after the first pass.  The
         * last pass keeps the file for the read-back. */
        uint32_t best_kbps = 0;
        int passes = 0;
        for (int attempt = 0; attempt < 3 && best_kbps < 400; attempt++) {
            if (attempt > 0) remove(DIAG_SD_PATH);
            uint32_t us = 0;
            if (!diag_sd_write_pass(buf, chunk, total_bytes, &us) || us == 0) break;
            const uint32_t kbps = (uint32_t)((uint64_t)total_bytes *
                                             1000000u / us / 1024u);
            if (kbps > best_kbps) best_kbps = kbps;
            passes++;
        }
        if (passes > 0) {
            wr_kbps = (best_kbps > 0xFFFFu) ? 0xFFFFu : (uint16_t)best_kbps;
            ok |= 0x01;
            ESP_LOGI(TAG, "DIAG sd write: %u KB best %u KB/s (%d pass%s)",
                     (unsigned)size_kb, (unsigned)wr_kbps, passes,
                     passes == 1 ? "" : "es");
        } else {
            ESP_LOGE(TAG, "DIAG sd: cannot create %s", DIAG_SD_PATH);
        }

        /* ── read back + verify ── */
        const int fd = open(DIAG_SD_PATH, O_RDONLY);
        if (fd >= 0) {
            const int64_t t0 = esp_timer_get_time();
            uint32_t read_bytes = 0;
            bool mismatch = false;
            bool io_error = false;
            while (read_bytes < total_bytes) {
                size_t want = total_bytes - read_bytes;
                if (want > chunk) want = chunk;
                size_t got = 0;
                while (got < want) {
                    const ssize_t n = read(fd, buf + got, want - got);
                    if (n > 0) {
                        got += (size_t)n;
                    } else if (n < 0 && errno == EINTR) {
                        continue;
                    } else {
                        if (n < 0) io_error = true;
                        break;
                    }
                }
                if (!mismatch) {
                    for (size_t i = 0; i < got; i++) {
                        if (buf[i] != diag_sd_pattern(read_bytes + i)) {
                            mismatch = true;
                            break;
                        }
                    }
                }
                read_bytes += (uint32_t)got;
                if (got < want) break;
            }
            close(fd);
            const uint32_t us = (uint32_t)(esp_timer_get_time() - t0);
            if (us > 0 && read_bytes > 0) {
                uint32_t kbps = (uint32_t)((uint64_t)read_bytes * 1000000u /
                                           us / 1024u);
                rd_kbps = (kbps > 0xFFFFu) ? 0xFFFFu : (uint16_t)kbps;
                ok |= 0x02;
            }
            verified = (!mismatch && !io_error &&
                        read_bytes == total_bytes) ? 1 : 0;
            ESP_LOGI(TAG, "DIAG sd read: %u KB in %u ms → %u KB/s verified=%u",
                     (unsigned)(read_bytes / 1024), (unsigned)(us / 1000),
                     (unsigned)rd_kbps, (unsigned)verified);
        } else {
            ESP_LOGE(TAG, "DIAG sd: cannot reopen %s", DIAG_SD_PATH);
        }

        if (remove(DIAG_SD_PATH) != 0) {
            ESP_LOGW(TAG, "DIAG sd: could not delete %s", DIAG_SD_PATH);
        }
        heap_caps_free(buf);
    }

    uint16_t free_mb16 = (free_mb > 0xFFFFu) ? 0xFFFFu : (uint16_t)free_mb;
    uint8_t data[11] = {
        mounted,
        ok,
        (uint8_t)(wr_kbps >> 8), (uint8_t)(wr_kbps & 0xFF),
        (uint8_t)(rd_kbps >> 8), (uint8_t)(rd_kbps & 0xFF),
        (uint8_t)(size_kb >> 8), (uint8_t)(size_kb & 0xFF),
        verified,
        (uint8_t)(free_mb16 >> 8), (uint8_t)(free_mb16 & 0xFF)
    };
    ESP_LOGI(TAG, "DIAG sd mounted=%u ok=0x%X wr=%u KB/s rd=%u KB/s "
                  "size=%u KB verified=%u free=%u MB",
             mounted, ok, wr_kbps, rd_kbps, size_kb, verified, free_mb);
    uart_slave_send_framed_response(CMD_DIAG_SD, data, sizeof(data));
    s_diag_sd_running = false;
    vTaskDelete(NULL);
}

/* ── Command dispatch ─────────────────────────────────────── */

static void handle_command(const uint8_t *buf, int len)
{
    if (len < 1 || buf[0] == 0x00) {
        return;  /* no command */
    }

    uint8_t cmd = buf[0];

    switch (cmd) {
    case CMD_NOTE_ON:
        if (len >= 3) {
            ESP_LOGD(TAG, "DISPATCH: NOTE_ON  note=%d  velocity=%d",
                     buf[1], buf[2]);
            amy_bridge_note_on(buf[1], buf[2]);
        }
        break;

    case CMD_NOTE_OFF:
        if (len >= 3) {
            ESP_LOGD(TAG, "DISPATCH: NOTE_OFF  note=%d  velocity=%d",
                     buf[1], buf[2]);
            amy_bridge_note_off(buf[1]);
        }
        break;

    case CMD_SET_PARAM:
        if (len >= 3) {
            ESP_LOGD(TAG, "DISPATCH: SET_PARAM  id=%d  value=%d",
                     buf[1], buf[2]);
            /* Master volume: PARAM_VOLUME (0x00) → amy_bridge */
            if (buf[1] == PARAM_VOLUME) amy_bridge_set_volume(buf[2]);
            /* AUX3 settings menu: vibrato + ADSR */
            else if (buf[1] == PARAM_VIBRATO) amy_bridge_set_vibrato(buf[2]);
            else if (buf[1] >= PARAM_ADSR_ATTACK && buf[1] <= PARAM_ADSR_RELEASE)
                amy_bridge_set_adsr(buf[1], buf[2]);
            /* Filter section: FILT / RES / ENV / KBD / TYPE / MOD */
            else if (buf[1] == PARAM_FILTER_CUTOFF) amy_bridge_set_filter_cutoff(buf[2]);
            else if (buf[1] == PARAM_FILTER_RES)    amy_bridge_set_filter_res(buf[2]);
            else if (buf[1] == PARAM_FILTER_ENV)    amy_bridge_set_filter_env(buf[2]);
            else if (buf[1] == PARAM_FILTER_KBD)    amy_bridge_set_filter_kbd(buf[2]);
            else if (buf[1] == PARAM_FILTER_TYPE)   amy_bridge_set_filter_type(buf[2]);
            else if (buf[1] == PARAM_FILTER_MOD)    amy_bridge_set_filter_mod(buf[2]);
            /* A MIDI host's CC7 / CC11 / CC10 (Free Play) */
            else if (buf[1] >= PARAM_PART_VOLUME && buf[1] <= PARAM_PART_PAN)
                amy_bridge_set_part(buf[1], buf[2]);
        }
        break;

    case CMD_ALL_NOTES_OFF:
        ESP_LOGD(TAG, "DISPATCH: ALL_NOTES_OFF");
        amy_bridge_all_notes_off();
        midi_out_all_notes_off();   /* host must not keep hanging notes */
        break;

    case CMD_SET_SUSTAIN:
        if (len >= 2) {
            bool on = (buf[1] != 0);
            amy_bridge_set_sustain(on);
            ESP_LOGI(TAG, "DISPATCH: SUSTAIN %s", on ? "ON" : "OFF");
        }
        break;

    case CMD_SET_SOUND_FX:
        if (len >= 3) {
            uint16_t fx_id = (uint16_t)buf[1] | ((uint16_t)buf[2] << 8);
            ESP_LOGD(TAG, "SET_SOUND_FX id=%d", fx_id);
            amy_bridge_set_sound_fx(fx_id);
        }
        break;

    case CMD_SAMPLER_MODE:
        /* [enabled(1)] [bank(1), 0xFF = last loaded SD WAV]
         * [keytrack(1), optional — 1 = keys transpose from C4 (freeplay)] */
        if (len >= 2) {
            uint8_t bank = (len >= 3) ? buf[2] : 0xFF;
            bool keytrack = (len >= 4) && (buf[3] != 0);
            ESP_LOGI(TAG, "DISPATCH: SAMPLER_MODE on=%d bank=%u keytrack=%d",
                     buf[1], bank, (int)keytrack);
            amy_bridge_set_sampler_mode(buf[1] != 0, bank, keytrack);
        }
        break;

    case CMD_SAMPLER_KIT:
        /* 39 bytes: 13×{slot_lo, slot_hi, bank} for keys C4..C-HIGH.
         * slot 0xFFFF = no slot, bank 0xFF = default bank. */
        if (len >= 40) {
            uint16_t slots[13];
            uint8_t banks[13];
            for (int i = 0; i < 13; i++) {
                slots[i] = (uint16_t)(buf[1 + i * 3] | (buf[2 + i * 3] << 8));
                banks[i] = buf[3 + i * 3];
            }
            ESP_LOGI(TAG, "DISPATCH: SAMPLER_KIT");
            amy_bridge_set_sampler_kit(slots, banks);
        }
        break;

    case CMD_USB_UPDATE_MODE:
        /* Settings → Firmware on Board A: park the OTG role so the Data
         * port's serial console (the updater's port) appears. */
        if (len >= 2) {
            ESP_LOGW(TAG, "USB_UPDATE_MODE enabled=%d", buf[1] != 0);
            usb_update_mode_set(buf[1] != 0);
        }
        break;

    case CMD_SET_USB_AUDIO:
        if (len >= 2) {
            esp_err_t ret = usb_audio_host_set_enabled(buf[1] != 0);
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "SET_USB_AUDIO failed: %s", esp_err_to_name(ret));
            }
        }
        break;

    case CMD_SET_OCTAVE:
        if (len >= 2) {
            int8_t oct = (int8_t)buf[1];
            amy_bridge_set_octave(oct);
            ESP_LOGD(TAG, "DISPATCH: SET_OCTAVE  octave=%d", oct);
        }
        break;

    case CMD_KEYPRESS_BITS:
        if (len >= 3) {
            uint16_t mask = (uint16_t)buf[1] | ((uint16_t)buf[2] << 8);
            int64_t now_us = esp_timer_get_time();
            if (now_us - s_key_mask_last_us > KEY_MASK_RESYNC_US) {
                /* Fresh stream (mode switch): take the current keys as the
                 * baseline and play nothing. */
                s_prev_key_mask = mask;
                s_key_mask_last_us = now_us;
                break;
            }
            s_key_mask_last_us = now_us;
            uint16_t changed = mask ^ s_prev_key_mask;

            if (changed != 0) {
                  ESP_LOGD(TAG, "KEY mask=0x%03X prev=0x%03X changed=0x%03X",
                        mask, s_prev_key_mask, changed);
                for (int i = 0; i < 12; i++) {
                    uint16_t bit = (1U << i);
                    if (changed & bit) {
                        if (mask & bit) {
                            /* Key pressed */
                            ESP_LOGD(TAG, "NoteOn i=%d note=%d mask=0x%03X",
                                     i, s_key_note_map[i], mask);
                            amy_bridge_note_on(s_key_note_map[i], 100);
                        } else {
                            /* Key released */
                            ESP_LOGD(TAG, "NoteOff i=%d note=%d",
                                     i, s_key_note_map[i]);
                            amy_bridge_note_off(s_key_note_map[i]);
                        }
                    }
                }
                s_prev_key_mask = mask;
            }
        }
        break;

    case CMD_REQ_STATUS: {
        ESP_LOGD(TAG, "DISPATCH: REQ_STATUS — sending response");
        uart_slave_send_status_response();
        break;
    }

    case CMD_PING:
        s_last_ping_rx_us = esp_timer_get_time();
        uart_slave_send_pong();
        break;

    case CMD_SET_MUTE:
        if (len >= 2) {
            s_muted = (buf[1] != 0);
            ESP_LOGI(TAG, "MUTE: %s", s_muted ? "ON" : "OFF");
        }
        break;

    case CMD_SET_SPEAKER_VOL:
        if (len >= 2) {
            ESP_LOGI(TAG, "DISPATCH: SET_SPEAKER_VOL  pct=%d", buf[1]);
            es8388_set_speaker_vol(buf[1]);
        }
        break;

    case CMD_SET_HP_VOL:
        if (len >= 2) {
            ESP_LOGI(TAG, "DISPATCH: SET_HP_VOL  pct=%d", buf[1]);
            es8388_set_hp_vol(buf[1]);
        }
        break;

    case CMD_SET_DUAL_OUT:
        if (len >= 2) {
            ESP_LOGI(TAG, "DISPATCH: SET_DUAL_OUT enabled=%d", buf[1]);
            es8388_set_dual_out(buf[1] != 0);
        }
        break;

    case CMD_SET_USB_VOL:
        if (len >= 2) {
            esp_err_t ret = usb_audio_host_set_volume(buf[1]);
            if (ret != ESP_OK) {
                ESP_LOGW(TAG, "SET_USB_VOL failed: %s", esp_err_to_name(ret));
            }
        }
        break;

    case CMD_SET_SOURCE_GAIN:
        if (len >= 4) {
            uint16_t gain_q15 = (uint16_t)(((uint16_t)buf[2] << 8) | buf[3]);
            amy_bridge_set_source_gain(buf[1], gain_q15);
        }
        break;

    case CMD_SET_MIC_VOL:
        if (len >= 2) {
            ESP_LOGI(TAG, "DISPATCH: SET_MIC_VOL  pct=%d", buf[1]);
            usb_audio_host_set_mic_volume(buf[1]);
        }
        break;

    /* Debug: create testdir + two small test WAVs on the SD card */
    case CMD_SD_MAKE_TEST:
        ESP_LOGI(TAG, "DISPATCH: SD_MAKE_TEST");
        sd_card_make_test_files();
        break;

    /* ── SD Card File Operations ────────────────── */
    case CMD_SD_LIST: {
        /* Optional payload: [path_len(1)][path(N)][start(2, LE)] — relative
         * directory (empty = card root) and the entry to list from.  Absent
         * payload = root from entry 0 (legacy callers). */
        char path[96] = {0};
        int start = 0;
        if (len >= 2) {
            uint8_t pl = buf[1];
            if (pl > 0 && (int)(2 + pl) <= len && pl < (int)sizeof(path)) {
                memcpy(path, &buf[2], pl);
                path[pl] = '\0';
            }
            if ((int)(2 + pl + 2) <= len) {
                start = buf[2 + pl] | (buf[3 + pl] << 8);
            }
        }
        ESP_LOGI(TAG, "DISPATCH: SD_LIST — scanning /sdcard/%s from %d",
                 path, start);
        /* Heap-allocate — the array is ~2.3 KB, too large for
         * the RX task stack even at 12 KiB alongside File I/O. */
        sd_file_entry_t *entries = malloc(sizeof(sd_file_entry_t)
                                           * SD_LIST_MAX_ENTRIES);
        int count = 0;
        int total = 0;
        esp_err_t ret = ESP_ERR_NO_MEM;
        if (entries) {
            ret = sd_card_list_dir(path, start, entries, SD_LIST_MAX_ENTRIES,
                                   &count, &total);
        } else {
            ESP_LOGE(TAG, "SD_LIST: out of memory for file list");
        }

        /* Send response header: [count(1)][total(2, LE)].  Older Board A
         * firmware reads only the count, and so sees the first page. */
        if (total > 0xFFFF) total = 0xFFFF;
        uint8_t hdr[3] = { (uint8_t)count, (uint8_t)(total & 0xFF),
                           (uint8_t)(total >> 8) };
        uart_slave_send_framed_response(CMD_SD_LIST_RESP, hdr, sizeof(hdr));

        /* Send each file entry as a separate framed response */
        if (entries) {
            for (int i = 0; i < count; i++) {
                uint8_t entry_data[2 + SD_MAX_FILENAME];
                uint8_t flags = 0;
                if (entries[i].is_wav)  flags |= 0x01;
                if (entries[i].is_sf2)  flags |= 0x02;
                if (entries[i].is_dir)  flags |= 0x04;
                if (entries[i].is_mp3)  flags |= 0x08;
                entry_data[0] = flags;
                uint8_t name_len = (uint8_t)strlen(entries[i].name);
                if (name_len > SD_MAX_FILENAME - 1) name_len = SD_MAX_FILENAME - 1;
                entry_data[1] = name_len;
                memcpy(&entry_data[2], entries[i].name, name_len);
                uart_slave_send_framed_response(CMD_SD_LIST_RESP,
                                                 entry_data, 2 + name_len);
            }
            free(entries);
        }

        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "SD_LIST completed with errors");
        }
        break;
    }

    case CMD_SD_LOAD: {
        /* Payload: [bank(1)] [preset_idx(1)] [filename_len(1)] [filename(N)] */
        if (len < 4) break;
        uint8_t bank = buf[1];
        uint8_t preset_idx = buf[2];
        uint8_t fname_len = buf[3];
        if ((int)(4 + fname_len) > len) break;

        char fname[SD_MAX_FILENAME];
        size_t copy_len = (fname_len < SD_MAX_FILENAME - 1)
                          ? fname_len : SD_MAX_FILENAME - 1;
        memcpy(fname, &buf[4], copy_len);
        fname[copy_len] = '\0';

        ESP_LOGI(TAG, "DISPATCH: SD_LOAD bank=%d preset=%d file=%s",
                 bank, preset_idx, fname);

        esp_err_t load_ret;
        size_t flen = strlen(fname);
        if (flen >= 4 && strcasecmp(fname + flen - 4, ".wav") == 0) {
            /* Bank loads are playback resources only — slot FILE RECORDS
             * are set separately via CMD_SLOT_SET (Board A bookkeeping). */
            load_ret = sd_card_load_wav(fname, bank);
        } else if (flen >= 4 && strcasecmp(fname + flen - 4, ".sf2") == 0) {
            load_ret = sd_card_load_sf2(fname, bank, preset_idx);
        } else {
            ESP_LOGE(TAG, "SD_LOAD: unsupported file type: %s", fname);
            load_ret = ESP_ERR_NOT_SUPPORTED;
        }

        /* Send response: [bank][result][preset_cnt][name_len][name] */
        uint8_t resp[4 + SD_MAX_FILENAME];
        resp[0] = bank;
        resp[1] = (load_ret == ESP_OK) ? 0x00 : 0x01;
        resp[2] = sd_card_get_preset_count();
        const char *loaded = sd_card_get_loaded_name(bank);
        uint8_t nl = (uint8_t)strlen(loaded);
        if (nl > SD_MAX_FILENAME - 1) nl = SD_MAX_FILENAME - 1;
        if (nl > UART_FRAME_MAX_DATA - 4) nl = UART_FRAME_MAX_DATA - 4;
        resp[3] = nl;
        memcpy(&resp[4], loaded, nl);
        printf("[SD_RESP] Sending SD_LOAD_RESP bank=%d name=\"%s\" nl=%d payload=%d\n",
               bank, loaded, nl, 4 + nl);
        uart_slave_send_framed_response(CMD_SD_LOAD_RESP, resp, 4 + nl);
        break;
    }

    case CMD_SD_UNLOAD: {
        /* Payload: [bank(1)] — drop the bank's file-backed preset
         * (closes the stream handle, frees its PSRAM buffers).  Slot file
         * records are NOT touched — banks and slots are independent. */
        if (len < 2) break;
        ESP_LOGI(TAG, "DISPATCH: SD_UNLOAD bank=%d", buf[1]);
        sd_card_unload_wav(buf[1]);
        break;
    }

    case CMD_SLOT_SET: {
        /* Payload: [slot(2)][fname_len(1)][fname(N)] — set a slot's WAV
         * file record.  Probes the header only; NO bank is opened. */
        if (len < 4) break;
        uint16_t slot = (uint16_t)(buf[1] | (buf[2] << 8));
        uint8_t fname_len = buf[3];
        if ((int)(4 + fname_len) > len) break;
        char fname[SD_MAX_FILENAME];
        size_t copy_len = (fname_len < SD_MAX_FILENAME - 1)
                              ? fname_len : SD_MAX_FILENAME - 1;
        memcpy(fname, &buf[4], copy_len);
        fname[copy_len] = '\0';
        uint32_t rate = 0, frames = 0;
        uint8_t ch = 0;
        esp_err_t e = load_info_ready()
                          ? sd_card_probe_wav(fname, &rate, &ch, &frames)
                          : ESP_ERR_INVALID_STATE;
        bool ok = false;
        if (e == ESP_OK) {
            ok = load_info_set_slot_file(slot, fname, rate, ch, frames);
        }
        ESP_LOGI(TAG, "SLOT_SET %u <- %s (%s)", (unsigned)slot, fname,
                 ok ? "ok" : (e == ESP_OK ? "bad slot" : esp_err_to_name(e)));
        uint8_t resp[3] = { (uint8_t)(slot & 0xFF), (uint8_t)(slot >> 8),
                            ok ? 1 : 0 };
        uart_slave_send_framed_response(CMD_SLOT_SET_RESP, resp, 3);
        break;
    }

    case CMD_SLOT_LIST_REQ: {
        /* No payload — reply with one CMD_SLOT_LIST_RESP frame per
         * populated slot: total(1)+idx(1)+slot(2)+name_len(1)+name(N).
         * Board A uses this to sync its slot-name cache (load_info.json
         * is the single source of truth for slot file names). */
        if (!load_info_ready()) {
            /* Boot race: A asked before the SD manifest was parsed.
             * Stay SILENT (A retries) — replying "0 records" here would
             * make A believe the slots are empty. */
            ESP_LOGW(TAG, "SLOT_LIST before load_info restore — ignored");
            break;
        }
        uint16_t slots[LI_SLOT_COUNT];
        int total = load_info_list_slots(slots, LI_SLOT_COUNT);
        if (total == 0) {
            uint8_t empty[5] = { 0, 0, 0xFF, 0xFF, 0 };
            uart_slave_send_framed_response(CMD_SLOT_LIST_RESP, empty, 5);
            ESP_LOGI(TAG, "SLOT_LIST -> 0 record(s)");
            break;
        }
        char fname[SD_MAX_FILENAME];
        for (int i = 0; i < total; i++) {
            if (!load_info_get_file(slots[i], fname, sizeof(fname))) continue;
            size_t nlen = strlen(fname);
            if (nlen > 20) nlen = 20;      /* Board A's cache is 20 chars */
            uint8_t resp[5 + 20];
            resp[0] = (uint8_t)total;
            resp[1] = (uint8_t)i;
            resp[2] = (uint8_t)(slots[i] & 0xFF);
            resp[3] = (uint8_t)(slots[i] >> 8);
            resp[4] = (uint8_t)nlen;
            memcpy(&resp[5], fname, nlen);
            uart_slave_send_framed_response(CMD_SLOT_LIST_RESP, resp,
                                            (uint8_t)(5 + nlen));
            if ((i & 3) == 3) vTaskDelay(1);   /* keep the RX loop alive */
        }
        ESP_LOGI(TAG, "SLOT_LIST -> %d record(s)", total);
        break;
    }

    case CMD_SLOT_BANK_LOAD: {
        /* Payload: [slot(2)][bank(1)] — open the slot's file record into
         * a WAV bank.  The file name comes from load_info.json (the full
         * name — Board A only knows a 20-char display version). */
        if (len < 4) break;
        uint16_t slot = (uint16_t)(buf[1] | (buf[2] << 8));
        uint8_t bank = buf[3];
        bool ok = false;
        char fname[SD_MAX_FILENAME];
        if (load_info_ready() && bank < SD_WAV_BANKS &&
            load_info_get_file(slot, fname, sizeof(fname))) {
            ok = (sd_card_load_wav(fname, bank) == ESP_OK);
        }
        ESP_LOGI(TAG, "SLOT_BANK_LOAD slot %u -> bank %u (%s)",
                 (unsigned)slot, (unsigned)bank, ok ? "ok" : "failed");
        uint8_t resp[4] = { (uint8_t)(slot & 0xFF), (uint8_t)(slot >> 8),
                            bank, ok ? 1 : 0 };
        uart_slave_send_framed_response(CMD_SLOT_BANK_LOAD_RESP, resp, 4);
        break;
    }

    case CMD_KIT_GET: {
        /* No payload — reply with the whole key→slot kit from the SD
         * manifest: ok(1) + 13×slot(2).  ok=0 = restore not finished,
         * Board A treats it as "not received" and retries. */
        uint8_t resp[1 + LI_KIT_KEYS * 2];
        uint16_t kit[LI_KIT_KEYS];
        load_info_get_kit(kit);
        resp[0] = load_info_ready() ? 1 : 0;
        for (int i = 0; i < LI_KIT_KEYS; i++) {
            resp[1 + i * 2] = (uint8_t)(kit[i] & 0xFF);
            resp[2 + i * 2] = (uint8_t)(kit[i] >> 8);
        }
        uart_slave_send_framed_response(CMD_KIT_GET_RESP, resp, sizeof(resp));
        ESP_LOGI(TAG, "KIT_GET -> ok=%u", (unsigned)resp[0]);
        break;
    }

    case CMD_KIT_SET: {
        /* Payload: 13×slot(2) — persist the key→slot kit into the SD
         * manifest (load_info.json). */
        if (len < 1 + LI_KIT_KEYS * 2) break;
        uint16_t kit[LI_KIT_KEYS];
        for (int i = 0; i < LI_KIT_KEYS; i++) {
            kit[i] = (uint16_t)(buf[1 + i * 2] | (buf[2 + i * 2] << 8));
        }
        bool ok = load_info_set_kit(kit);
        ESP_LOGI(TAG, "KIT_SET -> %s", ok ? "saved" : "failed");
        uint8_t resp[1] = { ok ? 1 : 0 };
        uart_slave_send_framed_response(CMD_KIT_SET_RESP, resp, 1);
        break;
    }

    case CMD_MIC_REC: {
        /* USB mic take recorder: action(1) — 1=start, 0=stop, 2=status,
         * 3=clear result, 4=cancel+delete.  Always answers with the full
         * status snapshot. */
        if (len < 2) break;
        uint8_t action = buf[1];
        if (action == 1) {
            mic_recorder_start();
        } else if (action == 0) {
            mic_recorder_stop();
        } else if (action == 3) {
            mic_recorder_clear_result();
        } else if (action == 4) {
            mic_recorder_cancel();
        }
        uint8_t state = 0, level = 0, peak = 0;
        uint16_t secs = 0;
        char nm[MIC_NAME_MAX] = {0};
        mic_recorder_get_state(&state, &level, &peak, &secs, nm, sizeof(nm));
        size_t nlen = strlen(nm);
        if (nlen > 31) nlen = 31;
        uint8_t resp[6 + 32];
        resp[0] = state;
        resp[1] = level;
        resp[2] = peak;
        resp[3] = (uint8_t)(secs & 0xFF);
        resp[4] = (uint8_t)(secs >> 8);
        resp[5] = (uint8_t)nlen;
        memcpy(&resp[6], nm, nlen);
        uart_slave_send_framed_response(CMD_MIC_RESP, resp,
                                        (uint8_t)(6 + nlen));
        break;
    }

    case CMD_SLOT_INFO: {
        /* Payload: [slot_lo][slot_hi] — query one slot's WAV info.
         * Response: slot(2)+ok(1)+rate_hz(4)+ch(1)+frames(4)+dur_ms(4)
         *           +trim_start(4)+trim_end(4)+semi(1)+cents(1) LE. */
        if (len < 3) break;
        uint16_t slot = (uint16_t)(buf[1] | (buf[2] << 8));
        uint8_t resp[26] = {0};
        resp[0] = (uint8_t)(slot & 0xFF);
        resp[1] = (uint8_t)(slot >> 8);
        uint32_t rate = 0, frames = 0, ts = 0, te = 0;
        uint8_t ch = 0;
        bool ok = false;
        /* Slot FILE RECORDS are the source of truth (WAV banks are
         * independent playback resources). */
        uint32_t lrate = 0, lframes = 0, ldur = 0;
        uint8_t lch = 0;
        if (load_info_get_format(slot, &lrate, &lch, &lframes, &ldur) &&
            lrate > 0 && lframes > 0) {
            rate = lrate;
            ch = lch;
            frames = lframes;
            ok = true;
        }
        load_info_get_trim(slot, &ts, &te);
        resp[2] = ok ? 1 : 0;
        uint32_t dur_ms = rate ? (uint32_t)(((uint64_t)frames * 1000ULL) / rate) : 0;
        resp[3]  = (uint8_t)(rate & 0xFF);
        resp[4]  = (uint8_t)((rate >> 8) & 0xFF);
        resp[5]  = (uint8_t)((rate >> 16) & 0xFF);
        resp[6]  = (uint8_t)((rate >> 24) & 0xFF);
        resp[7]  = ch;
        resp[8]  = (uint8_t)(frames & 0xFF);
        resp[9]  = (uint8_t)((frames >> 8) & 0xFF);
        resp[10] = (uint8_t)((frames >> 16) & 0xFF);
        resp[11] = (uint8_t)((frames >> 24) & 0xFF);
        resp[12] = (uint8_t)(dur_ms & 0xFF);
        resp[13] = (uint8_t)((dur_ms >> 8) & 0xFF);
        resp[14] = (uint8_t)((dur_ms >> 16) & 0xFF);
        resp[15] = (uint8_t)((dur_ms >> 24) & 0xFF);
        resp[16] = (uint8_t)(ts & 0xFF);
        resp[17] = (uint8_t)((ts >> 8) & 0xFF);
        resp[18] = (uint8_t)((ts >> 16) & 0xFF);
        resp[19] = (uint8_t)((ts >> 24) & 0xFF);
        resp[20] = (uint8_t)(te & 0xFF);
        resp[21] = (uint8_t)((te >> 8) & 0xFF);
        resp[22] = (uint8_t)((te >> 16) & 0xFF);
        resp[23] = (uint8_t)((te >> 24) & 0xFF);
        /* Base pitch tune (load_info.json pitch section): semi = base-60. */
        uint8_t pmode = 0;
        int16_t pbase = 60, pfine = 0;
        bool pk = load_info_get_pitch(slot, &pmode, &pbase, &pfine);
        resp[24] = pk ? (uint8_t)(int8_t)(pbase - 60) : 0;
        resp[25] = pk ? (uint8_t)(int8_t)pfine : 0;
        uart_slave_send_framed_response(CMD_SLOT_INFO_RESP, resp, 26);
        break;
    }

    case CMD_WAVEFORM: {
        /* Payload: [slot_lo][slot_hi][buckets] — build + stream the
         * min/max envelope.  Response chunks: seq(1)+total(1)+n(1)+
         * n×(min,max int8).  total = 0 signals failure. */
        if (len < 4) break;
        uint16_t slot = (uint16_t)(buf[1] | (buf[2] << 8));
        uint8_t buckets = buf[3];
        if (buckets < 8) buckets = 8;
        if (buckets > 240) buckets = 240;
        char wf_name[SD_MAX_FILENAME];
        static int8_t wf_min[240], wf_max[240];
        esp_err_t e = load_info_get_file(slot, wf_name, sizeof(wf_name))
                          ? sd_card_build_waveform(wf_name, wf_min, wf_max, buckets)
                          : ESP_ERR_NOT_FOUND;
        if (e != ESP_OK) {
            ESP_LOGW(TAG, "WAVEFORM: slot %u failed (%s)", (unsigned)slot,
                     esp_err_to_name(e));
            uint8_t resp[3] = {0, 0, 0};
            uart_slave_send_framed_response(CMD_WAVEFORM_RESP, resp, 3);
            break;
        }
        const uint8_t chunk = 48;
        uint8_t total = (uint8_t)((buckets + chunk - 1) / chunk);
        uint8_t resp[3 + 2 * 48];
        for (uint8_t seq = 0; seq < total; seq++) {
            uint8_t n = 0;
            for (uint8_t i = 0; i < chunk; i++) {
                uint16_t idx = (uint16_t)(seq * chunk + i);
                if (idx >= buckets) break;
                resp[3 + 2 * i]     = (uint8_t)wf_min[idx];
                resp[3 + 2 * i + 1] = (uint8_t)wf_max[idx];
                n++;
            }
            resp[0] = seq;
            resp[1] = total;
            resp[2] = n;
            uart_slave_send_framed_response(CMD_WAVEFORM_RESP, resp,
                                            (uint8_t)(3 + 2 * n));
            vTaskDelay(1);   /* keep the RX task responsive between chunks */
        }
        ESP_LOGI(TAG, "WAVEFORM: slot %u %u buckets in %u chunks",
                 (unsigned)slot, buckets, total);
        break;
    }

    case CMD_TRIM_SET: {
        /* Payload: [slot_lo][slot_hi][start(4)][end(4)] — save the trim
         * range to load_info.json (end 0 = to EOF) and apply it live. */
        if (len < 11) break;
        uint16_t slot = (uint16_t)(buf[1] | (buf[2] << 8));
        uint32_t start = (uint32_t)buf[3] | ((uint32_t)buf[4] << 8) |
                         ((uint32_t)buf[5] << 16) | ((uint32_t)buf[6] << 24);
        uint32_t end = (uint32_t)buf[7] | ((uint32_t)buf[8] << 8) |
                       ((uint32_t)buf[9] << 16) | ((uint32_t)buf[10] << 24);
        /* Trim is a slot RECORD property; playback reads it at note-on.
         * Pre-restore writes are refused (would clobber the JSON). */
        bool ok = load_info_ready() && load_info_set_trim(slot, start, end);
        ESP_LOGI(TAG, "TRIM_SET slot %u: %u..%u -> %s", (unsigned)slot,
                 (unsigned)start, (unsigned)end, ok ? "ok" : "failed");
        uint8_t resp[3] = { (uint8_t)(slot & 0xFF), (uint8_t)(slot >> 8),
                            ok ? 1 : 0 };
        uart_slave_send_framed_response(CMD_TRIM_SET_RESP, resp, 3);
        break;
    }

    case CMD_SLOT_PITCH_SET: {
        /* Payload: [slot_lo][slot_hi][semi(int8)][cents(int8)] — base-pitch
         * tune for a user slot; persisted in load_info.json (pitch section,
         * base_note = 60 + semi, mode preserved).  Playback reads it at
         * every note-on. */
        if (len < 5) break;
        uint16_t slot = (uint16_t)(buf[1] | (buf[2] << 8));
        int8_t semi = (int8_t)buf[3];
        int8_t cents = (int8_t)buf[4];
        if (semi < -24) semi = -24;
        if (semi > 24) semi = 24;
        if (cents < -100) cents = -100;
        if (cents > 100) cents = 100;
        uint8_t pmode = 0;
        int16_t pbase = 60, pfine = 0;
        load_info_get_pitch(slot, &pmode, &pbase, &pfine);   /* keep mode */
        bool ok = load_info_ready() &&
                  load_info_set_pitch(slot, pmode, (int16_t)(60 + semi), cents);
        ESP_LOGI(TAG, "SLOT_PITCH_SET slot %u: %+d semi %+d cents -> %s",
                 (unsigned)slot, (int)semi, (int)cents, ok ? "ok" : "failed");
        /* Live patch sampler: re-apply the freq tuning immediately when
         * this slot is the one its user patch currently plays. */
        if (ok) amy_bridge_sample_patch_update_tune(slot);
        uint8_t resp[3] = { (uint8_t)(slot & 0xFF), (uint8_t)(slot >> 8),
                            ok ? 1 : 0 };
        uart_slave_send_framed_response(CMD_SLOT_PITCH_SET_RESP, resp, 3);
        break;
    }

    case CMD_SLOT_PATCH_ARM: {
        /* Payload: [slot_lo][slot_hi] — decode the slot's WAV into a RAM
         * PCM preset and arm the patch sampler (user patch 1024 on the
         * dedicated synth): keys then render through AMY's regular voice
         * allocator — polyphonic.  The SD read blocks this task for
         * ~0.1–1 s; Board A waits for the ack. */
        if (len < 3) break;
        uint16_t slot = (uint16_t)(buf[1] | (buf[2] << 8));
        int ok = amy_bridge_sample_patch_arm(slot);
        uint8_t resp[3] = { (uint8_t)(slot & 0xFF), (uint8_t)(slot >> 8),
                            ok ? 1 : 0 };
        uart_slave_send_framed_response(CMD_SLOT_PATCH_ARM_RESP, resp, 3);
        break;
    }

    case CMD_SD_LIST_PRESETS: {
        /* Payload: [filename_len(1)] [filename(N)] */
        if (len < 2) break;
        uint8_t fname_len = buf[1];
        if ((int)(2 + fname_len) > len) break;

        char fname[SD_MAX_FILENAME];
        size_t copy_len = (fname_len < SD_MAX_FILENAME - 1)
                          ? fname_len : SD_MAX_FILENAME - 1;
        memcpy(fname, &buf[2], copy_len);
        fname[copy_len] = '\0';

        ESP_LOGI(TAG, "DISPATCH: SD_LIST_PRESETS file=%s", fname);

        uint8_t preset_count = 0;
        char    preset_names[4][21];
        uint8_t preset_idx[4];
        esp_err_t ret = sd_card_list_presets(fname, &preset_count,
                                              preset_names, preset_idx);
        printf("[SD_LIST_DBG] ret=%d count=%d\n", ret, preset_count);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "SD_LIST_PRESETS failed: %d", ret);
        }

        /* Response: [total(1)] [file_idx(1)+name_len(1)+name(N)]... */
        uint8_t resp[1 + 4 * (1 + 1 + 20)];
        uint8_t rp = 0;
        resp[rp++] = preset_count;
        uint8_t pc = (preset_count < 4) ? preset_count : 4;
        for (uint8_t p = 0; p < pc; p++) {
            resp[rp++] = preset_idx[p];
            uint8_t nl = (uint8_t)strlen(preset_names[p]);
            if (nl > 20) nl = 20;
            resp[rp++] = nl;
            memcpy(&resp[rp], preset_names[p], nl);
            rp += nl;
        }
        printf("[SD_LIST_DBG] Sending PRESETS_RESP: total=%d rp=%d\n",
               preset_count, rp);
        uart_slave_send_framed_response(CMD_SD_LIST_PRESETS_RESP, resp, rp);
        printf("[SD_LIST_DBG] Sent OK\n");
        break;
    }

    case CMD_DJ_LOAD: {
        /* Payload: [deck(1)] [filename_len(1)] [filename(N)] */
        if (len < 3) break;
        uint8_t deck = buf[1];
        uint8_t fname_len = buf[2];
        if (deck > 1 || (int)(3 + fname_len) > len) break;

        char fname[SD_MAX_FILENAME];
        size_t copy_len = (fname_len < SD_MAX_FILENAME - 1)
                          ? fname_len : SD_MAX_FILENAME - 1;
        memcpy(fname, &buf[3], copy_len);
        fname[copy_len] = '\0';

        esp_err_t load_ret = amy_bridge_dj_load(deck, fname);
        const char *loaded = load_ret == ESP_OK ? sd_card_get_loaded_name(deck) : fname;
        uint8_t name_len = (uint8_t)strlen(loaded);
        if (name_len > SD_MAX_FILENAME - 1) name_len = SD_MAX_FILENAME - 1;
        if (name_len > UART_FRAME_MAX_DATA - 4) name_len = UART_FRAME_MAX_DATA - 4;
        uint8_t resp[4 + SD_MAX_FILENAME];
        resp[0] = deck;
        resp[1] = load_ret == ESP_OK ? 0x00 : 0x01;
        resp[2] = 0;
        resp[3] = name_len;
        memcpy(&resp[4], loaded, name_len);
        uart_slave_send_framed_response(CMD_SD_LOAD_RESP, resp, 4 + name_len);
        break;
    }

    case CMD_DJ_TRANSPORT:
        if (len >= 3) amy_bridge_dj_transport(buf[1], buf[2] != 0);
        break;

    case CMD_DJ_REANCHOR:
        if (len >= 2) amy_bridge_dj_reanchor(buf[1]);
        break;

    case CMD_DJ_MIX:
        if (len >= 3) amy_bridge_dj_set_mix(buf[1], buf[2]);
        break;

    case CMD_DJ_SCRUB:
        if (len >= 4) {
            int16_t delta = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
            amy_bridge_dj_scrub(buf[1], delta);
        }
        break;

    case CMD_DJ_RATE:
        if (len >= 4) {
            int16_t rate = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
            amy_bridge_dj_set_rate(buf[1], rate);
        }
        break;

    case CMD_DJ_SHAFT:
        if (len >= 6) {
            uint16_t angle_cd = (uint16_t)(((uint16_t)buf[2] << 8) | buf[3]);
            int16_t rate_dd = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);
            amy_bridge_dj_shaft(buf[1], (float)angle_cd / 100.0f,
                                (float)rate_dd / 10.0f);
        }
        break;

    case CMD_DJ_POS:
        if (len >= 6) {
            int32_t travel = (int32_t)(((uint32_t)buf[2] << 24) |
                                       ((uint32_t)buf[3] << 16) |
                                       ((uint32_t)buf[4] << 8) |
                                       (uint32_t)buf[5]);
            amy_bridge_dj_apply_position(buf[1], travel);
        }
        break;

    case CMD_DJ_STATUS:
        uart_slave_send_dj_status();
        break;

    /* ── MIDI / USB Out ───────────────────────── */
    case CMD_MIDI_CC:
        /* MIDI page knob feature (e.g. CC7): pass the CC on to the hosts.
         * Mask to 7 bits so a bad frame can never emit a status byte. */
        if (len >= 3) {
            midi_out_cc(buf[1] & 0x7F, buf[2] & 0x7F);
        }
        break;

    case CMD_HOST_RSP:
        if (len >= 2) midi_in_host_rsp(&buf[1], (size_t)(len - 1));
        break;

    case CMD_HOST_RSP_PART:
        if (len >= 3) midi_in_host_part(&buf[1], (size_t)(len - 1));
        break;

    case CMD_RELAY_TO_C:
        if (len >= 3) midi_in_relay_part(&buf[1], (size_t)(len - 1));
        break;

    case CMD_HOST_SYNC:
        if (len >= 2 && buf[1] == MD7_SYNC_CANCELLED) midi_in_sync_cancel();
        break;

    case CMD_MIDI_BEND:
        /* The unit's bend control, for the hosts: lsb, msb (7 bits each). */
        if (len >= 3) {
            midi_out_pitch_bend(buf[1] & 0x7F, buf[2] & 0x7F);
        }
        break;

    case CMD_MIDI_PC:
        if (len >= 2) {
            midi_out_program_change(buf[1] & 0x7F);
        }
        break;

    case CMD_MIDI_CFG:
        if (len >= 3) {
            bool ble_on = (buf[1] & 0x01) != 0;
            bool usb_on = (buf[1] & 0x02) != 0;
            midi_out_set_channel(buf[2]);
            midi_out_set_enabled(ble_on, usb_on);
        }
        break;

    case CMD_MIDI_HID:
        if (len >= 4) {
            int8_t dx = (int8_t)buf[2];
            int8_t dy = (int8_t)buf[3];
            if (buf[1] == 0) midi_out_hid_scroll(dx, dy);
            else             midi_out_hid_move(dx, dy);
        }
        break;

    case CMD_MIDI_STATUS_REQ:
        uart_slave_send_midi_status();
        break;

    /* ── Sequencer / Drum Commands ───────────── */
    case CMD_SET_BPM:
        /* Following a host: its clock sets the tempo, not Board A's number. */
        if (len >= 3 && !midi_clock_locked()) {
            uint16_t bpm = (uint16_t)buf[1] | ((uint16_t)buf[2] << 8);
            amy_bridge_set_bpm(bpm);
        }
        break;

    case CMD_SEQUENCER_RUN:
        if (len >= 2) {
            if (midi_clock_following()) {
                /* The host's clock decides when the sequencer runs (it keeps
                 * running on its own clock if the host's stops); a page that
                 * pauses the clock, or leaves, only loses the drums it asked
                 * to have restored. */
                if (buf[1]) amy_bridge_drums_restore();
            } else {
                amy_bridge_sequencer_run(buf[1] != 0);
            }
        }
        break;

    case CMD_MIDI_CLOCK_MODE:
        if (len >= 2) midi_clock_set_mode(buf[1]);
        break;

    case CMD_MIDI_TRANSPORT:
        if (len >= 3) midi_clock_transport(buf[1], buf[2]);
        break;

    case CMD_SEQUENCER_CLEAR:
        amy_bridge_sequencer_clear();
        break;

    case CMD_SET_DRUM_PATTERN:
        /* [CMD, step, pattern_len, drum_note, velocity, tag] */
        if (len >= 6) {
            amy_bridge_set_pattern_len(buf[2]);  /* sync beat hook to pattern */
            amy_bridge_schedule_drum(buf[1], buf[2], buf[3], buf[4], buf[5]);
        }
        break;

    case CMD_SEQ_NOTE:
        /* [CMD, step, pattern_len, note, velocity, dur_steps, target, tag, tag_off] */
        if (len >= 9) {
            amy_bridge_set_pattern_len(buf[2]);  /* sync beat hook to pattern */
            amy_bridge_seq_note(buf[1], buf[2], buf[3], buf[4],
                                buf[5], buf[6], buf[7], buf[8]);
        }
        break;

    case CMD_SEQ_TRK_SETUP:
        /* [CMD, track, type, patch_lo, patch_hi] */
        if (len >= 5) {
            amy_bridge_seq_track_setup(buf[1], buf[2],
                                       (uint16_t)(buf[3] | (buf[4] << 8)));
        }
        break;

    case CMD_SEQ_TRK_KIT:
        /* [CMD, track, 13 × {kind, val_lo, val_hi, bank}] */
        if (len >= 54) {
            amy_bridge_seq_track_kit(buf[1], &buf[2]);
        }
        break;

    case CMD_SEQ_TRK_NOTE:
        /* [CMD, track, on, note, velocity] */
        if (len >= 5) {
            amy_bridge_seq_track_note(buf[1], buf[2], buf[3], buf[4]);
        }
        break;

    case CMD_SEQ_TRK_PARAM:
        /* [CMD, track, param, value] */
        if (len >= 4) {
            amy_bridge_seq_track_param(buf[1], buf[2], buf[3]);
        }
        break;

    case CMD_LOOPER_VOICE_NOTE:
        /* [CMD, voice, drum_note, velocity] */
        if (len >= 4) {
            amy_bridge_looper_note(buf[1], buf[2], buf[3]);
        }
        break;

    case CMD_LOOPER_VOICE_FX:
        /* [CMD, voice, pan, pitch+24] */
        if (len >= 4) {
            amy_bridge_looper_voice_fx(buf[1], buf[2], buf[3]);
        }
        break;

    case CMD_DRUM_NOTE:
        if (len >= 3) {
            if (buf[1] == 0 && buf[2] == 0) {
                amy_bridge_drums_off();  /* all drums off */
            } else {
                amy_bridge_drum_note_on(buf[1], buf[2]);
            }
        }
        break;

    case CMD_DRUMS_ON:
        amy_bridge_drums_restore();
        break;

    case CMD_PITCH_BEND:
        if (len >= 3) {
            amy_bridge_pitch_bend(buf[1], buf[2]);
        }
        break;

    case CMD_SET_PATTERN_LEN:
        if (len >= 2) {
            amy_bridge_set_pattern_len(buf[1]);
        }
        /* Optional second byte: ticks per step (12 = one 16th note) */
        if (len >= 3) {
            amy_bridge_set_step_ticks(buf[2]);
        }
        break;

    case CMD_VU_STREAM:
        if (len >= 2) {
            /* Board A re-asserts every 5 s (covers a Board C reboot), so
             * only log real state changes. */
            bool on = (buf[1] != 0);
            if (on != s_vu_stream_enabled) {
                ESP_LOGI(TAG, "VU stream %s", on ? "on" : "off");
            }
            s_vu_stream_enabled = on;
            s_vu_last_send_us = esp_timer_get_time();
        }
        break;

    case CMD_WAVE_STREAM:
        if (len >= 2) {
            bool on = (buf[1] != 0);
            if (on != s_wave_stream_enabled) {
                ESP_LOGI(TAG, "Wave stream %s", on ? "on" : "off");
            }
            s_wave_stream_enabled = on;
            s_vu_last_send_us = esp_timer_get_time();
        }
        break;

    case CMD_UART_TEST:
        /* Echo back payload with ACK command */
        if (len >= 3) {
            uart_slave_send_framed_response(CMD_UART_TEST_ACK, &buf[1], (uint8_t)(len - 1));
        }
        break;

    case CMD_FW_VERSION: {
        /* Identifies this board on Board A's diagnostics page. */
        uint8_t ver[3] = { FW_VERSION_MAJOR, FW_VERSION_MINOR,
                           FW_VERSION_PATCH };
        ESP_LOGI(TAG, "FW_VERSION → %u.%u.%u", ver[0], ver[1], ver[2]);
        uart_slave_send_framed_response(CMD_FW_VERSION, ver, sizeof(ver));
        break;
    }

    case CMD_DIAG_CODEC: {
        /* Factory codec check: read back a fixed register set so Board A can
         * verify the ES8388 is present and still configured. */
        static const uint8_t s_diag_regs[DIAG_CODEC_REG_COUNT] = {
            0x00,  /* CONTROL1     — 0x35 after init              */
            0x01,  /* CONTROL2     — 0x40 after init              */
            0x04,  /* DACPOWER     — 0x3C with outputs enabled    */
            0x2E,  /* DACCONTROL24 — LOUT1 output volume          */
        };
        uint8_t data[1 + 2 * DIAG_CODEC_REG_COUNT] = { 1 };
        for (uint8_t i = 0; i < DIAG_CODEC_REG_COUNT; i++) {
            uint8_t val = 0;
            if (es8388_read_register(s_diag_regs[i], &val) != ESP_OK) {
                data[0] = 0;
            }
            data[1 + 2 * i] = s_diag_regs[i];
            data[2 + 2 * i] = val;
        }
        ESP_LOGI(TAG, "DIAG codec ok=%u %02X=%02X %02X=%02X %02X=%02X %02X=%02X",
                 data[0], data[1], data[2], data[3], data[4],
                 data[5], data[6], data[7], data[8]);
        uart_slave_send_framed_response(CMD_DIAG_CODEC, data, sizeof(data));
        break;
    }

    case CMD_DIAG_TONE:
        /* Factory speaker test: [freq_lo, freq_hi, dur_10ms] */
        if (len >= 4) {
            if (!s_diag_tone_running) {
                s_diag_tone_req.freq_hz =
                    (uint16_t)(buf[1] | ((uint16_t)buf[2] << 8));
                s_diag_tone_req.duration_ms = (uint16_t)buf[3] * 10;
                s_diag_tone_running = true;
                if (xTaskCreate(diag_tone_task, "diag_tone", 4096, NULL, 3,
                                NULL) != pdPASS) {
                    s_diag_tone_running = false;
                    ESP_LOGE(TAG, "DIAG tone task creation failed");
                }
            } else {
                ESP_LOGW(TAG, "DIAG tone already running");
            }
        }
        break;

    case CMD_DIAG_SD:
        /* Factory SD speed test: 16-bit big-endian size_kb (0 = default).
         * One-byte 4 KB-unit requests from older Board A firmware are still
         * accepted for compatibility. */
        if (!s_diag_sd_running) {
            uint16_t req_kb = DIAG_SD_DEFAULT_KB;
            if (len >= 3) {
                const uint16_t kb = (uint16_t)(((uint16_t)buf[1] << 8) | buf[2]);
                if (kb > 0) req_kb = kb;
            } else if (len >= 2 && buf[1] > 0) {
                req_kb = (uint16_t)buf[1] * 4;
            }
            s_diag_sd_req_kb = req_kb;
            s_diag_sd_running = true;
            if (xTaskCreate(diag_sd_task, "diag_sd", 4096, NULL, 3,
                            NULL) != pdPASS) {
                s_diag_sd_running = false;
                ESP_LOGE(TAG, "DIAG sd task creation failed");
            }
        } else {
            ESP_LOGW(TAG, "DIAG sd already running");
        }
        break;

    default:
        ESP_LOGW(TAG, "DISPATCH: unknown command 0x%02X (ignored)", cmd);
        break;
    }
}

/* ── UART receive task ────────────────────────────────────── */

static void uart_slave_rx_task(void *pvParameters)
{
    (void)pvParameters;
ESP_LOGD(TAG, "UART slave RX task started (baud=%d)", UART_BAUD_DEFAULT);

    typedef enum { RXS_SYNC, RXS_LEN, RXS_DATA, RXS_CS } rx_state_t;
    static rx_state_t state = RXS_SYNC;
    static uint8_t buf[UART_FRAME_MAX_TOTAL];
    static uint8_t data_idx = 0;
    static uint8_t exp_len = 0;

    /* Reset state machine on task start */
    state = RXS_SYNC;
    data_idx = 0;
    exp_len = 0;

    for (;;) {
        /* 50 Hz feeds while Board A shows the Free Play page:
         *  - VU level (5-byte frame)
         *  - waveform (133-byte frame, 128 samples ≈ 6.6 kB/s)
         * Together ≈ 6.9 kB/s ≈ 15% of the 460800-baud link.
         * Auto-stops when Board A leaves the page. */
        if (s_vu_stream_enabled || s_wave_stream_enabled) {
            int64_t now_us = esp_timer_get_time();
            if (now_us - s_vu_last_send_us >= VU_SEND_PERIOD_US) {
                /* Fixed-cadence accumulator: resetting to now_us quantised
                 * the tick to the 10 ms read grid (~43 Hz average). Keep
                 * the phase and only resync after a long hitch. */
                s_vu_last_send_us += VU_SEND_PERIOD_US;
                if (now_us - s_vu_last_send_us > VU_SEND_PERIOD_US) {
                    s_vu_last_send_us = now_us - VU_SEND_PERIOD_US;
                }
                if (s_vu_stream_enabled) {
                    float amp = (float)amy_bridge_fetch_output_peak() / VU_PEAK_REF;
                    uint8_t lvl = (uint8_t)(100.0f * sqrtf(amp) + 0.5f);
                    if (lvl > 100) lvl = 100;
                    uart_slave_send_vu_level(lvl);
                }
                if (s_wave_stream_enabled) {
                    amy_bridge_capture_waveform(s_wave_tx, 128);
                    uart_slave_send_framed_response(CMD_WAVE_DATA, s_wave_tx, 128);
                }
            }
        }

        uint8_t b;
        int n = uart_read_bytes(UART_PORT, &b, 1, pdMS_TO_TICKS(10));
        if (n != 1) continue;

        switch (state) {
        case RXS_SYNC:
            if (b == UART_FRAME_SYNC) state = RXS_LEN;
            break;

        case RXS_LEN:
            if (b >= 1 && b <= (UART_FRAME_MAX_DATA + 1)) {
                exp_len = b;
                data_idx = 0;
                state = RXS_DATA;
            } else {
                state = RXS_SYNC;
            }
            break;

        case RXS_DATA:
            buf[data_idx++] = b;
            if (data_idx >= exp_len) state = RXS_CS;
            break;

        case RXS_CS: {
            uint8_t calc = exp_len;
            for (uint8_t i = 0; i < data_idx; i++) calc ^= buf[i];
            if (b == calc) {
                uint8_t cmd = buf[0];

                /* Print received hex dump (skip PING to avoid log spam) */
                if (cmd != CMD_PING) {
                    /*ESP_LOGI(TAG, "──────────────────────────────────────────");
                    print_rx_hex_dump(buf, data_idx);
                    ESP_LOGI(TAG, "Frame OK?: cmd=0x%02X  data_bytes=%d",
                             cmd, data_idx);*/
                }
                handle_command(buf, data_idx);
            } else {
                ESP_LOGW(TAG, "RX checksum mismatch: calc=0x%02X got=0x%02X",
                         calc, b);
            }
            state = RXS_SYNC;
            break;
        }
        }
    }
}

/* ── Initialisation ───────────────────────────────────────── */

esp_err_t uart_slave_c_init(void)
{
    if (s_initialised) {
        ESP_LOGW(TAG, "Already initialised");
        return ESP_OK;
    }

    uart_config_t uart_config = {
        .baud_rate           = UART_BAUD_DEFAULT,
        .data_bits           = UART_DATA_8_BITS,
        .parity              = UART_PARITY_DISABLE,
        .stop_bits           = UART_STOP_BITS_1,
        .flow_ctrl           = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .source_clk          = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_param_config(UART_PORT, &uart_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config: %s", esp_err_to_name(err));
        return err;
    }

    err = uart_set_pin(UART_PORT, PIN_UART_TX, PIN_UART_RX,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin: %s", esp_err_to_name(err));
        return err;
    }

    err = uart_driver_install(UART_PORT, RX_BUFFER, 1024, 0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install: %s", esp_err_to_name(err));
        return err;
    }

    uart_set_rx_full_threshold(UART_PORT, RX_THRESHOLD);

    /* TX floating (driven by UART), RX pulled UP to hold idle HIGH */
    gpio_set_pull_mode(PIN_UART_TX, GPIO_FLOATING);
    gpio_set_pull_mode(PIN_UART_RX, GPIO_PULLUP_ONLY);

    /* Configure onboard buttons as inputs with pull-up (active-low) */
   /* gpio_config_t btn_cfg = {
        .intr_type    = GPIO_INTR_DISABLE,
        .mode         = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << PIN_BTN_C_HIGH) |
                        (1ULL << PIN_BTN_FN)     |
                        (1ULL << PIN_BTN_AUX1)   |
                        (1ULL << PIN_BTN_AUX2)   |
                        (1ULL << PIN_BTN_AUX3),
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    gpio_config(&btn_cfg);
   */
    /* Launch UART receive task — needs 12 KiB stack because
     * handle_command may process SD card listing/loading ops
     * which use Arduino File objects and temporary buffers, and the slot
     * patch-arm path (CMD_SLOT_PATCH_ARM) calls AMY's
     * wave_read_pcm_frames_s16 — an 8.2 KiB stack buffer per read — on
     * top of the FATFS/VFS chain.  12 KiB overflowed on first use. */
    BaseType_t ret = xTaskCreate(uart_slave_rx_task, "uart_slave_rx",
                                 20480, NULL, 3, NULL);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create UART slave RX task");
        uart_driver_delete(UART_PORT);
        return ESP_ERR_NO_MEM;
    }

    /* Hardcoded: initialise SD card for sample loading */
    sd_card_init();

    /* AMY engine initialisation is handled in amy_bridge_init() from setup() */
    /* SD card init remains here for WAV streaming */

    s_initialised = true;

    ESP_LOGI(TAG, "UART slave initialised successfully");
    ESP_LOGI(TAG, "  Port:    UART_NUM_%d", UART_PORT);
    ESP_LOGI(TAG, "  Baud:    %d", UART_BAUD_DEFAULT);
    ESP_LOGI(TAG, "  TX:      GPIO %d", PIN_UART_TX);
    ESP_LOGI(TAG, "  RX:      GPIO %d", PIN_UART_RX);
    return ESP_OK;
}