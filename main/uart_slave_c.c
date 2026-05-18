/*
 * uart_slave_c.c — UART Receiver for Sound Engine (Board C)
 *
 * Replaces the former I²C slave.  Board A now sends framed packets
 * over UART2 at 115200 baud using the same GPIOs (39=RX, 38=TX).
 *
 * Frame format (identical to sound_comm.c on Board A):
 *   SYNC (0xAA) | LENGTH (1B) | CMD (1B) | DATA… | CHECKSUM (1B)
 *   LENGTH  = 1 + len(DATA)   (CMD byte counted)
 *   CHECKSUM = XOR of LENGTH, CMD, and all DATA bytes
 *
 * Protocol (shared via uart_protocol_slave.h):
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
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Shared protocol definitions (mirror of i2c_protocol.h from Board A) */
#include "uart_protocol_slave.h"

/* Board C pin definitions */
#include "pin_config_c.h"

/* C→C++ bridge — forwards commands to the Sampler engine */
#include "ml_synth_bridge.h"

static const char *TAG = "UART_SLAVE_C";

/* ── Local button (GPIO 16, active-low) ─────────────────── */
#define LOCAL_BTN_NOTE      72   /* C5 — high octave C */
#define LOCAL_BTN_VELOCITY  100
#define LOCAL_BTN_DEBOUNCE_MS 30

static bool s_local_btn_pressed = false;
static int64_t s_local_btn_last_change_us = 0;

static void local_btn_poll(void)
{
    int level = gpio_get_level(PIN_BTN_C_HIGH);
    int64_t now = esp_timer_get_time();

    if ((now - s_local_btn_last_change_us) < (LOCAL_BTN_DEBOUNCE_MS * 1000)) {
        return;  /* debounce window active */
    }

    if (level == 0 && !s_local_btn_pressed) {
        /* Button pressed (active-low) */
        s_local_btn_pressed = true;
        s_local_btn_last_change_us = now;
        ESP_LOGI(TAG, "LOCAL BTN: NOTE_ON  note=%d  vel=%d", LOCAL_BTN_NOTE, LOCAL_BTN_VELOCITY);
        ml_synth_note_on(LOCAL_BTN_NOTE, LOCAL_BTN_VELOCITY);
    } else if (level == 1 && s_local_btn_pressed) {
        /* Button released */
        s_local_btn_pressed = false;
        s_local_btn_last_change_us = now;
        ESP_LOGI(TAG, "LOCAL BTN: NOTE_OFF note=%d", LOCAL_BTN_NOTE);
        ml_synth_note_off(LOCAL_BTN_NOTE, 0);
    }
}

/* ── Frame buffer sizing ─────────────────────────────────── */
#define FRAME_MAX_TOTAL (3 + 1 + UART_FRAME_MAX_DATA)  /* SYNC+LEN+CMD+DATA+CS */

/* ── Track driver state ──────────────────────────────────── */
static bool s_initialised = false;
static int64_t s_last_ping_rx_us = 0;
#define PING_TIMEOUT_US (2 * 1000 * 1000)  /* 2 seconds */

/* ── Helper: build & send a framed UART response ─────────── */
static esp_err_t uart_slave_send_framed_response(uint8_t cmd,
                                                  const uint8_t *data,
                                                  uint8_t data_len)
{
    if (data_len > UART_FRAME_MAX_DATA) return ESP_ERR_INVALID_ARG;

    uint8_t frame[FRAME_MAX_TOTAL];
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

    /* Print hex dump of outgoing frame */
    char hex_buf[256];
    size_t off = 0;
    for (uint8_t i = 0; i < pos && off < sizeof(hex_buf) - 4; i++) {
        off += snprintf(hex_buf + off, sizeof(hex_buf) - off,
                        "%02X ", frame[i]);
    }
    if (cmd != CMD_PONG) {
        ESP_LOGI(TAG, "TX cmd=0x%02X frame[%d]: %s", cmd, (int)pos, hex_buf);
    }

    int sent = uart_write_bytes(UART_PORT, (const char *)frame, pos);
    if (sent != pos) {
        ESP_LOGE(TAG, "short write on response: %d/%d", sent, (int)pos);
        return ESP_FAIL;
    }
    uart_wait_tx_done(UART_PORT, pdMS_TO_TICKS(10));
    return ESP_OK;
}

/* ── Forward the status response via UART TX ──────────────── */
static esp_err_t uart_slave_send_status_response(void)
{
    uint8_t data[2];
    data[0] = ml_synth_get_cpu_load_pct();
    data[1] = ml_synth_get_underrun() ? 1 : 0;
    return uart_slave_send_framed_response(CMD_REQ_STATUS, data, 2);
}

/* ── Forward the PONG response with status bytes ─────────── */
static esp_err_t uart_slave_send_pong(void)
{
    /* Piggyback CPU load and underrun status onto the PONG response */
    uint8_t data[2];
    data[0] = ml_synth_get_cpu_load_pct();
    data[1] = ml_synth_get_underrun() ? 1 : 0;
    return uart_slave_send_framed_response(CMD_PONG, data, 2);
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

/* ── Active-notes tracking (for CMD_NOTES_STATE diffing) ──── */
#define MAX_ACTIVE_NOTES_TABLE 32
static uint8_t s_active_notes[MAX_ACTIVE_NOTES_TABLE];
static uint8_t s_active_count = 0;

static void apply_notes_diff(const uint8_t *incoming_notes,
                             const uint8_t *incoming_velocities,
                             uint8_t incoming_count)
{
    /* --- Build a lookup table of the incoming set for fast membership check --- */
    bool in_new[128] = { false };
    uint8_t new_vel[128];
    for (uint8_t i = 0; i < incoming_count; i++) {
        uint8_t n = incoming_notes[i];
        in_new[n] = true;
        new_vel[n] = incoming_velocities[i];
    }

    /* --- Identify notes to release (were active, not in new set) --- */
    uint8_t off_notes[MAX_ACTIVE_NOTES_TABLE];
    uint8_t off_count = 0;
    for (uint8_t i = 0; i < s_active_count; i++) {
        uint8_t note = s_active_notes[i];
        if (!in_new[note]) {
            off_notes[off_count++] = note;
        }
    }

    /* --- Identify new notes to fire (in new set, were NOT active) --- */
    uint8_t on_notes[MAX_ACTIVE_NOTES_TABLE];
    uint8_t on_vels[MAX_ACTIVE_NOTES_TABLE];
    uint8_t on_count = 0;
    for (uint8_t i = 0; i < incoming_count; i++) {
        uint8_t note = incoming_notes[i];
        if (!in_new[note]) continue;  /* safety */

        bool was_active = false;
        for (uint8_t j = 0; j < s_active_count; j++) {
            if (s_active_notes[j] == note) {
                was_active = true;
                break;
            }
        }

        if (!was_active) {
            on_notes[on_count] = note;
            on_vels[on_count] = new_vel[note];
            on_count++;
        }
    }

    /* --- Log the batch diff once --- */
    if (off_count > 0 || on_count > 0) {
        ESP_LOGI(TAG, "DIFF:  OFF=%d  ON=%d", off_count, on_count);
    }

    /* --- Fire all note_offs in a tight loop (no I/O between calls) --- */
    for (uint8_t i = 0; i < off_count; i++) {
        ml_synth_note_off(off_notes[i], 0);
    }

    /* --- Fire all note_ons in a tight loop — simultaneous multi-key trig --- */
    for (uint8_t i = 0; i < on_count; i++) {
        ml_synth_note_on(on_notes[i], on_vels[i]);
    }

    /* --- Replace active-notes table with the new set --- */
    memcpy(s_active_notes, incoming_notes, incoming_count);
    s_active_count = incoming_count;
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
            ESP_LOGI(TAG, "DISPATCH: NOTE_ON  note=%d  velocity=%d",
                     buf[1], buf[2]);
            ml_synth_note_on(buf[1], buf[2]);
            /* ACK back to Board A */
            uint8_t ack_data[1] = { buf[1] };
            uart_slave_send_framed_response(CMD_ACK_KEYPRESS, ack_data, 1);
        }
        break;

    case CMD_NOTE_OFF:
        if (len >= 3) {
            ESP_LOGI(TAG, "DISPATCH: NOTE_OFF  note=%d  velocity=%d",
                     buf[1], buf[2]);
            ml_synth_note_off(buf[1], buf[2]);
            /* ACK back to Board A */
            uint8_t ack_data[1] = { buf[1] };
            uart_slave_send_framed_response(CMD_ACK_KEYPRESS, ack_data, 1);
        }
        break;

    case CMD_SET_PARAM:
        if (len >= 3) {
            ESP_LOGI(TAG, "DISPATCH: SET_PARAM  id=%d  value=%d",
                     buf[1], buf[2]);
            ml_synth_set_param(buf[1], buf[2]);
        }
        break;

    case CMD_ALL_NOTES_OFF:
        ESP_LOGI(TAG, "DISPATCH: ALL_NOTES_OFF");
        ml_synth_all_notes_off();
        /* Clear active-notes table so diff is correct on next state snapshot */
        s_active_count = 0;
        break;

    case CMD_SET_SOUND_FX:
        if (len >= 2) {
            ESP_LOGI(TAG, "DISPATCH: SET_SOUND_FX  id=%d", buf[1]);
            ml_synth_set_sound_fx(buf[1]);
        }
        break;

    case CMD_NOTES_STATE: {
        /* Payload: chunk_count(1) + [note(1)+velocity(1)]*chunk_count
         * Board A may split into multiple chunks if >63 notes.
         * Each chunk is processed via apply_notes_diff() which accumulates
         * the full set across chunks, then fires the diff at the end. */

        if (len < 2) {
            ESP_LOGW(TAG, "NOTES_STATE too short: len=%d", len);
            break;
        }

        uint8_t chunk_count = buf[1];
        ESP_LOGI(TAG, "DISPATCH: NOTES_STATE  chunk_count=%d  (total data=%d bytes)",
                 chunk_count, len);

        /* Decode [note+velocity] pairs from this chunk */
        uint8_t chunk_notes[UART_FRAME_MAX_DATA / 2];
        uint8_t chunk_vels[UART_FRAME_MAX_DATA / 2];
        uint8_t decoded = 0;

        int idx = 2;  /* skip cmd + chunk_count */
        while (idx + 1 < len && decoded < chunk_count) {
            chunk_notes[decoded] = buf[idx];
            chunk_vels[decoded] = buf[idx + 1];
            decoded++;
            idx += 2;
        }

        if (decoded != chunk_count) {
            ESP_LOGW(TAG, "NOTES_STATE chunk count mismatch: expected %d, decoded %d",
                     chunk_count, decoded);
        }

        /* Apply diff immediately — fire note_off for released notes,
         * note_on for new notes, all within the same RX handler call. */
        apply_notes_diff(chunk_notes, chunk_vels, decoded);

        /* Send ACK: echo back the chunk count so Board A knows it arrived */
        uint8_t ack_data[1] = { chunk_count };
        uart_slave_send_framed_response(CMD_ACK_NOTES_STATE, ack_data, 1);
        break;
    }

    case CMD_REQ_STATUS: {
        ESP_LOGI(TAG, "DISPATCH: REQ_STATUS — sending response");
        uart_slave_send_status_response();
        break;
    }

    case CMD_PING:
        s_last_ping_rx_us = esp_timer_get_time();
        uart_slave_send_pong();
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
    ESP_LOGI(TAG, "UART slave RX task started (baud=%d)", UART_BAUD_DEFAULT);

    typedef enum { RXS_SYNC, RXS_LEN, RXS_DATA, RXS_CS } rx_state_t;
    static rx_state_t state = RXS_SYNC;
    static uint8_t buf[FRAME_MAX_TOTAL];
    static uint8_t data_idx = 0;
    static uint8_t exp_len = 0;

    /* Reset state machine on task start */
    state = RXS_SYNC;
    data_idx = 0;
    exp_len = 0;

    for (;;) {
        /* Poll local button on every loop iteration */
        local_btn_poll();

        uint8_t b;
        int n = uart_read_bytes(UART_PORT, &b, 1, pdMS_TO_TICKS(50));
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
                    ESP_LOGI(TAG, "──────────────────────────────────────────");
                    print_rx_hex_dump(buf, data_idx);
                    ESP_LOGI(TAG, "Frame OK: cmd=0x%02X  data_bytes=%d",
                             cmd, data_idx);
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

    err = uart_driver_install(UART_PORT, 1024, 1024, 0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install: %s", esp_err_to_name(err));
        return err;
    }

    /* TX floating (driven by UART), RX pulled UP to hold idle HIGH */
    gpio_set_pull_mode(PIN_UART_TX, GPIO_FLOATING);
    gpio_set_pull_mode(PIN_UART_RX, GPIO_PULLUP_ONLY);

    /* Configure local button GPIO16 as input with pull-up (active-low) */
    gpio_config_t btn_cfg = {
        .intr_type    = GPIO_INTR_DISABLE,
        .mode         = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << PIN_BTN_C_HIGH),
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    gpio_config(&btn_cfg);

    /* Launch UART receive task */
    BaseType_t ret = xTaskCreate(uart_slave_rx_task, "uart_slave_rx",
                                 4096, NULL, 3, NULL);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create UART slave RX task");
        uart_driver_delete(UART_PORT);
        return ESP_ERR_NO_MEM;
    }

    /* Hardcoded: initialise synth engine with default sound effect preset */
    ml_synth_init();

    s_initialised = true;

    ESP_LOGI(TAG, "UART slave initialised successfully");
    ESP_LOGI(TAG, "  Port:    UART_NUM_%d", UART_PORT);
    ESP_LOGI(TAG, "  Baud:    %d", UART_BAUD_DEFAULT);
    ESP_LOGI(TAG, "  TX:      GPIO %d", PIN_UART_TX);
    ESP_LOGI(TAG, "  RX:      GPIO %d", PIN_UART_RX);
    return ESP_OK;
}