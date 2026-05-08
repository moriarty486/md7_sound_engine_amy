/*
 * i2c_slave_c.c — Board C I²C Slave Implementation (New Driver API)
 *
 * Registers at 0x0A. Handles audio commands from Board A.
 * Phase 1 skeleton — command parsing dispatches to stubs;
 * full integration in Phase 3.
 *
 * Uses ESP-IDF v5.x new I2C slave driver (driver/i2c_slave.h) V1.
 */
#include "i2c_slave_c.h"
#include "i2c_protocol.h"
#include "pin_config_c.h"
#include "driver/i2c_slave.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

static const char *TAG = "I2C_SLAVE_C";

#define I2C_SLAVE_RX_BUF_LEN 256

static i2c_slave_dev_handle_t s_slave_handle = NULL;
static QueueHandle_t s_rx_queue = NULL;

typedef struct {
    uint8_t buf[I2C_SLAVE_RX_BUF_LEN];
    uint32_t len;
} i2c_rx_event_t;

typedef struct {
    uint8_t cmd;
    uint8_t expected_len;
} cmd_info_t;

static const cmd_info_t s_cmd_table[] = {
    {CMD_NOTE_ON,            3},
    {CMD_NOTE_OFF,           2},
    {CMD_SELECT_PRESET,      2},
    {CMD_SET_PARAM,          3},
    {CMD_SET_BPM,            3},
    {CMD_PLAY_CHORD,         3},
    {CMD_SET_OCTAVE,         2},
    {CMD_REQ_STATUS,         1},
    {CMD_LOOPER_CTL,         3},
    {CMD_SET_DRUM_PATTERN,   2},
    {CMD_ALL_NOTES_OFF,      1},
};

/*
 * I2C slave V2 receive callback — called from ISR context when master writes data
 * to this slave. Copy into a queue so the slave task handles commands in non-ISR context.
 */
static bool IRAM_ATTR s_on_recv_done(i2c_slave_dev_handle_t slave_handle,
                                      const i2c_slave_rx_done_event_data_t *evt_data,
                                      void *user_ctx)
{
    (void)slave_handle;
    (void)user_ctx;

    i2c_rx_event_t evt;
    uint32_t copy_len = I2C_SLAVE_RX_BUF_LEN;
    if (copy_len > I2C_SLAVE_RX_BUF_LEN) {
        copy_len = I2C_SLAVE_RX_BUF_LEN;
    }

    /* Quick memcpy — this runs in ISR context, keep it short */
    for (uint32_t i = 0; i < copy_len; i++) {
        evt.buf[i] = evt_data->buffer[i];
    }
    evt.len = copy_len;

    BaseType_t higher_prio_woken = pdFALSE;
    xQueueSendFromISR(s_rx_queue, &evt, &higher_prio_woken);
    portYIELD_FROM_ISR(higher_prio_woken);
    return true;
}

esp_err_t i2c_slave_c_init(void) {
    i2c_slave_config_t conf = {
        .i2c_port      = I2C_NUM_0,
        .sda_io_num    = PIN_I2C_SDA,
        .scl_io_num    = PIN_I2C_SCL,
        .clk_source    = I2C_CLK_SRC_DEFAULT,
        .send_buf_depth = 256,
        .slave_addr    = I2C_ADDR_AUDIO,  /* 0x0A */
        .addr_bit_len  = I2C_ADDR_BIT_LEN_7,
        .intr_priority = 0,
    };

    esp_err_t ret = i2c_new_slave_device(&conf, &s_slave_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I²C new slave device failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /* Register callback for received data (V1 driver: on_recv_done) */
    i2c_slave_event_callbacks_t cbs = {
        .on_recv_done = s_on_recv_done,
    };
    ret = i2c_slave_register_event_callbacks(s_slave_handle, &cbs, NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I²C register callbacks failed: %s", esp_err_to_name(ret));
        return ret;
    }

    s_rx_queue = xQueueCreate(4, sizeof(i2c_rx_event_t));
    if (s_rx_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create rx queue");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "I²C slave ready at address 0x%02X on IO%d/IO%d",
             I2C_ADDR_AUDIO, PIN_I2C_SDA, PIN_I2C_SCL);
    return ESP_OK;
}

static void handle_command(const uint8_t *data, size_t len) {
    if (len < 1) return;

    uint8_t cmd = data[0];

    /* Heartbeat/ping — silently ignore */
    if (cmd == 0xFF) {
        return;
    }

    for (size_t i = 0; i < sizeof(s_cmd_table) / sizeof(s_cmd_table[0]); i++) {
        if (s_cmd_table[i].cmd == cmd) {
            if (len < s_cmd_table[i].expected_len) {
                ESP_LOGW(TAG, "Cmd 0x%02X: short packet (%zu < %u)", cmd, len, s_cmd_table[i].expected_len);
                return;
            }
            switch (cmd) {
            case CMD_NOTE_ON:
                ESP_LOGI(TAG, "NOTE ON  note=%d  vel=%d", data[1], data[2]);
                break;
            case CMD_NOTE_OFF:
                ESP_LOGI(TAG, "NOTE OFF note=%d", data[1]);
                break;
            case CMD_SELECT_PRESET:
                ESP_LOGI(TAG, "SELECT_PRESET %d", data[1]);
                break;
            case CMD_SET_PARAM:
                ESP_LOGI(TAG, "SET_PARAM id=%d val=%d", data[1], data[2]);
                break;
            case CMD_SET_BPM:
                ESP_LOGI(TAG, "SET_BPM %d", (data[1] << 8) | data[2]);
                break;
            case CMD_PLAY_CHORD:
                ESP_LOGI(TAG, "PLAY_CHORD root=%d quality=%d", data[1], data[2]);
                break;
            case CMD_SET_OCTAVE:
                ESP_LOGI(TAG, "SET_OCTAVE %d", (int8_t)data[1]);
                break;
            case CMD_LOOPER_CTL:
                ESP_LOGI(TAG, "LOOPER track=%d action=%d", data[1], data[2]);
                break;
            case CMD_SET_DRUM_PATTERN:
                ESP_LOGI(TAG, "DRUM_PATTERN %d", data[1]);
                break;
            case CMD_ALL_NOTES_OFF:
                ESP_LOGI(TAG, "ALL_NOTES_OFF (panic)");
                break;
            case CMD_REQ_STATUS:
                ESP_LOGI(TAG, "REQ_STATUS");
                break;
            default:
                break;
            }
            return;
        }
    }
    ESP_LOGW(TAG, "Unknown command: 0x%02X", cmd);
}

void i2c_slave_c_task(void *pvParameters) {
    (void)pvParameters;

    ESP_LOGI(TAG, "Slave task started");

    for (;;) {
        i2c_rx_event_t evt;
        if (xQueueReceive(s_rx_queue, &evt, portMAX_DELAY) == pdTRUE) {
            handle_command(evt.buf, evt.len);
        }
    }
}