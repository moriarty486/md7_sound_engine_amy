/*
 * bt_antenna_test.cpp — Bluedroid BLE antenna RSSI test (Pure ESP-IDF)
 *
 * Advertises "MD7-ANT" beacon for phone RSSI measurement.
 * Serial: A=advertise, S=scan, X=stop
 */

#include "bt_antenna_test.h"
#include <string.h>
#include <stdio.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "esp_bt_device.h"

static const char *TAG = "BT_ANT";

#define BEACON_NAME "MD7-ANT"

/* ── state ────────────────────────────────────── */
static bool s_ready = false;

/* ── GAP callback ─────────────────────────────── */
static void gap_cb(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
        if (param->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS)
            printf("BLE: advertising '%s' — measure RSSI with phone\n", BEACON_NAME);
        else
            ESP_LOGE(TAG, "adv start failed: %d", param->adv_start_cmpl.status);
        break;
    case ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT:
        printf("BLE: advertising stopped\n");
        break;
    case ESP_GAP_BLE_SCAN_RESULT_EVT:
        printf("RSSI %4d dBm  %02x:%02x:%02x:%02x:%02x:%02x\n",
               param->scan_rst.rssi,
               param->scan_rst.bda[0], param->scan_rst.bda[1],
               param->scan_rst.bda[2], param->scan_rst.bda[3],
               param->scan_rst.bda[4], param->scan_rst.bda[5]);
        break;
    default:
        break;
    }
}

/* ── start/stop helpers ───────────────────────── */
static void start_advertise(void) {
    if (!s_ready) return;
    esp_ble_adv_params_t p = {
        .adv_int_min  = 0x20, .adv_int_max = 0x40,
        .adv_type     = ADV_TYPE_NONCONN_IND,
        .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
        .channel_map  = ADV_CHNL_ALL,
        .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
    };
    esp_ble_gap_start_advertising(&p);
}

static void start_scan(void) {
    if (!s_ready) return;
    esp_ble_gap_stop_advertising();
    esp_ble_scan_params_t p = {
        .scan_type       = BLE_SCAN_TYPE_PASSIVE,
        .own_addr_type   = BLE_ADDR_TYPE_PUBLIC,
        .scan_filter_policy = BLE_SCAN_FILTER_ALLOW_ALL,
        .scan_interval   = 0x50, .scan_window = 0x30,
        .scan_duplicate  = BLE_SCAN_DUPLICATE_DISABLE,
    };
    esp_ble_gap_set_scan_params(&p);
    esp_ble_gap_start_scanning(0);
}

static void stop_ble(void) {
    if (!s_ready) return;
    esp_ble_gap_stop_advertising();
    esp_ble_gap_stop_scanning();
    printf("BLE: stopped\n");
}

/* ── serial command task ──────────────────────── */
static void serial_task(void *param) {
    (void)param;
    printf("\n── BLE antenna test (Bluedroid) ──\n");
    printf("  A = advertise   S = scan   X = stop\n\n");

    char buf[4];
    while (1) {
        int n = read(STDIN_FILENO, buf, sizeof(buf) - 1);
        if (n > 0) {
            buf[n] = 0;
            for (int i = 0; i < n; i++) {
                switch (buf[i]) {
                case 'A': case 'a': start_advertise(); break;
                case 'S': case 's': start_scan();      break;
                case 'X': case 'x': stop_ble();        break;
                default: break;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* ── init ─────────────────────────────────────── */
void bt_antenna_test_init(void)
{
    esp_err_t ret;

    /* NVS */
    ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* Release Classic BT */
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));

    /* Init controller */
    esp_bt_controller_config_t ctrl = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ret = esp_bt_controller_init(&ctrl);
    if (ret) { ESP_LOGE(TAG, "ctrl init fail: %s", esp_err_to_name(ret)); return; }

    ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
    if (ret) { ESP_LOGE(TAG, "ctrl enable fail: %s", esp_err_to_name(ret)); return; }

    /* Init Bluedroid */
    esp_bluedroid_config_t bd = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    ret = esp_bluedroid_init_with_cfg(&bd);
    if (ret) { ESP_LOGE(TAG, "bluedroid init fail: %s", esp_err_to_name(ret)); return; }

    ret = esp_bluedroid_enable();
    if (ret) { ESP_LOGE(TAG, "bluedroid enable fail: %s", esp_err_to_name(ret)); return; }

    /* Register GAP */
    ret = esp_ble_gap_register_callback(gap_cb);
    if (ret) { ESP_LOGE(TAG, "gap reg fail: %s", esp_err_to_name(ret)); return; }

    /* Device name + adv data */
    esp_bt_dev_set_device_name(BEACON_NAME);
    esp_ble_adv_data_t adv = {
        .set_scan_rsp = false,
        .include_name = true,
        .include_txpower = true,
        .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
    };
    esp_ble_gap_config_adv_data(&adv);

    s_ready = true;

    /* Start serial command task */
    xTaskCreate(serial_task, "bt_serial", 3072, NULL, 3, NULL);

    /* Start advertising immediately */
    start_advertise();
}
