/*
 * bt_antenna_test.cpp — Bluedroid BLE antenna RSSI test (Pure ESP-IDF)
 *
 * Advertises a low-duty "MD7-ANT" beacon for phone RSSI measurement.
 */

#include "bt_antenna_test.h"
#include <string.h>
#include <stdio.h>
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"

static const char *TAG = "BT_ANT";

#define BEACON_NAME "MD7-ANT"

static esp_ble_adv_params_t s_adv_params = {};

/* ── GAP callback ─────────────────────────────── */
static void gap_cb(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
        if (param->adv_data_cmpl.status == ESP_BT_STATUS_SUCCESS) {
            esp_ble_gap_start_advertising(&s_adv_params);
        } else {
            ESP_LOGE(TAG, "adv data failed: %d", param->adv_data_cmpl.status);
        }
        break;
    case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
        if (param->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS) {
            printf("BLE: low-duty broadcast '%s' active\n", BEACON_NAME);
        } else {
            ESP_LOGE(TAG, "adv start failed: %d", param->adv_start_cmpl.status);
        }
        break;
    default:
        break;
    }
}

/* ── init ─────────────────────────────────────── */
void bt_antenna_test_init(void)
{
    esp_err_t ret;

    s_adv_params.adv_int_min = 0x640;  /* 1 second; units are 0.625 ms */
    s_adv_params.adv_int_max = 0x640;
    s_adv_params.adv_type = ADV_TYPE_NONCONN_IND;
    s_adv_params.own_addr_type = BLE_ADDR_TYPE_PUBLIC;
    s_adv_params.channel_map = ADV_CHNL_ALL;
    s_adv_params.adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY;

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
    esp_ble_gap_set_device_name(BEACON_NAME);
    esp_ble_adv_data_t adv = {};
    adv.set_scan_rsp = false;
    adv.include_name = true;
    adv.include_txpower = false;
    adv.flag = ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT;
    ret = esp_ble_gap_config_adv_data(&adv);
    if (ret) {
        ESP_LOGE(TAG, "adv config failed: %s", esp_err_to_name(ret));
    }
}
