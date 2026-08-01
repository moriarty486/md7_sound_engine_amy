/*
 * bt_rssi_test.cpp — BLE RSSI antenna test for Board C (ESP32-S3)
 *
 * Uses the NimBLE host stack.
 *
 *   ADV mode:  advertise "MD7-ANT" beacon → measure with a phone
 *   SCAN mode: passive scan, print every heard packet's RSSI → live
 *
 * Commands:  A = advertise, S = scan, X = stop, D = dump table
 */
#include "bt_rssi_test.h"

#include <string.h>
#include <stdio.h>
#include <stdint.h>

#include "esp_log.h"
#include "esp_nimble_hci.h"
#include "esp_heap_caps.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <Arduino.h>

static const char *TAG = "BT_RSSI";

#define BEACON_NAME "MD7-ANT"

/* ── Scan result table ─────────────────────────── */
#define MAX_SCAN_RESULTS 24

typedef struct {
    uint8_t addr[6];
    int8_t  rssi;
    char    name[24];
} scan_result_t;

static scan_result_t s_results[MAX_SCAN_RESULTS];
static int           s_result_count = 0;

static bool s_host_started = false;
static bool s_advertising  = false;
static bool s_scanning     = false;

/* ── Scan GAP event handler ────────────────────── */
static int scan_gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_DISC: {
        const struct ble_gap_disc_desc *d = &event->disc;

        char name[24] = "?";
        if (d->length_data > 0) {
            const uint8_t *p = d->data;
            uint8_t        rest = d->length_data;
            while (rest > 0) {
                uint8_t len = p[0];
                if (len == 0 || len + 1 > rest) break;
                uint8_t type = p[1];
                if (type == BLE_HS_ADV_TYPE_COMP_NAME ||
                    type == BLE_HS_ADV_TYPE_INCOMP_NAME) {
                    uint8_t n = len - 1;
                    if (n > sizeof(name) - 1) n = sizeof(name) - 1;
                    memcpy(name, &p[2], n);
                    name[n] = '\0';
                    break;
                }
                rest -= len + 1;
                p    += len + 1;
            }
        }

        char mac[18];
        snprintf(mac, sizeof(mac), "%02x:%02x:%02x:%02x:%02x:%02x",
                 d->addr.val[0], d->addr.val[1], d->addr.val[2],
                 d->addr.val[3], d->addr.val[4], d->addr.val[5]);

        printf("RSSI=%4d dBm  %-17s  %s\n", d->rssi, mac, name);

        if (s_result_count < MAX_SCAN_RESULTS) {
            memcpy(s_results[s_result_count].addr, d->addr.val, 6);
            s_results[s_result_count].rssi = d->rssi;
            snprintf(s_results[s_result_count].name, sizeof(s_results[s_result_count].name),
                     "%s", name);
            s_result_count++;
        }
        break;
    }
    case BLE_GAP_EVENT_DISC_COMPLETE:
        printf("SCAN: discovery complete (%d results)\n", s_result_count);
        s_scanning = false;
        break;
    default:
        break;
    }
    return 0;
}

static int adv_gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_ADV_COMPLETE:
        printf("ADV: advertisement cycle complete\n");
        break;
    default:
        break;
    }
    return 0;
}

static void dump_results(void)
{
    printf("── Scan results (%d) ──\n", s_result_count);
    for (int i = 0; i < s_result_count; i++) {
        printf("  %-24s  RSSI=%4d dBm\n", s_results[i].name, s_results[i].rssi);
    }
    printf("───────────────\n");
}

static void advertise_start(void)
{
    if (!s_host_started) return;

    if (s_scanning)  { ble_gap_disc_cancel(); s_scanning = false; }
    if (s_advertising) return;

    struct ble_hs_adv_fields fields;
    memset(&fields, 0, sizeof(fields));
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name  = (const uint8_t *)BEACON_NAME;
    fields.name_len = strlen(BEACON_NAME);
    fields.name_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) { ESP_LOGE(TAG, "adv_set_fields failed: %d", rc); return; }

    struct ble_gap_adv_params adv_params;
    memset(&adv_params, 0, sizeof(adv_params));
    adv_params.conn_mode = BLE_GAP_CONN_MODE_NON;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

    rc = ble_gap_adv_start(0, NULL, BLE_HS_FOREVER, &adv_params, adv_gap_event, NULL);
    if (rc != 0) { ESP_LOGE(TAG, "adv_start failed: %d", rc); return; }
    s_advertising = true;
    printf("ADV: advertising as '%s' — measure RSSI with a phone app\n", BEACON_NAME);
}

static void scan_start(void)
{
    if (!s_host_started) return;

    if (s_advertising) { ble_gap_adv_stop(); s_advertising = false; }
    if (s_scanning) return;

    s_result_count = 0;

    struct ble_gap_disc_params disc_params;
    memset(&disc_params, 0, sizeof(disc_params));
    disc_params.filter_duplicates = 0;
    disc_params.passive = 1;

    int rc = ble_gap_disc(0, BLE_HS_FOREVER, &disc_params, scan_gap_event, NULL);
    if (rc != 0) { ESP_LOGE(TAG, "disc start failed: %d", rc); return; }
    s_scanning = true;
    printf("SCAN: listening — place a BLE source at fixed distances\n");
}

void bt_rssi_test_stop(void)
{
    if (s_scanning)     { ble_gap_disc_cancel(); s_scanning = false; }
    if (s_advertising)  { ble_gap_adv_stop();    s_advertising = false; }
    printf("BT: stopped\n");
}

static void host_task(void *param)
{
    (void)param;
    nimble_port_run();
}

/* BLE init on an internal-RAM stack — the Arduino loopTask stack may live
 * in PSRAM, and esp_bt_controller_init() does cache-disabled flash access
 * that crashes on a PSRAM stack. */
#define BT_INIT_STACK_WORDS 4096   /* 16 KB */
static StackType_t  *s_bt_init_stack = NULL;
static StaticTask_t *s_bt_init_tcb   = NULL;

static void bt_ble_init_task(void *param)
{
    (void)param;

    int rc = nimble_port_init();
    if (rc != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed: %d", rc);
        vTaskDelete(NULL);
        return;
    }

    ble_svc_gap_init();
    nimble_port_freertos_init(host_task);
    s_host_started = true;

    printf("\n── BLE RSSI antenna test ──\n");
    printf("Commands: A=advertise  S=scan  X=stop  D=dump\n");

    advertise_start();
    vTaskDelete(NULL);
}

void bt_rssi_test_init(void)
{
    if (s_bt_init_stack == NULL) {
        s_bt_init_stack = (StackType_t *)heap_caps_malloc(
            BT_INIT_STACK_WORDS * sizeof(StackType_t),
            MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        s_bt_init_tcb = (StaticTask_t *)heap_caps_malloc(
            sizeof(StaticTask_t),
            MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    if (s_bt_init_stack == NULL || s_bt_init_tcb == NULL) {
        ESP_LOGE(TAG, "No internal RAM for BLE init task");
        return;
    }

    xTaskCreateStaticPinnedToCore(bt_ble_init_task, "bt_init",
                                  BT_INIT_STACK_WORDS, NULL, 5,
                                  s_bt_init_stack, s_bt_init_tcb, 1);
}

void bt_rssi_test_poll(void)
{
    while (Serial.available() > 0) {
        char c = Serial.read();
        switch (c) {
        case 'A':
        case 'a': advertise_start(); break;
        case 'S':
        case 's': scan_start(); break;
        case 'X':
        case 'x': bt_rssi_test_stop(); break;
        case 'D':
        case 'd': dump_results(); break;
        default: break;
        }
    }
}
