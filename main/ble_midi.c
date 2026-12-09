/*
 * ble_midi.c — BLE-MIDI and BLE-HID (mouse) GATT services on Board C
 *
 * One GATTS application carries both services:
 *   - BLE-MIDI  service 03B80E5A-EDE8-4B33-A751-6CE34EC4C700
 *               char    7772E5DB-3868-4112-A1A9-F2669D106BF3 (write, notify)
 *   - HID       0x1812 with HID Information / Report Map / Control Point /
 *               Protocol Mode / Input Report (mouse, see hid_mouse_desc.h)
 *
 * Why HID as well: the MIDI/USB page turns M0/M1 into a scroll wheel or
 * trackpad for a PC. That needs a HID mouse, and the same advertisement lets
 * a PC find it; a MIDI host finds the MIDI service instead.
 *
 * The beacon in bt_antenna_test owns the BT stack and the single GAP
 * callback; this module taps its events (bt_antenna_test_set_gap_hook) and
 * suspends the beacon while it is advertising.
 */
#include "ble_midi.h"
#include "bt_antenna_test.h"
#include "hid_mouse_desc.h"
#include "midi_in.h"
#include "midi_in_parse.h"

#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "esp_gatt_common_api.h"
#include "esp_gatts_api.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "BLE_MIDI";

#define GATTS_APP_ID        0x4D37
#define SERVICE_INST_MIDI   "MD7_MIDI"

static const char *DEVICE_NAME = "MD-7 MIDI";

/* ── UUIDs ─────────────────────────────────────── */
static const uint8_t s_svc_midi_uuid[16] = {
    0xC7, 0x00, 0xC4, 0x4E, 0xE3, 0x6C, 0x51, 0xA7,
    0x33, 0x4B, 0xE8, 0xED, 0x5A, 0x0E, 0xB8, 0x03,
};  /* 03B80E5A-EDE8-4B33-A751-6CE34EC4C700 */
static const uint8_t s_chr_midi_uuid[16] = {
    0xF3, 0x6B, 0x10, 0x9D, 0x66, 0xF2, 0xA9, 0xA1,
    0x12, 0x41, 0x68, 0x38, 0xDB, 0xE5, 0x72, 0x77,
};  /* 7772E5DB-3868-4112-A1A9-F2669D106BF3 */

static const uint16_t s_uuid_prim_service  = ESP_GATT_UUID_PRI_SERVICE;
static const uint16_t s_uuid_char_declare  = ESP_GATT_UUID_CHAR_DECLARE;
static const uint16_t s_uuid_cccd          = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
static const uint16_t s_uuid_report_ref    = ESP_GATT_UUID_RPT_REF_DESCR;

static const uint16_t s_svc_hid_uuid       = ESP_GATT_UUID_HID_SVC;
static const uint16_t s_chr_hid_info       = ESP_GATT_UUID_HID_INFORMATION;
static const uint16_t s_chr_hid_rep_map    = ESP_GATT_UUID_HID_REPORT_MAP;
static const uint16_t s_chr_hid_ctrl_pt    = ESP_GATT_UUID_HID_CONTROL_POINT;
static const uint16_t s_chr_hid_proto_mode = ESP_GATT_UUID_HID_PROTO_MODE;
static const uint16_t s_chr_hid_report     = ESP_GATT_UUID_HID_REPORT;

/* Characteristic declarations: Bluedroid writes the properties byte, the
 * (patched-in) value handle and the value's UUID here, so the buffer must hold
 * 1 + 2 + 16 bytes for the 128-bit characteristic and 1 + 2 + 2 for the
 * 16-bit ones. A 1-byte buffer makes create_attr_tab() fail with
 * ESP_GATT_ERROR. */
static uint8_t s_decl_128[19] = { ESP_GATT_CHAR_PROP_BIT_READ |
                                  ESP_GATT_CHAR_PROP_BIT_WRITE_NR |
                                  ESP_GATT_CHAR_PROP_BIT_NOTIFY };
static uint8_t s_decl_read[5] = { ESP_GATT_CHAR_PROP_BIT_READ };
static uint8_t s_decl_wn[5]   = { ESP_GATT_CHAR_PROP_BIT_WRITE_NR };
static uint8_t s_decl_rwn[5]  = { ESP_GATT_CHAR_PROP_BIT_READ |
                                  ESP_GATT_CHAR_PROP_BIT_WRITE_NR };
static uint8_t s_decl_rn[5]   = { ESP_GATT_CHAR_PROP_BIT_READ |
                                  ESP_GATT_CHAR_PROP_BIT_NOTIFY };

/* HID Information: bcdHID 1.11, country 0, flags = normally connectable. */
static uint8_t s_hid_info[4] = { 0x11, 0x01, 0x00, 0x02 };
/* Protocol Mode: 1 = Report protocol. */
static uint8_t s_hid_proto_mode[1] = { 0x01 };
/* Report Reference: report id 1, type 1 (input). */
static uint8_t s_hid_report_ref[2] = { 0x01, 0x01 };
static uint8_t s_cccd_zero[2] = { 0x00, 0x00 };
static uint8_t s_midi_cccd[2] = { 0x00, 0x00 };
static uint8_t s_hid_cccd[2] = { 0x00, 0x00 };

/* ── Attribute tables ────────────────────────────
 * One table per service: Bluedroid's create_attr_tab() accepts exactly one
 * primary service per call ("Each service table can only created one primary
 * service"), so MIDI and HID are registered as two tables with inst ids 0/1. */
enum {
    IDX_MIDI_SVC = 0,
    IDX_MIDI_CHAR,
    IDX_MIDI_VAL,
    IDX_MIDI_CCCD,
    MIDI_ATTR_COUNT,
};

enum {
    IDX_HID_SVC = 0,
    IDX_HID_INFO_CHAR,
    IDX_HID_INFO_VAL,
    IDX_HID_MAP_CHAR,
    IDX_HID_MAP_VAL,
    IDX_HID_CTRL_CHAR,
    IDX_HID_CTRL_VAL,
    IDX_HID_PROTO_CHAR,
    IDX_HID_PROTO_VAL,
    IDX_HID_REPORT_CHAR,
    IDX_HID_REPORT_VAL,
    IDX_HID_REPORT_REF,
    IDX_HID_REPORT_CCCD,
    HID_ATTR_COUNT,
};

#define PERM_R      ESP_GATT_PERM_READ
#define PERM_RW     (ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE)
#define PERM_WR_NR  ESP_GATT_PERM_WRITE

static esp_gatts_attr_db_t s_midi_tab[MIDI_ATTR_COUNT] = {
    [IDX_MIDI_SVC] = { { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_uuid_prim_service, PERM_R,
          ESP_UUID_LEN_128, ESP_UUID_LEN_128, (uint8_t *)s_svc_midi_uuid } },
    [IDX_MIDI_CHAR] = { { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_uuid_char_declare, PERM_R,
          sizeof(s_decl_128), sizeof(uint8_t), s_decl_128 } },
    [IDX_MIDI_VAL] = { { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_128, (uint8_t *)s_chr_midi_uuid, PERM_RW,
          ESP_GATT_MAX_ATTR_LEN, 0, NULL } },
    [IDX_MIDI_CCCD] = { { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_uuid_cccd, PERM_RW,
          sizeof(uint16_t), sizeof(uint16_t), s_midi_cccd } },
};

static esp_gatts_attr_db_t s_hid_tab[HID_ATTR_COUNT] = {
    [IDX_HID_SVC] = { { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_uuid_prim_service, PERM_R,
          sizeof(uint16_t), sizeof(uint16_t), (uint8_t *)&s_svc_hid_uuid } },
    [IDX_HID_INFO_CHAR] = { { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_uuid_char_declare, PERM_R,
          sizeof(s_decl_read), sizeof(uint8_t), s_decl_read } },
    [IDX_HID_INFO_VAL] = { { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_chr_hid_info, PERM_R,
          sizeof(s_hid_info), sizeof(s_hid_info), s_hid_info } },
    [IDX_HID_MAP_CHAR] = { { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_uuid_char_declare, PERM_R,
          sizeof(s_decl_read), sizeof(uint8_t), s_decl_read } },
    [IDX_HID_MAP_VAL] = { { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_chr_hid_rep_map, PERM_R,
          sizeof(hid_mouse_report_desc), sizeof(hid_mouse_report_desc),
          (uint8_t *)hid_mouse_report_desc } },
    [IDX_HID_CTRL_CHAR] = { { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_uuid_char_declare, PERM_R,
          sizeof(s_decl_wn), sizeof(uint8_t), s_decl_wn } },
    [IDX_HID_CTRL_VAL] = { { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_chr_hid_ctrl_pt, PERM_WR_NR,
          sizeof(uint8_t), 0, NULL } },
    [IDX_HID_PROTO_CHAR] = { { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_uuid_char_declare, PERM_R,
          sizeof(s_decl_rwn), sizeof(uint8_t), s_decl_rwn } },
    [IDX_HID_PROTO_VAL] = { { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_chr_hid_proto_mode, PERM_RW,
          sizeof(s_hid_proto_mode), sizeof(s_hid_proto_mode),
          s_hid_proto_mode } },
    [IDX_HID_REPORT_CHAR] = { { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_uuid_char_declare, PERM_R,
          sizeof(s_decl_rn), sizeof(uint8_t), s_decl_rn } },
    [IDX_HID_REPORT_VAL] = { { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_chr_hid_report, PERM_R,
          8, 0, NULL } },
    [IDX_HID_REPORT_REF] = { { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_uuid_report_ref, PERM_R,
          sizeof(s_hid_report_ref), sizeof(s_hid_report_ref),
          s_hid_report_ref } },
    [IDX_HID_REPORT_CCCD] = { { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_uuid_cccd, PERM_RW,
          sizeof(uint16_t), sizeof(uint16_t), s_hid_cccd } },
};

/* ── State ─────────────────────────────────────── */
static esp_gatt_if_t s_gatts_if;
static uint16_t s_midi_handles[MIDI_ATTR_COUNT];
static uint16_t s_hid_handles[HID_ATTR_COUNT];
static uint16_t s_conn_id = 0xFFFF;
static bool     s_service_ready;
static bool     s_midi_ready;
static bool     s_hid_ready;

static atomic_bool s_midi_on;
static atomic_bool s_hid_on;
static atomic_bool s_connected;
static atomic_bool s_advertising;

/* Advertising is wanted as soon as either transport is on, but the tables are
 * created asynchronously — so remember the request and honour it when the
 * service table reports ready. */
static bool     s_want_adv;

static void configure_advertising(void);

static void maybe_start_adv(void)
{
    if (!s_want_adv || !s_service_ready) return;
    if (atomic_load(&s_advertising)) return;
    bt_antenna_test_stop_adv();
    configure_advertising();
}


static bool s_adv_data_done;
static bool s_scan_rsp_done;

/* Bring-up diagnostics, reported to Board A in the status frame:
 * stage 0 = init not reached, 1 = GATTS callback registered, 2 = app
 * registered, 3 = attribute table created, 4 = advertising requested,
 * 5 = advertising running.  err = last esp_err_t / GATT status. */
static atomic_uint s_stage;
static atomic_uint s_err;

void ble_midi_get_diag(uint8_t *stage, uint8_t *err)
{
    if (stage) *stage = (uint8_t)atomic_load(&s_stage);
    if (err) *err = (uint8_t)atomic_load(&s_err);
}

/* BLE-MIDI timestamps are 13-bit milliseconds. */
static uint16_t ble_midi_ts(void)
{
    return (uint16_t)((esp_timer_get_time() / 1000) & 0x1FFF);
}

/* ── Advertising ───────────────────────────────── */
static void start_advertising(void)
{
    if (!s_adv_data_done || !s_scan_rsp_done) return;
    if (atomic_load(&s_connected)) return;

    atomic_store(&s_stage, 4);
    esp_ble_adv_params_t params = {
        .adv_int_min = 0x50,          /* 50 ms */
        .adv_int_max = 0x80,          /* 80 ms */
        .adv_type = ADV_TYPE_IND,     /* connectable, undirected */
        .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
        .channel_map = ADV_CHNL_ALL,
        .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
    };
    esp_err_t err = esp_ble_gap_start_advertising(&params);
    if (err != ESP_OK) {
        atomic_store(&s_err, (unsigned)err);
        ESP_LOGE(TAG, "adv start failed: %s", esp_err_to_name(err));
    }
}

static void configure_advertising(void)
{
    /* flags + 128-bit MIDI UUID + 16-bit HID UUID + appearance (mouse) =
     * exactly the 31-byte advertisement limit. Name goes in the scan
     * response. */
    static const uint8_t adv[] = {
        0x02, 0x01, 0x06,                       /* flags: LE general, no BR/EDR */
        0x07, 0x07,                             /* 128-bit service UUID list  */
        0xC7, 0x00, 0xC4, 0x4E, 0xE3, 0x6C, 0x51, 0xA7,
        0x33, 0x4B, 0xE8, 0xED, 0x5A, 0x0E, 0xB8, 0x03,
        0x03, 0x03, 0x12, 0x18,                 /* 16-bit: HID service        */
        0x03, 0x19, 0xC2, 0x03,                 /* appearance: mouse          */
    };
    static const uint8_t scan_rsp[] = {
        0x0C, 0x09, 'M', 'D', '-', '7', ' ', 'M', 'I', 'D', 'I', ' ', 'H',
    };

    s_adv_data_done = false;
    s_scan_rsp_done = false;
    esp_ble_gap_config_adv_data_raw((uint8_t *)adv, sizeof(adv));
    esp_ble_gap_config_scan_rsp_data_raw((uint8_t *)scan_rsp,
                                         sizeof(scan_rsp));
}

static void stop_advertising(void)
{
    if (atomic_load(&s_advertising)) {
        esp_ble_gap_stop_advertising();
        atomic_store(&s_advertising, false);
    }
}

/* ── GAP events (tapped from bt_antenna_test) ──── */
static void gap_hook(esp_gap_ble_cb_event_t event,
                     esp_ble_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT:
        s_adv_data_done = true;
        start_advertising();
        break;
    case ESP_GAP_BLE_SCAN_RSP_DATA_RAW_SET_COMPLETE_EVT:
        s_scan_rsp_done = true;
        start_advertising();
        break;
    case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
        if (param->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS) {
            atomic_store(&s_advertising, true);
            atomic_store(&s_stage, 5);
            ESP_LOGI(TAG, "advertising as '%s'", DEVICE_NAME);
        }
        break;
    case ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT:
        atomic_store(&s_advertising, false);
        break;
    default:
        break;
    }
    (void)param;
}

/* ── GATTS events ──────────────────────────────── */
static void send_midi_notify(const uint8_t *data, size_t len)
{
    if (s_conn_id == 0xFFFF) return;
    if ((s_midi_cccd[0] & 0x01) == 0) return;   /* client did not subscribe */
    esp_ble_gatts_send_indicate(s_gatts_if, s_conn_id, s_midi_handles[IDX_MIDI_VAL],
                                (uint16_t)len, (uint8_t *)data, false);
}

static void gatts_cb(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if,
                     esp_ble_gatts_cb_param_t *param)
{
    switch (event) {
    case ESP_GATTS_REG_EVT:
        s_gatts_if = gatts_if;
        esp_ble_gap_set_device_name(DEVICE_NAME);
        esp_ble_gatts_create_attr_tab(s_midi_tab, gatts_if, MIDI_ATTR_COUNT, 0);
        esp_ble_gatts_create_attr_tab(s_hid_tab, gatts_if, HID_ATTR_COUNT, 1);
        break;

    case ESP_GATTS_CREAT_ATTR_TAB_EVT: {
        if (param->add_attr_tab.status != ESP_GATT_OK) {
            atomic_store(&s_err, (unsigned)param->add_attr_tab.status);
            ESP_LOGE(TAG, "attr table %u failed: %d",
                     param->add_attr_tab.svc_inst_id,
                     param->add_attr_tab.status);
            break;
        }
        if (param->add_attr_tab.svc_inst_id == 0 &&
            param->add_attr_tab.num_handle == MIDI_ATTR_COUNT) {
            memcpy(s_midi_handles, param->add_attr_tab.handles,
                   sizeof(s_midi_handles));
            esp_ble_gatts_start_service(s_midi_handles[IDX_MIDI_SVC]);
            s_midi_ready = true;
        } else {
            memcpy(s_hid_handles, param->add_attr_tab.handles,
                   sizeof(s_hid_handles));
            esp_ble_gatts_start_service(s_hid_handles[IDX_HID_SVC]);
            s_hid_ready = true;
        }
        if (s_midi_ready && s_hid_ready) {
            s_service_ready = true;
            atomic_store(&s_stage, 3);
            atomic_store(&s_err, 0);
            ESP_LOGI(TAG, "services ready (midi=%u hid=%u)",
                     s_midi_handles[IDX_MIDI_VAL],
                     s_hid_handles[IDX_HID_REPORT_VAL]);
            maybe_start_adv();
        }
        break;
    }

    case ESP_GATTS_CONNECT_EVT:
        s_conn_id = param->connect.conn_id;
        atomic_store(&s_connected, true);
        /* One host at a time: stop advertising while connected. */
        stop_advertising();
        ESP_LOGI(TAG, "host connected");
        break;

    case ESP_GATTS_DISCONNECT_EVT:
        s_conn_id = 0xFFFF;
        atomic_store(&s_connected, false);
        s_midi_cccd[0] = s_midi_cccd[1] = 0;
        s_hid_cccd[0] = s_hid_cccd[1] = 0;
        if (atomic_load(&s_midi_on) || atomic_load(&s_hid_on)) {
            start_advertising();
        }
        ESP_LOGI(TAG, "host disconnected");
        break;

    case ESP_GATTS_WRITE_EVT: {
        uint16_t h = param->write.handle;
        if (h == s_midi_handles[IDX_MIDI_VAL]) {
            /* MIDI from the host (BLE-MIDI packet); midi_in parses it. */
            midi_in_ble_packet(param->write.value, param->write.len);
        } else if (h == s_midi_handles[IDX_MIDI_CCCD] && param->write.len == 2) {
            s_midi_cccd[0] = param->write.value[0];
            s_midi_cccd[1] = param->write.value[1];
        } else if (h == s_hid_handles[IDX_HID_REPORT_CCCD] &&
                   param->write.len == 2) {
            s_hid_cccd[0] = param->write.value[0];
            s_hid_cccd[1] = param->write.value[1];
        }
        if (param->write.need_rsp) {
            esp_ble_gatts_send_response(gatts_if, param->write.conn_id,
                                        param->write.trans_id, ESP_GATT_OK,
                                        NULL);
        }
        break;
    }

    default:
        break;
    }
}

/* ── API ───────────────────────────────────────── */
esp_err_t ble_midi_init(void)
{
    bt_antenna_test_init_once();
    if (!bt_antenna_test_stack_up()) {
        ESP_LOGE(TAG, "BT stack unavailable");
        return ESP_FAIL;
    }
    bt_antenna_test_set_gap_hook(gap_hook);

    esp_err_t err = esp_ble_gatts_register_callback(gatts_cb);
    if (err != ESP_OK) {
        atomic_store(&s_err, (unsigned)err);
        return err;
    }
    atomic_store(&s_stage, 1);
    err = esp_ble_gatts_app_register(GATTS_APP_ID);
    if (err != ESP_OK) {
        atomic_store(&s_err, (unsigned)err);
        return err;
    }
    atomic_store(&s_stage, 2);
    /* Latency matters more than throughput for notes. */
    esp_ble_gatt_set_local_mtu(185);
    return ESP_OK;
}

esp_err_t ble_midi_set_enabled(bool enabled)
{
    atomic_store(&s_midi_on, enabled);
    if (!enabled) {
        s_want_adv = atomic_load(&s_hid_on);
        if (!s_want_adv) stop_advertising();
        return ESP_OK;
    }
    s_want_adv = true;
    maybe_start_adv();
    return s_service_ready ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t ble_hid_set_enabled(bool enabled)
{
    atomic_store(&s_hid_on, enabled);
    if (!enabled) {
        s_want_adv = atomic_load(&s_midi_on);
        if (!s_want_adv) stop_advertising();
        return ESP_OK;
    }
    s_want_adv = true;
    maybe_start_adv();
    return s_service_ready ? ESP_OK : ESP_ERR_INVALID_STATE;
}

bool ble_midi_is_enabled(void)     { return atomic_load(&s_midi_on); }
bool ble_hid_is_enabled(void)      { return atomic_load(&s_hid_on); }
bool ble_midi_is_connected(void)   { return atomic_load(&s_connected); }
bool ble_midi_is_advertising(void) { return atomic_load(&s_advertising); }

void ble_midi_send(const uint8_t *msg, size_t len)
{
    if (!atomic_load(&s_midi_on) || len == 0 || len > 3) return;
    uint16_t ts = ble_midi_ts();
    uint8_t pkt[5];
    pkt[0] = 0x80 | (uint8_t)((ts >> 7) & 0x3F);   /* header: timestamp high */
    pkt[1] = 0x80 | (uint8_t)(ts & 0x7F);          /* timestamp low          */
    memcpy(&pkt[2], msg, len);
    send_midi_notify(pkt, len + 2);
}

void ble_midi_send_bytes(const uint8_t *msg, size_t len)
{
    if (!atomic_load(&s_midi_on)) return;
    uint8_t pkt[20];   /* fits the default 23-byte ATT MTU */
    size_t n = ble_midi_pack(ble_midi_ts(), msg, len, pkt, sizeof(pkt));
    if (n) send_midi_notify(pkt, n);
}

bool ble_hid_send_report(uint8_t buttons, int8_t x, int8_t y, int8_t wheel,
                         int8_t pan)
{
    if (!atomic_load(&s_hid_on) || s_conn_id == 0xFFFF) return false;
    if ((s_hid_cccd[0] & 0x01) == 0) return false;
    uint8_t report[5] = { buttons, (uint8_t)x, (uint8_t)y,
                          (uint8_t)wheel, (uint8_t)pan };
    return esp_ble_gatts_send_indicate(s_gatts_if, s_conn_id,
                                       s_hid_handles[IDX_HID_REPORT_VAL],
                                       sizeof(report), report, false) ==
           ESP_OK;
}
