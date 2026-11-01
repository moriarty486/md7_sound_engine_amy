/*
 * bt_antenna_test.h — Bluedroid BLE antenna test (Pure ESP-IDF)
 */
#pragma once

#include <stdbool.h>
#include "esp_gap_ble_api.h"

#ifdef __cplusplus
extern "C" {
#endif

void bt_antenna_test_init(void);
/** Same as init(), but a no-op when the stack is already up. */
void bt_antenna_test_init_once(void);
bool bt_antenna_test_stack_up(void);
/** Stop the RSSI beacon so the MIDI/HID stack can own the advertiser. */
void bt_antenna_test_stop_adv(void);
bool bt_antenna_test_adv_running(void);
/** Tap GAP events (single-callback limitation) and mirror the beacon state. */
void bt_antenna_test_set_gap_hook(void (*fn)(esp_gap_ble_cb_event_t,
                                             esp_ble_gap_cb_param_t *));
void bt_antenna_test_set_adv_running(bool running);

#ifdef __cplusplus
}
#endif
