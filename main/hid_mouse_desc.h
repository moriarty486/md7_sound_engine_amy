/*
 * hid_mouse_desc.h — HID report descriptor for the knob-as-mouse feature
 *
 * Shared by the USB (usb_midi_dev.c) and BLE (ble_midi.c) HID transports so
 * both present the identical device to the host: 5 buttons, relative X/Y,
 * wheel and AC Pan (horizontal scroll).
 *
 * Report layout (5 bytes): [buttons][x][y][wheel][pan]
 */
#pragma once

#include <stdint.h>

static const uint8_t hid_mouse_report_desc[] = {
    0x05, 0x01,        /* Usage Page (Generic Desktop)        */
    0x09, 0x02,        /* Usage (Mouse)                       */
    0xA1, 0x01,        /* Collection (Application)            */
    0x09, 0x01,        /*   Usage (Pointer)                   */
    0xA1, 0x00,        /*   Collection (Physical)             */
    0x05, 0x09,        /*     Usage Page (Button)             */
    0x19, 0x01,        /*     Usage Minimum (1)               */
    0x29, 0x05,        /*     Usage Maximum (5)               */
    0x15, 0x00,        /*     Logical Minimum (0)             */
    0x25, 0x01,        /*     Logical Maximum (1)             */
    0x95, 0x05,        /*     Report Count (5)                */
    0x75, 0x01,        /*     Report Size (1)                 */
    0x81, 0x02,        /*     Input (Data,Var,Abs)            */
    0x95, 0x01,        /*     Report Count (1)                */
    0x75, 0x03,        /*     Report Size (3)                 */
    0x81, 0x01,        /*     Input (Const) — button padding  */
    0x05, 0x01,        /*     Usage Page (Generic Desktop)    */
    0x09, 0x30,        /*     Usage (X)                       */
    0x09, 0x31,        /*     Usage (Y)                       */
    0x09, 0x38,        /*     Usage (Wheel)                   */
    0x15, 0x81,        /*     Logical Minimum (-127)          */
    0x25, 0x7F,        /*     Logical Maximum (127)           */
    0x75, 0x08,        /*     Report Size (8)                 */
    0x95, 0x03,        /*     Report Count (3)                */
    0x81, 0x06,        /*     Input (Data,Var,Rel)            */
    0x05, 0x0C,        /*     Usage Page (Consumer)           */
    0x0A, 0x38, 0x02,  /*     Usage (AC Pan)                  */
    0x15, 0x81,        /*     Logical Minimum (-127)          */
    0x25, 0x7F,        /*     Logical Maximum (127)           */
    0x75, 0x08,        /*     Report Size (8)                 */
    0x95, 0x01,        /*     Report Count (1)                */
    0x81, 0x06,        /*     Input (Data,Var,Rel)            */
    0xC0,              /*   End Collection                    */
    0xC0,              /* End Collection                      */
};
