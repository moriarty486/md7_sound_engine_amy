/*
 * usb_update_mode.h — keep the Data port on the serial console for the updater
 *
 * Board C has one USB PHY.  Normally the OTG core owns it: either as the
 * USB-audio host or as the USB MIDI+HID device, and the USB-Serial-JTAG
 * console the web updater flashes is offline.  CMD_USB_UPDATE_MODE from
 * Board A parks the OTG roles for as long as the firmware page is open, so
 * the Data port shows the console the updater needs.
 *
 * The state is persisted (NVS) so it survives the updater's reset — including
 * Board A being reflashed and restarted while the firmware page is open, so
 * all serial ports stay visible for updating the other boards.  The saved
 * USB-audio / USB-MIDI roles are never modified: clearing it boots straight
 * back into the role the user had.  Board A clears it when the firmware page
 * closes; a power cycle also clears it (fresh start, normal USB role).
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Call once early in app_main, after nvs_flash_init().  Reads the flag and
 *  clears it when this boot is a power-on (power cycle = normal start). */
void usb_update_mode_init(void);

/** True while the Data port is parked in console (update) mode. */
bool usb_update_mode_active(void);

/** CMD_USB_UPDATE_MODE: persist the flag and restart Board C if it changed.
 *  Idempotent: a repeat of the current state does nothing. */
void usb_update_mode_set(bool enabled);

#ifdef __cplusplus
}
#endif
