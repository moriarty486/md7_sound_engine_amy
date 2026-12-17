/*
 * sd_card_detect.h — SD card socket detect switch (Board C IO8)
 *
 * PIN_SD_DET is the microSD socket's card-detect contact.  It is used as a
 * GPIO edge interrupt: inserting a card mounts it and reloads
 * load_info.json, removing it stops streams and unmounts, and either way
 * Board A is told (CMD_SD_STATUS) so its SD browsers refresh.
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/** Install the card-detect interrupt and start its task.
 *  Call once after the boot mount and load_info_restore(). */
void sd_card_detect_start(void);

#ifdef __cplusplus
}
#endif
