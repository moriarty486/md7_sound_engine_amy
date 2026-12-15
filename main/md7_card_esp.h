/*
 * md7_card_esp.h — what md7_card.h needs from Board C.
 */
#pragma once

#include "md7_card.h"

#ifdef __cplusplus
extern "C" {
#endif

/** The card at /sdcard, for md7_card_init(). */
extern const md7_card_ops_t md7_card_esp_ops;

/** Called at the end of every sync, after Board C has reloaded: Board A's
 *  turn to refresh slot names and the kit. Empty until the tunnel (F3). */
void md7_card_board_a_reload(void);

#ifdef __cplusplus
}
#endif
