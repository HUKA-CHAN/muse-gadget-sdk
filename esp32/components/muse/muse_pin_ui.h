/* Boot PIN lock screens (muse_pin.h): a full-screen top-layer card with
 * a numeric keypad, shown while locked, at first-boot setup, and for
 * Settings > PIN lock (change / turn off, current PIN first). */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Once, from muse_ui.c after the other top-layer cards. w/h: panel px;
 * round: the keypad is kept inside the inscribed square. */
void muse_pin_ui_build(int w, int h, bool round);

/* Every UI tick: shows/hides the card with the lock state, counts a
 * wrong-entry wait down. */
void muse_pin_ui_tick(void);

/* Settings > PIN lock was tapped (already unlocked): change / turn off,
 * or turn on when the lock is off. */
void muse_pin_ui_open_settings(void);

/* The card is up (locked, setup, or a settings flow). */
bool muse_pin_ui_covering(void);

#ifdef __cplusplus
}
#endif
