/* Boot PIN lock (owner request 2026-12-15): a 6-digit PIN entered on the
 * touch panel at power-on. Until it is entered (or set, on first boot)
 * the gadget is locked: no voice turns, no device.speak (reminders
 * included, nothing queued), no display/camera/face commands, no
 * firmware.update, no settings. Only device.health, device.power_off,
 * device.restart and device.discover pass the gate in noise_control.cpp.
 * There is deliberately no idle re-lock (a separate, later question).
 *
 * The PIN itself is never stored, sent or logged: NVS holds a random
 * 16-byte salt and SHA-256(salt || tag || digits), the wrong count and
 * nothing else. Three wrong entries in a row start a 30 s wait, doubling
 * per further wrong entry to a 5 min cap; the count is stored, so a
 * power cycle does not reset it (a wait in force restarts at boot).
 * Forgotten PIN recovery is a USB reflash plus re-pairing; no backdoor.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MUSE_PIN_DIGITS 6
#define MUSE_PIN_SALT_LEN 16
#define MUSE_PIN_HASH_LEN 32
#define MUSE_PIN_FORMAT 1
#define MUSE_PIN_TAG "mg-pin-v1"
#define MUSE_PIN_FREE_TRIES 3 /* wrong entries before the first wait */

typedef struct {
    uint8_t format; /* MUSE_PIN_FORMAT */
    uint8_t on;
    uint8_t tries; /* wrong entries in a row (saturates) */
    uint8_t reserved;
    uint8_t salt[MUSE_PIN_SALT_LEN];
    uint8_t hash[MUSE_PIN_HASH_LEN];
} muse_pin_rec_t;

typedef enum {
    MUSE_PIN_RIGHT,
    MUSE_PIN_WRONG,   /* wrong, still free tries */
    MUSE_PIN_WAIT,    /* wrong, and a wait starts */
    MUSE_PIN_WAITING, /* refused unchecked: a wait is running */
    MUSE_PIN_NOT_SET, /* no PIN set (or unreadable record) */
} muse_pin_result_t;

/* Loads the record. Starts locked when a PIN is on (a reboot locks) and
 * also when no PIN is set yet, so first boot goes through setup before
 * anything else works. Once, before the UI starts. */
void muse_pin_init(void);

bool muse_pin_is_set(void);   /* a PIN is on */
bool muse_pin_locked(void);   /* any task, cheap */
bool muse_pin_unreadable(void); /* a record exists but could not be read: locked, no PIN is right */

/* The command gate: while locked only these pass. Pure, host-tested. */
bool muse_pin_command_allowed(const char *command);

/* The wait after `tries` wrong entries in a row, in seconds (0 below
 * MUSE_PIN_FREE_TRIES, then 30 s doubling to a 300 s cap). Pure. */
int muse_pin_wait_s(int tries);

/* Checks 6 digits. Right unlocks and clears the count; wrong counts. */
muse_pin_result_t muse_pin_verify(const char digits[MUSE_PIN_DIGITS]);
int64_t muse_pin_wait_left_ms(void);

/* Sets (or replaces) the PIN and unlocks. The caller has already
 * confirmed the digits twice and, for a change, verified the old PIN.
 * False if the salt or hash failed (nothing changed). */
bool muse_pin_set(const char digits[MUSE_PIN_DIGITS]);

/* Turns the lock off and wipes the record. The caller verified the PIN. */
void muse_pin_disable(void);

/* Platform (in muse_pin.c on the gadget; the host harness stands in):
 * the stored record, SHA-256 and the salt. Load: 1 = record, 0 = none,
 * -1 = unreadable. */
int muse_pin_platform_load(muse_pin_rec_t *rec);
bool muse_pin_platform_save(const muse_pin_rec_t *rec);
bool muse_pin_platform_sha256(const uint8_t *data, size_t len, uint8_t out[32]);
bool muse_pin_platform_salt(uint8_t salt[MUSE_PIN_SALT_LEN]);
int64_t muse_pin_platform_now_ms(void);

#ifdef __cplusplus
}
#endif
