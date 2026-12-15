/* Host harness for the boot PIN lock rules (muse_pin.c): in-memory
 * record store, a fake clock, and SHA-256 from the builtin crypto.
 * Commands on stdin, one per line; answers on stdout. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "muse_pin.h"
#include "mgls_crypto.h" /* builtin SHA-256 (xplat/mg_link_setup) */

static muse_pin_rec_t s_store;
static int s_store_state; /* 0 none, 1 record, -1 unreadable */
static int64_t s_now_ms;

int muse_pin_platform_load(muse_pin_rec_t *rec)
{
    if (s_store_state == 1) *rec = s_store;
    return s_store_state;
}
bool muse_pin_platform_save(const muse_pin_rec_t *rec)
{
    s_store = *rec;
    s_store_state = 1;
    return true;
}
bool muse_pin_platform_sha256(const uint8_t *data, size_t len, uint8_t out[32])
{
    return mglsc_sha256(data, len, out) == 0;
}
bool muse_pin_platform_salt(uint8_t salt[MUSE_PIN_SALT_LEN])
{
    for (int i = 0; i < MUSE_PIN_SALT_LEN; i++) salt[i] = (uint8_t)(0xA0 + i);
    return true;
}
int64_t muse_pin_platform_now_ms(void) { return s_now_ms; }

int main(void)
{
    char line[256];
    while (fgets(line, sizeof(line), stdin)) {
        char cmd[64], arg[128];
        int n = sscanf(line, "%63s %127s", cmd, arg);
        if (n < 1) continue;
        if (strcmp(cmd, "init") == 0) {
            muse_pin_init();
            printf("locked=%d set=%d unreadable=%d\n", muse_pin_locked(),
                   muse_pin_is_set(), muse_pin_unreadable());
        } else if (strcmp(cmd, "set") == 0 && n == 2) {
            bool ok = muse_pin_set(arg);
            printf("ok=%d locked=%d\n", ok, muse_pin_locked());
        } else if (strcmp(cmd, "verify") == 0 && n == 2) {
            muse_pin_result_t r = muse_pin_verify(arg);
            printf("result=%d locked=%d wait_ms=%lld\n", (int)r, muse_pin_locked(),
                   (long long)muse_pin_wait_left_ms());
        } else if (strcmp(cmd, "disable") == 0) {
            muse_pin_disable();
            printf("locked=%d set=%d\n", muse_pin_locked(), muse_pin_is_set());
        } else if (strcmp(cmd, "advance_ms") == 0 && n == 2) {
            s_now_ms += atoll(arg);
            printf("wait_ms=%lld\n", (long long)muse_pin_wait_left_ms());
        } else if (strcmp(cmd, "wait_s") == 0 && n == 2) {
            printf("wait_s=%d\n", muse_pin_wait_s(atoi(arg)));
        } else if (strcmp(cmd, "allowed") == 0 && n == 2) {
            printf("allowed=%d\n", muse_pin_command_allowed(arg));
        } else if (strcmp(cmd, "store") == 0) {
            /* The stored record must never contain the PIN digits. */
            printf("state=%d on=%d tries=%d\n", s_store_state, s_store.on, s_store.tries);
        } else {
            printf("?\n");
        }
        fflush(stdout);
    }
    return 0;
}
