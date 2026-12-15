/* Boot PIN lock: see muse_pin.h. */
#include "muse_pin.h"

#include <string.h>

#if defined(ESP_PLATFORM)
#include "esp_log.h"
#include "esp_timer.h"
#include "psa/crypto.h"
#include "secure_random.h"
#include "nvs.h"
static const char *TAG = "muse_pin";
#endif

static muse_pin_rec_t s_rec;
static bool s_loaded;
static bool s_locked = true; /* until init says otherwise: fail closed */
static bool s_unreadable;
static int64_t s_wait_until_ms;

int muse_pin_wait_s(int tries)
{
    if (tries < MUSE_PIN_FREE_TRIES) return 0;
    int shift = tries - MUSE_PIN_FREE_TRIES;
    if (shift > 4) shift = 4; /* 30, 60, 120, 240, 300 (cap below) */
    int s = 30 << shift;
    return s > 300 ? 300 : s;
}

bool muse_pin_command_allowed(const char *command)
{
    if (!command) return false;
    return strcmp(command, "device.health") == 0
        || strcmp(command, "device.power_off") == 0
        || strcmp(command, "device.restart") == 0
        || strcmp(command, "device.discover") == 0;
}

static void save(void)
{
    if (s_unreadable) return; /* never store over a record we could not read */
    (void)muse_pin_platform_save(&s_rec);
}

static bool hash_pin(const uint8_t salt[MUSE_PIN_SALT_LEN],
                     const char digits[MUSE_PIN_DIGITS], uint8_t out[MUSE_PIN_HASH_LEN])
{
    uint8_t buf[MUSE_PIN_SALT_LEN + sizeof(MUSE_PIN_TAG) - 1 + MUSE_PIN_DIGITS];
    memcpy(buf, salt, MUSE_PIN_SALT_LEN);
    memcpy(buf + MUSE_PIN_SALT_LEN, MUSE_PIN_TAG, sizeof(MUSE_PIN_TAG) - 1);
    memcpy(buf + MUSE_PIN_SALT_LEN + sizeof(MUSE_PIN_TAG) - 1, digits, MUSE_PIN_DIGITS);
    bool ok = muse_pin_platform_sha256(buf, sizeof(buf), out);
    memset(buf, 0, sizeof(buf));
    return ok;
}

void muse_pin_init(void)
{
    if (s_loaded) return;
    s_loaded = true;
    memset(&s_rec, 0, sizeof(s_rec));
    int r = muse_pin_platform_load(&s_rec);
    if (r < 0 || (r == 1 && s_rec.format != MUSE_PIN_FORMAT)) {
        s_unreadable = true;
        s_locked = true;
#if defined(ESP_PLATFORM)
        ESP_LOGW(TAG, "PIN record unreadable; staying locked");
#endif
        return;
    }
    if (r == 0 || !s_rec.on) {
        /* No PIN yet: locked until first-boot setup sets one. A record
         * with on=0 is a disabled lock: not locked. */
        s_locked = (r == 0);
        return;
    }
    s_locked = true;
    int wait = muse_pin_wait_s(s_rec.tries);
    if (wait > 0) {
        /* A wait in force at power-off restarts in full at boot. */
        s_wait_until_ms = muse_pin_platform_now_ms() + (int64_t)wait * 1000;
    }
#if defined(ESP_PLATFORM)
    ESP_LOGI(TAG, "PIN lock on, locked at boot (tries=%u)", s_rec.tries);
#endif
}

bool muse_pin_is_set(void) { return s_rec.on != 0; }
bool muse_pin_locked(void) { return s_locked; }
bool muse_pin_unreadable(void) { return s_unreadable; }

int64_t muse_pin_wait_left_ms(void)
{
    int64_t left = s_wait_until_ms - muse_pin_platform_now_ms();
    return left > 0 ? left : 0;
}

muse_pin_result_t muse_pin_verify(const char digits[MUSE_PIN_DIGITS])
{
    if (!s_rec.on) return MUSE_PIN_NOT_SET;
    if (muse_pin_wait_left_ms() > 0) return MUSE_PIN_WAITING;
    uint8_t hash[MUSE_PIN_HASH_LEN];
    bool ok = hash_pin(s_rec.salt, digits, hash);
    /* Constant-time compare. */
    uint8_t diff = ok ? 0 : 1;
    for (int i = 0; i < MUSE_PIN_HASH_LEN; i++) diff |= (uint8_t)(hash[i] ^ s_rec.hash[i]);
    memset(hash, 0, sizeof(hash));
    if (diff == 0) {
        s_locked = false;
        s_wait_until_ms = 0;
        if (s_rec.tries) {
            s_rec.tries = 0;
            save();
        }
        return MUSE_PIN_RIGHT;
    }
    if (s_rec.tries < 255) s_rec.tries++;
    save();
    int wait = muse_pin_wait_s(s_rec.tries);
    if (wait > 0) {
        s_wait_until_ms = muse_pin_platform_now_ms() + (int64_t)wait * 1000;
        return MUSE_PIN_WAIT;
    }
    return MUSE_PIN_WRONG;
}

bool muse_pin_set(const char digits[MUSE_PIN_DIGITS])
{
    muse_pin_rec_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.format = MUSE_PIN_FORMAT;
    rec.on = 1;
    if (!muse_pin_platform_salt(rec.salt)) return false;
    if (!hash_pin(rec.salt, digits, rec.hash)) return false;
    s_rec = rec;
    s_unreadable = false;
    s_locked = false;
    s_wait_until_ms = 0;
    save();
    return true;
}

void muse_pin_disable(void)
{
    memset(&s_rec, 0, sizeof(s_rec));
    s_rec.format = MUSE_PIN_FORMAT;
    s_rec.on = 0;
    s_unreadable = false;
    s_locked = false;
    s_wait_until_ms = 0;
    save();
}

#if defined(ESP_PLATFORM)
/* ---- platform: NVS, mbedTLS SHA-256, secure RNG, clock ---- */

#define PIN_NVS_NS "muse_pin"
#define PIN_NVS_KEY "rec"

int muse_pin_platform_load(muse_pin_rec_t *rec)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(PIN_NVS_NS, NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) return 0;
    if (err != ESP_OK) return -1;
    size_t len = sizeof(*rec);
    err = nvs_get_blob(h, PIN_NVS_KEY, rec, &len);
    nvs_close(h);
    if (err == ESP_ERR_NVS_NOT_FOUND) return 0;
    if (err != ESP_OK || len != sizeof(*rec)) return -1;
    return 1;
}

bool muse_pin_platform_save(const muse_pin_rec_t *rec)
{
    nvs_handle_t h;
    if (nvs_open(PIN_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return false;
    esp_err_t err = nvs_set_blob(h, PIN_NVS_KEY, rec, sizeof(*rec));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) ESP_LOGW(TAG, "PIN record save failed: %s", esp_err_to_name(err));
    return err == ESP_OK;
}

bool muse_pin_platform_sha256(const uint8_t *data, size_t len, uint8_t out[32])
{
    size_t got = 0;
    return psa_crypto_init() == PSA_SUCCESS
        && psa_hash_compute(PSA_ALG_SHA_256, data, len, out, 32, &got) == PSA_SUCCESS
        && got == 32;
}

bool muse_pin_platform_salt(uint8_t salt[MUSE_PIN_SALT_LEN])
{
    return secure_random(salt, MUSE_PIN_SALT_LEN);
}

int64_t muse_pin_platform_now_ms(void)
{
    return esp_timer_get_time() / 1000;
}
#endif /* ESP_PLATFORM */
