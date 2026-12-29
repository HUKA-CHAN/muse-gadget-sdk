/* LAN-only alert endpoint: POST /alert {"text":"...","chime":true}
 *
 * Lets the home Raspberry Pi resident notifier (earthquake early
 * warning / rain) ring this gadget directly on the LAN, without the
 * Muse cloud in the path. Defenses, in order:
 *   - server only starts when CONFIG_MUSE_LAN_ALERT_TOKEN is set
 *     (real value lives in the per-build sdkconfig, never in git);
 *   - peer address must be a private IPv4 (LAN) address;
 *   - X-Alert-Auth header must match the token (constant-time);
 *   - while the boot PIN lock is engaged, alerts are refused (423),
 *     same as device.speak / device.chime;
 *   - at most one accepted alert per 10 s (429 otherwise);
 *   - body capped at 1 KiB, text at 700 bytes (device.speak limit).
 * GET /alert/health (same auth) reports liveness + PIN state without
 * making any sound, so the Pi can verify reachability silently.
 */
#include "lan_alert.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "cJSON.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"

#include "muse_audio.h"
#include "muse_chat.h"
#include "muse_pin.h"

static const char *TAG = "lan_alert";

#ifdef CONFIG_MUSE_LAN_ALERT_TOKEN

#define ALERT_PORT 18080
#define ALERT_MAX_BODY 1024
#define ALERT_MAX_TEXT 700
#define ALERT_MIN_INTERVAL_US (10LL * 1000 * 1000)

static int64_t s_last_accepted_us;

static bool token_matches(const char *given)
{
    const char *want = CONFIG_MUSE_LAN_ALERT_TOKEN;
    size_t gl = strlen(given), wl = strlen(want);
    uint8_t diff = (gl == wl) ? 0 : 1;
    size_t n = gl < wl ? gl : wl;
    for (size_t i = 0; i < n; i++) diff |= (uint8_t)(given[i] ^ want[i]);
    return diff == 0;
}

static bool ipv4_is_private(const uint8_t *o)
{
    return o[0] == 10 || (o[0] == 172 && o[1] >= 16 && o[1] <= 31)
        || (o[0] == 192 && o[1] == 168);
}

static bool peer_is_private(httpd_req_t *req)
{
    int fd = httpd_req_to_sockfd(req);
    struct sockaddr_storage addr;
    socklen_t len = sizeof(addr);
    if (fd < 0 || getpeername(fd, (struct sockaddr *)&addr, &len) != 0) return false;
    if (addr.ss_family == AF_INET) {
        const struct sockaddr_in *in = (const struct sockaddr_in *)&addr;
        return ipv4_is_private((const uint8_t *)&in->sin_addr.s_addr);
    }
    if (addr.ss_family == AF_INET6) {
        /* The HTTP server socket is dual-stack, so LAN IPv4 peers
         * arrive as IPv4-mapped IPv6 (::ffff:192.168.x.x). */
        const struct sockaddr_in6 *in6 = (const struct sockaddr_in6 *)&addr;
        const uint8_t *o = in6->sin6_addr.s6_addr;
        static const uint8_t mapped_prefix[12] = {0,0,0,0,0,0,0,0,0,0,0xff,0xff};
        if (memcmp(o, mapped_prefix, sizeof(mapped_prefix)) == 0)
            return ipv4_is_private(o + 12);
        /* Unique-local (fc00::/7) and link-local (fe80::/10) are LAN too. */
        return (o[0] & 0xfe) == 0xfc || (o[0] == 0xfe && (o[1] & 0xc0) == 0x80);
    }
    return false;
}

static esp_err_t reply(httpd_req_t *req, const char *status, const char *json)
{
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, json);
}

/* Returns NULL when the request may proceed, else an error reply. */
static const char *check_auth(httpd_req_t *req, const char **status)
{
    if (!peer_is_private(req)) { *status = "403 Forbidden"; return "{\"ok\":false,\"error\":\"lan_only\"}"; }
    char given[128];
    if (httpd_req_get_hdr_value_str(req, "X-Alert-Auth", given, sizeof(given)) != ESP_OK
        || !token_matches(given)) {
        *status = "401 Unauthorized";
        return "{\"ok\":false,\"error\":\"bad_token\"}";
    }
    return NULL;
}

typedef struct { char *text; bool chime; } alert_job_t;

static void alert_task(void *arg)
{
    alert_job_t *job = arg;
    if (job->chime) {
        muse_audio_chime();                 /* ~1.2 s, blocking */
        vTaskDelay(pdMS_TO_TICKS(300));     /* speak ~1.5 s after start */
    }
    int ahead = muse_hatch_speak(job->text);
    ESP_LOGI(TAG, "alert spoken (queue position %d)", ahead);
    free(job->text);
    free(job);
    vTaskDelete(NULL);
}

static esp_err_t alert_post(httpd_req_t *req)
{
    const char *status = NULL;
    const char *err = check_auth(req, &status);
    if (err) return reply(req, status, err);
    if (muse_pin_locked()) return reply(req, "423 Locked", "{\"ok\":false,\"error\":\"pin_locked\"}");
    int64_t now = esp_timer_get_time();
    if (s_last_accepted_us && now - s_last_accepted_us < ALERT_MIN_INTERVAL_US)
        return reply(req, "429 Too Many Requests", "{\"ok\":false,\"error\":\"rate_limited\"}");
    if (req->content_len <= 0 || req->content_len > ALERT_MAX_BODY)
        return reply(req, "413 Payload Too Large", "{\"ok\":false,\"error\":\"bad_size\"}");

    char *body = malloc(req->content_len + 1);
    if (!body) return reply(req, "500 Internal Server Error", "{\"ok\":false}");
    int got = 0;
    while (got < req->content_len) {
        int r = httpd_req_recv(req, body + got, req->content_len - got);
        if (r <= 0) { free(body); return reply(req, "400 Bad Request", "{\"ok\":false}"); }
        got += r;
    }
    body[got] = '\0';
    cJSON *root = cJSON_Parse(body);
    free(body);
    cJSON *text = root ? cJSON_GetObjectItem(root, "text") : NULL;
    cJSON *chime = root ? cJSON_GetObjectItem(root, "chime") : NULL;
    if (!cJSON_IsString(text) || !text->valuestring[0]
        || strlen(text->valuestring) > ALERT_MAX_TEXT) {
        cJSON_Delete(root);
        return reply(req, "400 Bad Request", "{\"ok\":false,\"error\":\"bad_text\"}");
    }
    alert_job_t *job = calloc(1, sizeof(*job));
    if (!job) { cJSON_Delete(root); return reply(req, "500 Internal Server Error", "{\"ok\":false}"); }
    job->text = strdup(text->valuestring);
    job->chime = !chime || cJSON_IsTrue(chime);
    cJSON_Delete(root);
    if (!job->text || xTaskCreateWithCaps(alert_task, "lan_alert", 6144, job, 4, NULL,
                                     MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        free(job->text); free(job);
        return reply(req, "500 Internal Server Error", "{\"ok\":false}");
    }
    s_last_accepted_us = now;
    return reply(req, "200 OK", "{\"ok\":true}");
}

static esp_err_t alert_health(httpd_req_t *req)
{
    const char *status = NULL;
    const char *err = check_auth(req, &status);
    if (err) return reply(req, status, err);
    return reply(req, "200 OK", muse_pin_locked()
                 ? "{\"ok\":true,\"pin_locked\":true}"
                 : "{\"ok\":true,\"pin_locked\":false}");
}

static httpd_handle_t s_server;

static bool lan_alert_try_start(void)
{
    if (s_server) return true;
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = ALERT_PORT;
    /* httpd task stack in PSRAM: internal RAM is tight and fragmented
     * on the StackChan build, and taking it there at boot starved the
     * board/display/audio init that follows (panic / rollback). */
    cfg.stack_size = 6144;
    cfg.task_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
    cfg.max_uri_handlers = 4;
    cfg.max_open_sockets = 2;
    cfg.lru_purge_enable = true;
    esp_err_t err = httpd_start(&s_server, &cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "failed to start LAN alert server: %s (largest internal block %u)",
                 esp_err_to_name(err),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
        s_server = NULL;
        return false;
    }
    const httpd_uri_t post = { .uri = "/alert", .method = HTTP_POST, .handler = alert_post };
    const httpd_uri_t health = { .uri = "/alert/health", .method = HTTP_GET, .handler = alert_health };
    httpd_register_uri_handler(s_server, &post);
    httpd_register_uri_handler(s_server, &health);
    ESP_LOGI(TAG, "LAN alert endpoint listening on port %d", ALERT_PORT);
    return true;
}

static void lan_alert_retry_task(void *arg)
{
    (void)arg;
    /* Deferred start: never run httpd_start() synchronously during
     * app_run. Wait until board init and the OTA mark-valid (control
     * WS up) are long done, then start; retry while things settle. */
    vTaskDelay(pdMS_TO_TICKS(60000));
    for (int i = 0; i < 30; i++) {
        if (lan_alert_try_start()) break;
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
    vTaskDelete(NULL);
}

void lan_alert_start(void)
{
    if (!CONFIG_MUSE_LAN_ALERT_TOKEN[0]) return;  /* no token: endpoint off */
    if (xTaskCreateWithCaps(lan_alert_retry_task, "lan_alert_rty", 2560, NULL, 3, NULL,
                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS
        && xTaskCreate(lan_alert_retry_task, "lan_alert_rty", 2560, NULL, 3, NULL) != pdPASS) {
        ESP_LOGW(TAG, "LAN alert retry task could not start");
    }
}

#else
void lan_alert_start(void) {}
#endif
