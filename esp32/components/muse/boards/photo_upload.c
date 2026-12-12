/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * Uploads a captured JPEG to a LAN image store (see photo_upload.h).
 * Plain HTTP on the home LAN only; the store serves the same files
 * back for display.draw_url. The endpoint comes from
 * CONFIG_MUSE_PHOTO_UPLOAD_URL in the per-build sdkconfig, so no
 * home-network address is committed to the source tree.
 *
 * The file name carries 128 bits of randomness
 * (photo-<32 hex>.jpg) so stored photos cannot be enumerated by
 * guessing names on the LAN store.
 */
#include "photo_upload.h"

#include <stdio.h>
#include <string.h>

#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"

static const char *TAG = "photo.upload";

#include "sdkconfig.h"

/* LAN image store endpoint, from the per-build sdkconfig. Empty
 * disables the upload. */
#define PHOTO_UPLOAD_URL CONFIG_MUSE_PHOTO_UPLOAD_URL

/* Whole upload, connect to last byte: a slow or dead store must not hold
 * the capture task (and its camera busy flag) for long. */
#define PHOTO_UPLOAD_TIMEOUT_MS 12000
#define PHOTO_UPLOAD_CHUNK      8192

/* Short, stable reasons for the log and the capture reply. */
static const char *s_last_error;

static void make_filename(char *out, size_t cap)
{
    uint32_t r[4];
    esp_fill_random(r, sizeof(r));
    snprintf(out, cap, "photo-%08x%08x%08x%08x.jpg",
             (unsigned)r[0], (unsigned)r[1], (unsigned)r[2], (unsigned)r[3]);
}

bool photo_upload_jpeg(const uint8_t *jpeg, size_t len,
                       char *filename_out, size_t filename_cap,
                       const char **error)
{
    s_last_error = NULL;
    if (error) *error = NULL;
    if (!jpeg || !len) {
        s_last_error = "no jpeg to upload";
        if (error) *error = s_last_error;
        return false;
    }
    if (!PHOTO_UPLOAD_URL[0]) {
        s_last_error = "photo upload not configured";
        if (error) *error = s_last_error;
        return false;
    }

    char filename[64];
    make_filename(filename, sizeof(filename));

    esp_http_client_config_t cfg = {
        .url = PHOTO_UPLOAD_URL,
        .method = HTTP_METHOD_POST,
        .timeout_ms = PHOTO_UPLOAD_TIMEOUT_MS,
        .disable_auto_redirect = true,
    };
    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (!client) {
        s_last_error = "http client init failed";
        if (error) *error = s_last_error;
        ESP_LOGW(TAG, "upload %s (%u bytes): %s", filename, (unsigned)len, s_last_error);
        return false;
    }

    esp_http_client_set_header(client, "Content-Type", "image/jpeg");
    esp_http_client_set_header(client, "X-Filename", filename);
    if (CONFIG_MUSE_PHOTO_UPLOAD_TOKEN[0]) {
        esp_http_client_set_header(client, "X-Photo-Auth",
                                   CONFIG_MUSE_PHOTO_UPLOAD_TOKEN);
    }

    bool ok = false;
    int64_t deadline_us = esp_timer_get_time() + (int64_t)PHOTO_UPLOAD_TIMEOUT_MS * 1000;
    esp_err_t err = esp_http_client_open(client, (int)len);
    if (err == ESP_OK) {
        size_t sent = 0;
        while (sent < len) {
            if (esp_timer_get_time() > deadline_us) {
                err = ESP_ERR_TIMEOUT;
                break;
            }
            size_t chunk = len - sent < PHOTO_UPLOAD_CHUNK ? len - sent : PHOTO_UPLOAD_CHUNK;
            int n = esp_http_client_write(client, (const char *)jpeg + sent, (int)chunk);
            if (n <= 0) {
                err = ESP_FAIL;
                break;
            }
            sent += (size_t)n;
        }
    }
    int status = -1;
    if (err == ESP_OK) {
        /* Returns the response length, or a negative error: -1, or
         * -ESP_ERR_HTTP_EAGAIN on timeout. */
        int64_t hdr = esp_http_client_fetch_headers(client);
        if (hdr < 0) {
            err = (hdr == -ESP_ERR_HTTP_EAGAIN) ? ESP_ERR_TIMEOUT : ESP_FAIL;
        } else {
            status = esp_http_client_get_status_code(client);
        }
    }
    esp_http_client_cleanup(client);

    static char s_status_error[48];
    if (err != ESP_OK) {
        snprintf(s_status_error, sizeof(s_status_error), "upload failed: %s",
                 err == ESP_ERR_TIMEOUT ? "timeout" : esp_err_to_name(err));
        s_last_error = s_status_error;
    } else if (status != 200 && status != 201) {
        snprintf(s_status_error, sizeof(s_status_error), "upload failed: http %d", status);
        s_last_error = s_status_error;
    } else {
        ok = true;
    }

    if (!ok) {
        if (error) *error = s_last_error;
        ESP_LOGW(TAG, "upload %s (%u bytes): %s", filename, (unsigned)len, s_last_error);
        return false;
    }
    if (filename_out && filename_cap) {
        strncpy(filename_out, filename, filename_cap - 1);
        filename_out[filename_cap - 1] = '\0';
    }
    ESP_LOGI(TAG, "uploaded %s (%u bytes, http %d)", filename, (unsigned)len, status);
    return true;
}
