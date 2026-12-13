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
 * StackChan's camera.capture, on the board's camera (components/camera;
 * board_m5stack_stackchan.c registers the CoreS3's GC0308). One still at a
 * time, base64 JPEG for the Muse that asked; no preview, the paired Muse
 * aims the head with stackchan.look between captures instead.
 */
#include "stackchan_camera.h"

#include <stdatomic.h>
#include <stdlib.h>

#include "camera.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "mbedtls/base64.h"
#include "photo_upload.h"
#include "stackchan_commands.h"

static const char *TAG = "stackchan.camera";
static SemaphoreHandle_t s_lock;
static atomic_bool s_busy;
/* Last upload outcome, for camera.capture's reply: the file name on the
 * Pi when it landed, or why it didn't. Cleared on the next capture. */
static char s_last_uploaded[64];
static const char *s_last_upload_error;

esp_err_t stackchan_camera_prepare(void)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    return s_lock ? ESP_OK : ESP_ERR_NO_MEM;
}

/* `jpeg` as base64, for camera.capture's result. */
static char *to_base64(const uint8_t *jpeg, size_t len)
{
    size_t cap = (len + 2) / 3 * 4 + 1, out = 0;
    char *b64 = heap_caps_malloc(cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (b64 && mbedtls_base64_encode((unsigned char *)b64, cap, &out, jpeg, len) != 0) {
        free(b64);
        return NULL;
    }
    return b64;
}

bool stackchan_camera_capture(char **jpeg_base64, const char **error)
{
    if (!jpeg_base64 || !error) return false;
    *jpeg_base64 = NULL;
    if (stackchan_camera_prepare() != ESP_OK) {
        *error = "camera memory allocation failed";
        return false;
    }
    if (atomic_exchange(&s_busy, true)) {
        *error = "camera busy";
        return false;
    }
    /* No thinking face here: switching mode during capture panicked
     * on hardware (2026-12-13). The base LEDs blink white instead
     * (motion task), for the capture and the upload that follows. */
    stackchan_capture_led_set(true);
    camera_frame_t frame;
    esp_err_t err = camera_capture(&frame);
    if (err != ESP_OK) {
        *error = err == ESP_ERR_TIMEOUT ? "Muse camera did not respond"
                 : err == ESP_ERR_NO_MEM ? "camera memory allocation failed"
                 : err == ESP_ERR_NOT_SUPPORTED ? "camera unavailable"
                                                 : "camera capture failed";
        ESP_LOGW(TAG, "Muse camera capture failed: %s", esp_err_to_name(err));
        stackchan_capture_led_set(false);
        atomic_store(&s_busy, false);
        return false;
    }
    ESP_LOGI(TAG, "capture stage: base64 + upload (%u bytes)", (unsigned)frame.len);
    *jpeg_base64 = to_base64(frame.jpeg, frame.len);
    /* Best effort: the photo also goes straight to the Pi image store,
     * so taking it no longer depends on fishing base64 out of a log.
     * A failed upload leaves the capture itself untouched. */
    s_last_uploaded[0] = '\0';
    s_last_upload_error = NULL;
    const char *upload_error = NULL;
    if (photo_upload_jpeg(frame.jpeg, frame.len,
                          s_last_uploaded, sizeof(s_last_uploaded),
                          &upload_error)) {
        s_last_upload_error = NULL;
    } else {
        s_last_uploaded[0] = '\0';
        s_last_upload_error = upload_error;
    }
    camera_release(&frame);
    stackchan_capture_led_set(false);
    *error = *jpeg_base64 ? NULL : "camera memory allocation failed";
    atomic_store(&s_busy, false);
    return *jpeg_base64 != NULL;
}

const char *stackchan_camera_last_upload(void)
{
    return s_last_uploaded;
}

const char *stackchan_camera_last_upload_error(void)
{
    return s_last_upload_error;
}
