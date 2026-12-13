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

#include "muse_ota_gate.h"

#include <stdatomic.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "muse.ota_gate";

enum { GATE_IDLE = 0, GATE_PROMPTING, GATE_APPROVED, GATE_CANCELLED };
static atomic_int s_state;
static atomic_llong s_deadline_us;

bool muse_ota_gate_begin(void)
{
    int expected = GATE_IDLE;
    if (!atomic_compare_exchange_strong(&s_state, &expected, GATE_PROMPTING)) {
        return false;
    }
    atomic_store(&s_deadline_us,
                 esp_timer_get_time() + (int64_t)MUSE_OTA_APPROVE_MS * 1000);
    ESP_LOGI(TAG, "firmware update asks for on-device approval");
    return true;
}

bool muse_ota_gate_prompting(void)
{
    return atomic_load(&s_state) == GATE_PROMPTING
           && esp_timer_get_time() < atomic_load(&s_deadline_us);
}

int muse_ota_gate_seconds_left(void)
{
    if (!muse_ota_gate_prompting()) {
        return 0;
    }
    int64_t left_us = atomic_load(&s_deadline_us) - esp_timer_get_time();
    return left_us > 0 ? (int)((left_us + 999999) / 1000000) : 0;
}

void muse_ota_gate_note(void)
{
    int expected = GATE_PROMPTING;
    if (esp_timer_get_time() < atomic_load(&s_deadline_us)
        && atomic_compare_exchange_strong(&s_state, &expected, GATE_APPROVED)) {
        ESP_LOGI(TAG, "firmware update approved on the device");
    }
}

void muse_ota_gate_cancel(void)
{
    int expected = GATE_PROMPTING;
    if (atomic_compare_exchange_strong(&s_state, &expected, GATE_CANCELLED)) {
        ESP_LOGI(TAG, "firmware update refused on the device");
    }
}

bool muse_ota_gate_wait(void)
{
    bool approved = false;
    for (;;) {
        int state = atomic_load(&s_state);
        if (state == GATE_APPROVED) {
            approved = true;
            break;
        }
        if (state == GATE_CANCELLED
            || esp_timer_get_time() >= atomic_load(&s_deadline_us)) {
            if (state == GATE_PROMPTING) {
                ESP_LOGI(TAG, "firmware update approval timed out");
            }
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    atomic_store(&s_state, GATE_IDLE);
    return approved;
}
