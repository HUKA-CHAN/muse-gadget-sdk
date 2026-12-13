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

/* stackchan.face for MuseChan, ported from the MuseChan fork's
 * stackchan_pet.c: the face is muse_state's mode, and "happy" also plays
 * the embedded meow. Sound: "Meow.ogg" from Wikimedia Commons, by
 * Dan Crosby (Dcrosby), cat Silas, CC BY-SA 3.0, converted to 16 kHz
 * mono PCM (stackchan_meow.raw). */

#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "muse_audio.h"
#include "muse_chat.h"
#include "muse_state.h"
#include "stackchan_commands.h"

static const char *TAG = "stackchan_face";

extern const uint8_t s_meow_start[] asm("_binary_stackchan_meow_raw_start");
extern const uint8_t s_meow_end[] asm("_binary_stackchan_meow_raw_end");

static void meow_task(void *arg)
{
    (void)arg;
    if (muse_hatch_speak_playing() || muse_state_mode(NULL) == MUSE_MODE_SPEAKING) {
        vTaskDelete(NULL);
        return;
    }
    const int16_t *pcm = (const int16_t *)s_meow_start;
    size_t frames = (size_t)(s_meow_end - s_meow_start) / sizeof(int16_t);
    muse_audio_write(pcm, frames);
    vTaskDelete(NULL);
}

static void stackchan_meow_play(void)
{
    /* Never meow over speech (owner report 2026-12-13): a happy face
     * sent while device.speak or a conversation reply is playing used
     * to mix the meow into the voice, the same condition that already
     * suppresses the happy head wiggle. A head pat or a happy face on
     * its own still meows. */
    if (muse_hatch_speak_playing() || muse_state_mode(NULL) == MUSE_MODE_SPEAKING) {
        return;
    }
    /* Rate-limit so repeated happy faces don't stack meows. */
    static int64_t s_last_meow_us;
    int64_t now = esp_timer_get_time();
    if (now - s_last_meow_us < 3000000) {
        return;
    }
    s_last_meow_us = now;
    if (xTaskCreate(meow_task, "meow", 4096, NULL, 5, NULL) != pdPASS) {
        ESP_LOGW(TAG, "meow task failed to start");
    }
}

/* Boot beep (owner request): the NEC PC-98 "pipo" -- 2 kHz then 1 kHz,
 * 120 ms each, square-ish. Started from the board init, but the codecs
 * only open later (muse_voice_start), so the task retries until the
 * audio path accepts samples, and gives up rather than beep over speech
 * or a meow if the owner starts talking first. */
static esp_err_t beep_note(int freq_hz, int ms)
{
    int16_t buf[MUSE_AUDIO_CHUNK];
    int frames = MUSE_AUDIO_RATE * ms / 1000;
    int period = MUSE_AUDIO_RATE / freq_hz;
    for (int done = 0; done < frames;) {
        int n = frames - done < MUSE_AUDIO_CHUNK ? frames - done : MUSE_AUDIO_CHUNK;
        for (int i = 0; i < n; i++) {
            int at = done + i;
            int16_t v = (at % period) < period / 2 ? 6000 : -6000;
            /* 2 ms ramps at both ends, so it beeps instead of clicking. */
            int ramp = MUSE_AUDIO_RATE * 2 / 1000;
            if (at < ramp) v = (int16_t)(v * at / ramp);
            if (frames - at < ramp) v = (int16_t)(v * (frames - at) / ramp);
            buf[i] = v;
        }
        esp_err_t err = muse_audio_write(buf, (size_t)n);
        if (err != ESP_OK) return err;
        done += n;
    }
    return ESP_OK;
}

static void boot_beep_task(void *arg)
{
    (void)arg;
    for (int attempt = 0; attempt < 30; attempt++) {
        vTaskDelay(pdMS_TO_TICKS(500));
        if (muse_hatch_speak_playing() || muse_state_mode(NULL) == MUSE_MODE_SPEAKING) {
            break;  /* never beep over speech */
        }
        if (beep_note(2000, 120) == ESP_OK) {
            (void)beep_note(1000, 120);
            muse_audio_write_end();
            ESP_LOGI(TAG, "boot beep (pipo) played");
            break;
        }
        /* Audio not open yet: wait and try again. */
    }
    vTaskDelete(NULL);
}

void stackchan_boot_beep_start(void)
{
    if (xTaskCreate(boot_beep_task, "boot_beep", 4096, NULL, 5, NULL) != pdPASS) {
        ESP_LOGW(TAG, "boot beep task failed to start");
    }
}

esp_err_t stackchan_face_set(const char *face)
{
    if (!face) {
        return ESP_ERR_INVALID_ARG;
    }
    muse_mode_t mode;
    if (!strcmp(face, "happy")) {
        muse_state_poke();
        muse_state_make_happy();
        stackchan_meow_play();
        stackchan_happy_motion();   /* short head wiggle (owner request) */
        return ESP_OK;
    } else if (!strcmp(face, "idle")) {
        mode = MUSE_MODE_IDLE;
    } else if (!strcmp(face, "listening")) {
        mode = MUSE_MODE_LISTENING;
    } else if (!strcmp(face, "thinking")) {
        mode = MUSE_MODE_THINKING;
    } else if (!strcmp(face, "speaking")) {
        mode = MUSE_MODE_SPEAKING;
    } else if (!strcmp(face, "error")) {
        mode = MUSE_MODE_ERROR;
    } else if (!strcmp(face, "boot")) {
        mode = MUSE_MODE_BOOT;
    } else if (!strcmp(face, "off")) {
        mode = MUSE_MODE_OFF;
    } else {
        return ESP_ERR_INVALID_ARG;
    }
    muse_state_poke();
    muse_state_set_mode(mode);
    return ESP_OK;
}
