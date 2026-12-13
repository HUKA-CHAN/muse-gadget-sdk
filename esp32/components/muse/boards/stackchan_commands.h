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

#pragma once

#include <stdbool.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* MuseChan commands ported from the MuseChan fork onto the upstream SDK:
 * stackchan.face (expression via muse_state modes; "happy" also meows),
 * stackchan.look (head aim, held briefly over the board's own motion),
 * and display.show_text (stackchan_text.h). */
esp_err_t stackchan_face_set(const char *face);
/* Boot beep (owner request): PC-98 style "pipo" (2 kHz then 1 kHz) once
 * the audio path is open; skipped if speech starts first. */
void stackchan_boot_beep_start(void);
esp_err_t stackchan_head_look(int yaw_deg, int pitch_deg);
/* Capture indication: while camera.capture runs, the base LEDs blink
 * white (the motion task paints it; speech turquoise still wins, the
 * servo amber yields). No face/mode switch -- that panicked on
 * hardware during capture. */
void stackchan_capture_led_set(bool active);
/* Short happy head wiggle (owner request): triggered by the happy face,
 * which covers both stackchan.face happy and head pats. No-op while a
 * wiggle is already running or a stackchan.look aim is being held. */
void stackchan_happy_motion(void);
/* Start the head-pat task on the board I2C bus (Si12T touch -> happy + meow). */
esp_err_t stackchan_pet_start(void *i2c_bus);

#ifdef __cplusplus
}
#endif
