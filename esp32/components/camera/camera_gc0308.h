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

#include "camera.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The CoreS3's built-in GC0308 camera, for the StackChan board. The backend
 * for camera_register(): stills only, one JPEG at a time.
 */
const camera_driver_t *camera_gc0308(void);

/* Board hook run before every esp_camera_init(): re-assert the sensor's
 * power rail and reset release (the camera is powered down between
 * captures, and other BSP feature enables / sleep paths may have
 * touched the shared PMU and IO expander since boot). */
typedef void (*camera_gc0308_power_cb_t)(void);
void camera_gc0308_set_power_cb(camera_gc0308_power_cb_t cb);

#ifdef __cplusplus
}
#endif
