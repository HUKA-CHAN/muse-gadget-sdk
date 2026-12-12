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
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Sends one JPEG to a LAN image store, so a photo taken with
 * camera.capture lands as a file instead of only as a base64 string
 * in the command reply.
 *
 * POSTs the raw JPEG to the endpoint in CONFIG_MUSE_PHOTO_UPLOAD_URL
 * (set in the per-build sdkconfig; empty disables the upload) with
 * Content-Type: image/jpeg and the file name in the X-Filename header.
 * The store answers 201 with the saved name.
 *
 * Best effort by design: a failed upload never fails the capture, it only
 * shows up in the log and in the error string. On success the file name
 * is copied to filename_out (when given) so the caller can tell its Muse
 * where the photo landed.
 */
bool photo_upload_jpeg(const uint8_t *jpeg, size_t len,
                       char *filename_out, size_t filename_cap,
                       const char **error);

#ifdef __cplusplus
}
#endif
