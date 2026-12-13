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

/*
 * On-device approval for a remote firmware update (firmware.update).
 * The signed-image check alone does not show who built an image (the
 * signing key in this tree is a public development key), so a remote
 * update only starts after a person at the gadget approves it: the
 * update card shows Confirm (muse_ui.c) and a tap on it, or a press of
 * the gadget's own key (muse_input.c), approves. A touch elsewhere on
 * the card cancels, and no answer within MUSE_OTA_APPROVE_MS refuses.
 * One prompt at a time; a second request while one is pending (or an
 * update is starting) is refused as busy by the caller.
 */
#define MUSE_OTA_APPROVE_MS 30000

/* Starts the prompt. False when one is already pending. Any task. */
bool muse_ota_gate_begin(void);
/* Blocks until approval, cancel or timeout; clears the prompt either
 * way. True only when approved in time. Call once, after begin. */
bool muse_ota_gate_wait(void);
/* The prompt is up and still answerable (the UI card, the key press). */
bool muse_ota_gate_prompting(void);
/* Whole seconds left to answer, 0 when not prompting. */
int muse_ota_gate_seconds_left(void);
/* A tap on Confirm / a press of the gadget's own key. */
void muse_ota_gate_note(void);
/* A touch elsewhere on the card: refuse now instead of at timeout. */
void muse_ota_gate_cancel(void);
