/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 */

/* display.show_text for StackChan: the paired Muse pushes a short text
 * (for example the gist of a chat reply) and it lands on the same caption
 * line the voice-note replies use, through muse_state's caption slot.
 * Thread-safe: the caption is spinlock-guarded and the UI task polls it. */

#include "stackchan_text.h"

#include "muse_state.h"

esp_err_t stackchan_text_show(const char *text)
{
    if (!text) {
        return ESP_ERR_INVALID_ARG;
    }
    muse_state_set_caption("%s", text);
    return ESP_OK;
}
