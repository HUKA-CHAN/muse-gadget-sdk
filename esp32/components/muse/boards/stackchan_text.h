/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Shows text on the face's caption line for the Muse display.show_text
 * command on StackChan. An empty string clears the caption. The text is
 * truncated to the caption's capacity (MUSE_CAPTION_MAX). */
esp_err_t stackchan_text_show(const char *text);

#ifdef __cplusplus
}
#endif
