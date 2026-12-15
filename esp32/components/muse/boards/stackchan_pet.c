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

/* Head-pat reaction for MuseChan, ported from the MuseChan fork's
 * stackchan_pet.c: poll the StackChan head's Si12T touch sensor (I2C
 * 0x68) and, on a rising touch edge, react the way the old firmware did
 * -- happy face plus the embedded meow (via stackchan_face_set), waking
 * the screen if it was asleep. The happy face also triggers the board's
 * short happy head wiggle; otherwise the motion stays quiet except for
 * explicit stackchan.look commands. */

#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "muse_state.h"
#include "muse_pin.h"
#include "stackchan_commands.h"

static const char *TAG = "stackchan_pet";

#define SI12T_ADDR 0x68
#define SI12T_CTRL1 0x08           /* CFIG; 0x22 is the BSP's default */
#define SI12T_CTRL2 0x09
#define SI12T_OUTPUT1 0x10         /* three channels, two bits each */
#define POLL_MS 20

static i2c_master_dev_handle_t s_si12t;

static esp_err_t si12t_write(uint8_t reg, uint8_t val)
{
    const uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_si12t, buf, sizeof(buf), 50);
}

/* The BSP's Si12T begin(): channels enabled, the control words it ships,
 * sensitivity level 3 (low range) on all five sensitivity registers. */
static esp_err_t si12t_init(i2c_master_bus_handle_t bus)
{
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = SI12T_ADDR,
        .scl_speed_hz = 100000,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus, &dev_cfg, &s_si12t), TAG, "si12t");
    ESP_RETURN_ON_ERROR(si12t_write(0x0A, 0x00), TAG, "si12t ref rst 1");
    ESP_RETURN_ON_ERROR(si12t_write(0x0B, 0x00), TAG, "si12t ref rst 2");
    ESP_RETURN_ON_ERROR(si12t_write(0x0C, 0x00), TAG, "si12t ch hold 1");
    ESP_RETURN_ON_ERROR(si12t_write(0x0D, 0x00), TAG, "si12t ch hold 2");
    ESP_RETURN_ON_ERROR(si12t_write(0x0E, 0x00), TAG, "si12t cal hold 1");
    ESP_RETURN_ON_ERROR(si12t_write(0x0F, 0x00), TAG, "si12t cal hold 2");
    ESP_RETURN_ON_ERROR(si12t_write(SI12T_CTRL2, 0x0F), TAG, "si12t ctrl2 reset");
    ESP_RETURN_ON_ERROR(si12t_write(SI12T_CTRL2, 0x07), TAG, "si12t ctrl2");
    ESP_RETURN_ON_ERROR(si12t_write(SI12T_CTRL1, 0x22), TAG, "si12t cfig");
    for (uint8_t reg = 0x02; reg <= 0x06; reg++) {
        ESP_RETURN_ON_ERROR(si12t_write(reg, 0x33), TAG, "si12t sens %02x", reg);
    }
    uint8_t out;
    ESP_RETURN_ON_ERROR(i2c_master_transmit_receive(s_si12t, (uint8_t[]){ SI12T_OUTPUT1 }, 1,
                                                    &out, 1, 50), TAG, "si12t probe");
    return ESP_OK;
}

static void pet_task(void *arg)
{
    i2c_master_bus_handle_t bus = arg;
    if (si12t_init(bus) != ESP_OK) {
        ESP_LOGW(TAG, "Si12T head touch not found; no pat reaction");
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "Si12T head touch ready");
    bool was_touched = false;
    while (true) {
        uint8_t out = 0;
        if (i2c_master_transmit_receive(s_si12t, (uint8_t[]){ SI12T_OUTPUT1 }, 1,
                                        &out, 1, 50) == ESP_OK) {
            bool touched = (out & 0x3F) != 0;
            if (touched && !was_touched && !muse_pin_locked()) {   /* boot PIN lock: no pat reaction */
                ESP_LOGI(TAG, "head pat (channels %02x)", out);
                if (muse_state_asleep()) {
                    muse_state_set_asleep(false);
                }
                /* Happy face + meow; the meow itself is rate-limited
                 * to once every 3 s inside stackchan_face_set. */
                stackchan_face_set("happy");
            }
            was_touched = touched;
        }
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }
}

esp_err_t stackchan_pet_start(void *i2c_bus)
{
    return xTaskCreate(pet_task, "stackchan_pet", 4096, i2c_bus, 3, NULL) == pdPASS
        ? ESP_OK : ESP_ERR_NO_MEM;
}
