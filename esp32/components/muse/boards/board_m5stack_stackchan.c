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
 * M5Stack Stack-Chan (CoreS3 + Stack-Chan motorized base).
 * Core unit: 320x240 ILI9342C LCD, FT6336U touch, AW88298 speaker, ES7210 dual mic,
 * AXP2101 PMU and AW9523B IO expander (via espressif/m5stack_core_s3 BSP).
 * Stack-Chan base (M5Stack's firmware: https://github.com/m5stack/StackChan, firmware/main/hal/):
 * - Servo power (VM_EN) on pin 0 of the base's PY32L020 IO expander (py32_init()).
 * - 2x Feetech SCS0009 serial bus servos (Yaw ID 1, Pitch ID 2) over UART1 (1 Mbps,
 *   GPIO 6 TX, GPIO 7 RX), with safe pitch limits and runtime stall protection.
 * - 12x WS2812C RGB LEDs driven by the base PY32L020 MCU at I2C address 0x6F.
 * The pitch stall protection (pitch_check_stall()) is adapted from M5Stack's
 * firmware/main/hal/hal_servo.cpp at 28b9f0c8; its MIT notice is retained in
 * devices/licenses/StackChan.txt.
 */

#include "bsp/esp-bsp.h"
#include "esp_check.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "muse_board.h"
#include "stackchan_commands.h"
#if CONFIG_MUSE_STACKCHAN_CAMERA
#include "camera.h"
#include "camera_gc0308.h"
#include "boards/stackchan_camera.h"
#endif
#include "muse_audio.h"
#include "muse_mem.h"
#include "muse_pmu.h"
#include "muse_state.h"
#include "muse_chat.h"

#define TAG "stackchan"

#define PMU_KEY_EVERY 2         /* poll the PMU over I2C every 20 ms */

/* Servo UART settings (matches M5Stack StackChan hal_servo.cpp: UART1, 1 Mbps, TX=G6, RX=G7) */
#define SCS_UART_NUM           UART_NUM_1
#define SCS_BAUD_RATE          1000000
#define SCS_TX_PIN             GPIO_NUM_6
#define SCS_RX_PIN             GPIO_NUM_7

#define SERVO_ID_YAW           1
#define SERVO_ID_PITCH         2

/*
 * Servo raw position limits (0..1000, ~0.3125 deg/step).
 * M5Stack hal_servo.cpp & docs.m5stack.com/en/StackChan:
 * - Yaw:   defaultZeroPos=460, raw [0, 1000]
 * - Pitch: defaultZeroPos=620, angleLimit=[30, 870] (0.1 deg -> raw [629, 898]);
 *          recommended safe vertical range is 5..85 deg -> raw [636, 892].
 * Keep pitch strictly within [620, 880] so the head never hits the base.
 * Raw increases tilt the head UP (verified on device 2026-12-12: look
 * pitch 30/60 raised the head). The old MuseChan fork centred at raw
 * 620; upstream's 690 centre sat ~22 degrees up and looked too raised,
 * so centre is 660 and PITCH_MIN returns to the fork's proven 620.
 */
#define YAW_CENTER             460
#define YAW_MIN                200
#define YAW_MAX                720
#define PITCH_CENTER           660
#define PITCH_MIN              620
#define PITCH_MAX              880

/* Feetech SCSCL registers & instructions */
#define SCS_INST_READ          0x02
#define SCS_INST_WRITE         0x03
#define SCSCL_TORQUE_ENABLE    40
#define SCSCL_GOAL_POSITION_L  42
#define SCSCL_PRESENT_POS_L    56
#define SCSCL_FEEDBACK_LEN     15  /* regs 56..70: pos, speed, load, volt, temp, ..., current */

/* Pitch stall protection thresholds (matching M5Stack hal_servo.cpp) */
#define STALL_MIN_TARGET_DELTA_RAW  8
#define STALL_MAX_POS_DELTA_RAW     1
#define STALL_CURRENT_RISE_THRESH   80
#define STALL_LOAD_RISE_THRESH      150
#define STALL_CURRENT_ABS_THRESH    350
#define STALL_LOAD_ABS_THRESH       650
#define STALL_CONFIRM_SAMPLES       2

/* PY32L020 Base IO Expander I2C Address and Registers */
#define PY32_I2C_ADDR          0x6F
#define PY32_REG_VERSION       0x02
#define PY32_REG_GPIO_M_L      0x03
#define PY32_REG_GPIO_M_H      0x04
#define PY32_REG_GPIO_O_L      0x05
#define PY32_REG_GPIO_O_H      0x06
#define PY32_REG_GPIO_PU_L     0x09
#define PY32_REG_GPIO_PU_H     0x0A
#define PY32_REG_GPIO_PD_H     0x0C
#define PY32_REG_GPIO_DRV_L    0x13
#define PY32_REG_GPIO_DRV_H    0x14
#define PY32_REG_LED_CFG       0x24
#define PY32_REG_LED_RAM_START 0x30
#define PY32_LED_COUNT         12
#define PY32_BOOT_TIMEOUT_MS   1200
#define PY32_BOOT_RETRY_MS     150

#define MOTION_STOP_WAIT_MS    500   /* power_off's wait for the motion task: its start-up centring and a loop */

typedef struct {
    int runtime_min;
    int runtime_max;
    int last_pos;
    int last_current_abs;
    int last_load_abs;
    int last_dir;
    int confirm_count;
    bool valid;
} pitch_stall_t;

static esp_codec_dev_handle_t s_spk, s_mic;
static bool s_pmu = false;
static bool s_servos_ready = false;
static i2c_master_dev_handle_t s_py32_dev = NULL;
static TaskHandle_t s_motion_task = NULL;
/* power_off asks the motion task to stop (s_motion_stop) and waits until it
 * has (s_motion_stopped): the servo bus and the base's LEDs then have one
 * writer, power_off. */
static volatile bool s_motion_stop, s_motion_stopped;
static pitch_stall_t s_pitch_stall = {
    .runtime_min = PITCH_MIN,
    .runtime_max = PITCH_MAX,
};

/* stackchan.look (MuseChan command, ported from the MuseChan fork): an
 * explicit head aim that overrides the motion task's own targets until it
 * expires. Degrees follow the fork's convention: yaw -128..128 around
 * centre, pitch 0 = level (PITCH_CENTER), larger = down (nodding);
 * raw decreases as the head lowers. The motion loop clamps to this
 * board's safe raw ranges. */
static void pitch_stall_reset(void);
static volatile int s_look_yaw_raw, s_look_pitch_raw;
static volatile int64_t s_look_until_us;

/* camera.capture in progress: the motion task blinks the base LEDs
 * white while this is set (see the LED priority there). Set/cleared by
 * stackchan_camera.c around the capture + upload; no mode switch. */
static volatile bool s_capture_active;

void stackchan_capture_led_set(bool active)
{
    s_capture_active = active;
}

esp_err_t stackchan_head_look(int yaw_deg, int pitch_deg)
{
    if (!s_servos_ready) {
        return ESP_ERR_NOT_FOUND;
    }
    yaw_deg = yaw_deg < -128 ? -128 : yaw_deg > 128 ? 128 : yaw_deg;
    pitch_deg = pitch_deg < 0 ? 0 : pitch_deg > 90 ? 90 : pitch_deg;
    /* Angle-to-raw scale deg * 10 * 16 / 50; pitch raw decreases
     * downward from centre. A fresh explicit aim also clears any
     * runtime stall limits, whose ratchet otherwise kept the head
     * from ever coming back down. */
    s_pitch_stall.runtime_min = PITCH_MIN;
    s_pitch_stall.runtime_max = PITCH_MAX;
    pitch_stall_reset();
    s_look_yaw_raw = YAW_CENTER + yaw_deg * 10 * 16 / 50;
    s_look_pitch_raw = PITCH_CENTER - pitch_deg * 10 * 16 / 50;
    s_look_until_us = esp_timer_get_time() + 10000000;   /* hold 10 s */
    muse_state_poke();
    return ESP_OK;
}

/* Happy wiggle (owner request): when the face turns happy -- an explicit
 * stackchan.face happy or a head pat -- the head does a short, small
 * side-to-side wiggle with a slight nod, then returns to centre and the
 * motion task releases torque as usual. This and stackchan.look are the
 * only things that move the head besides the start-up centring; the
 * quiet-head behaviour otherwise stands. Keyframes are raw offsets from
 * centre (yaw +/-40 raw is about +/-12 degrees, pitch -16 about 5 degrees down). */
#define HAPPY_MOTION_US 2000000LL   /* whole wiggle: 2 s */
static volatile int64_t s_happy_start_us;   /* 0 = not running */

void stackchan_happy_motion(void)
{
    if (!s_servos_ready) {
        return;
    }
    /* Never wiggle while talking (owner report 2026-12-13): a happy
     * face sent right before/after a device.speak used to mix the
     * wiggle into the speech. The face still happens; the head motion
     * is skipped, and stackchan_face.c likewise skips the meow. */
    if (muse_hatch_speak_playing() || muse_state_mode(NULL) == MUSE_MODE_SPEAKING) {
        return;
    }
    int64_t now = esp_timer_get_time();
    if (now < s_look_until_us) {
        return;   /* an explicit look aim wins */
    }
    if (s_happy_start_us && now - s_happy_start_us < 3000000) {
        return;   /* already wiggling (or just did): don't stack */
    }
    s_happy_start_us = now;
}

/* Interpolated yaw/pitch raw targets for the wiggle at elapsed_us, or
 * false once it is over. */
static bool happy_motion_targets(int64_t elapsed_us, int *yaw_raw, int *pitch_raw)
{
    static const struct { int32_t ms; int16_t yaw; int16_t pitch; } keys[] = {
        {    0,   0,  0 },
        {  350, -40, -16 },
        {  750,  40, -16 },
        { 1150, -28,  -8 },
        { 1550,  28,  -8 },
        { 2000,   0,  0 },
    };
    int32_t ms = (int32_t)(elapsed_us / 1000);
    if (ms < 0 || ms >= 2000) {
        return false;
    }
    for (size_t i = 1; i < sizeof(keys) / sizeof(keys[0]); i++) {
        if (ms <= keys[i].ms) {
            float f = (float)(ms - keys[i - 1].ms) / (float)(keys[i].ms - keys[i - 1].ms);
            *yaw_raw = YAW_CENTER + (int)(keys[i - 1].yaw + f * (keys[i].yaw - keys[i - 1].yaw));
            *pitch_raw = PITCH_CENTER + (int)(keys[i - 1].pitch + f * (keys[i].pitch - keys[i - 1].pitch));
            return true;
        }
    }
    return false;
}

/* -------------------------------------------------------------------------
 * Feetech SCS0009 Serial Bus Servo Driver (with Pitch Stall Protection)
 * ------------------------------------------------------------------------- */

static int clamp_int(int val, int min_val, int max_val)
{
    return val < min_val ? min_val : (val > max_val ? max_val : val);
}

static void scs_uart_init(void)
{
    const uart_config_t uart_cfg = {
        .baud_rate = SCS_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(SCS_UART_NUM, 256, 256, 0, NULL, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "UART driver install failed: %s", esp_err_to_name(err));
        return;
    }

    err = uart_param_config(SCS_UART_NUM, &uart_cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "UART param config failed: %s", esp_err_to_name(err));
        uart_driver_delete(SCS_UART_NUM);
        return;
    }

    err = uart_set_pin(SCS_UART_NUM, SCS_TX_PIN, SCS_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "UART set pin failed: %s", esp_err_to_name(err));
        uart_driver_delete(SCS_UART_NUM);
        return;
    }

    s_servos_ready = true;
    ESP_LOGI(TAG, "Servos UART1 initialized on TX=%d, RX=%d @ %d baud", SCS_TX_PIN, SCS_RX_PIN, SCS_BAUD_RATE);
}

/* Every goal position goes out here, and each servo's stays inside its fixed
 * window whoever asked for it: the head never reaches the base. */
static void scs_write_pos(uint8_t id, uint16_t pos, uint16_t time, uint16_t speed)
{
    if (!s_servos_ready) {
        return;
    }
    if (id == SERVO_ID_PITCH) {
        pos = (uint16_t)clamp_int(pos, PITCH_MIN, PITCH_MAX);
    } else if (id == SERVO_ID_YAW) {
        pos = (uint16_t)clamp_int(pos, YAW_MIN, YAW_MAX);
    }

    uint8_t buf[13];
    buf[0] = 0xFF;
    buf[1] = 0xFF;
    buf[2] = id;
    buf[3] = 9;   /* Length: 6 data bytes + 1 MemAddr + 1 Fun + 1 Checksum */
    buf[4] = SCS_INST_WRITE;
    buf[5] = SCSCL_GOAL_POSITION_L;
    buf[6] = (uint8_t)((pos >> 8) & 0xFF);
    buf[7] = (uint8_t)(pos & 0xFF);
    buf[8] = (uint8_t)((time >> 8) & 0xFF);
    buf[9] = (uint8_t)(time & 0xFF);
    buf[10] = (uint8_t)((speed >> 8) & 0xFF);
    buf[11] = (uint8_t)(speed & 0xFF);

    uint8_t sum = 0;
    for (int i = 2; i <= 11; i++) {
        sum += buf[i];
    }
    buf[12] = (uint8_t)(~sum);

    uart_write_bytes(SCS_UART_NUM, (const char *)buf, sizeof(buf));
}

static void scs_set_torque(uint8_t id, bool enable)
{
    if (!s_servos_ready) {
        return;
    }

    uint8_t buf[8];
    buf[0] = 0xFF;
    buf[1] = 0xFF;
    buf[2] = id;
    buf[3] = 4;   /* Length */
    buf[4] = SCS_INST_WRITE;
    buf[5] = SCSCL_TORQUE_ENABLE;
    buf[6] = enable ? 1 : 0;
    buf[7] = (uint8_t)(~(id + 4 + SCS_INST_WRITE + SCSCL_TORQUE_ENABLE + (enable ? 1 : 0)));

    uart_write_bytes(SCS_UART_NUM, (const char *)buf, sizeof(buf));
}

/* Read SCSCL feedback registers 56..70 (position, load, current). Returns true on valid reply. */
static bool scs_read_feedback(uint8_t id, int *pos_out, int *load_abs_out, int *current_abs_out)
{
    if (!s_servos_ready || !s_py32_dev) {
        return false;
    }

    uint8_t req[8];
    req[0] = 0xFF;
    req[1] = 0xFF;
    req[2] = id;
    req[3] = 4;
    req[4] = SCS_INST_READ;
    req[5] = SCSCL_PRESENT_POS_L;
    req[6] = SCSCL_FEEDBACK_LEN;
    req[7] = (uint8_t)(~(id + 4 + SCS_INST_READ + SCSCL_PRESENT_POS_L + SCSCL_FEEDBACK_LEN));

    uart_flush_input(SCS_UART_NUM);
    uart_write_bytes(SCS_UART_NUM, (const char *)req, sizeof(req));
    uart_wait_tx_done(SCS_UART_NUM, pdMS_TO_TICKS(10));

    /* Read up to 48 bytes (covers optional 8-byte half-duplex TX echo + 21-byte reply). */
    uint8_t rx[48];
    int total = 0;
    int64_t deadline = esp_timer_get_time() + 12000; /* 12 ms */
    while (total < (int)sizeof(rx) && esp_timer_get_time() < deadline) {
        int n = uart_read_bytes(SCS_UART_NUM, rx + total, sizeof(rx) - total, pdMS_TO_TICKS(2));
        if (n > 0) {
            total += n;
            /* Stop early once a complete status frame is in the buffer. */
            if (total >= 6 + SCSCL_FEEDBACK_LEN) {
                for (int i = 0; i <= total - (6 + SCSCL_FEEDBACK_LEN); i++) {
                    if (rx[i] == 0xFF && rx[i + 1] == 0xFF && rx[i + 2] == id &&
                        rx[i + 3] == SCSCL_FEEDBACK_LEN + 2) {
                        uint8_t sum = 0;
                        for (int k = 2; k < 5 + SCSCL_FEEDBACK_LEN; k++) {
                            sum += rx[i + k];
                        }
                        if ((uint8_t)(~sum) == rx[i + 5 + SCSCL_FEEDBACK_LEN]) {
                            const uint8_t *m = &rx[i + 5];
                            int pos = ((int)m[0] << 8) | m[1];
                            int load = ((int)m[4] << 8) | m[5];
                            int cur = ((int)m[13] << 8) | m[14];
                            if (pos < 0 || pos > 1000) {
                                return false;
                            }
                            *pos_out = pos;
                            *load_abs_out = load & 0x3FF;     /* bit 10 is direction sign */
                            *current_abs_out = cur & 0x7FFF;  /* bit 15 is direction sign */
                            return true;
                        }
                    }
                }
            }
        }
    }
    return false;
}

static void pitch_stall_reset(void)
{
    s_pitch_stall.valid = false;
    s_pitch_stall.last_dir = 0;
    s_pitch_stall.confirm_count = 0;
}

/* Check pitch servo feedback for mechanical stall; returns true if stalled and held in place. */
static bool pitch_check_stall(int target_raw_pos)
{
    int current_pos = 0, load_abs = 0, current_abs = 0;
    /* Only a position inside the fixed window can become a limit, as in the
     * vendor's firmware: the head moved outside it by hand (torque off) is
     * driven back in, not held there. */
    if (!scs_read_feedback(SERVO_ID_PITCH, &current_pos, &load_abs, &current_abs) ||
        current_pos < PITCH_MIN || current_pos > PITCH_MAX) {
        pitch_stall_reset();
        return false;
    }

    int target_delta = target_raw_pos - current_pos;
    if (abs(target_delta) < STALL_MIN_TARGET_DELTA_RAW) {
        pitch_stall_reset();
        return false;
    }

    int dir = target_delta > 0 ? 1 : -1;
    if (s_pitch_stall.valid && dir == s_pitch_stall.last_dir) {
        int pos_delta = abs(current_pos - s_pitch_stall.last_pos);
        bool stuck = pos_delta <= STALL_MAX_POS_DELTA_RAW;
        bool cur_spike = current_abs >= STALL_CURRENT_ABS_THRESH ||
                         (current_abs - s_pitch_stall.last_current_abs) >= STALL_CURRENT_RISE_THRESH;
        bool load_spike = load_abs >= STALL_LOAD_ABS_THRESH ||
                          (load_abs - s_pitch_stall.last_load_abs) >= STALL_LOAD_RISE_THRESH;
        if (stuck && (cur_spike || load_spike)) {
            s_pitch_stall.confirm_count++;
        } else if (pos_delta > STALL_MAX_POS_DELTA_RAW) {
            s_pitch_stall.confirm_count = 0;
        }
    } else {
        s_pitch_stall.confirm_count = 0;
    }

    s_pitch_stall.last_pos = current_pos;
    s_pitch_stall.last_current_abs = current_abs;
    s_pitch_stall.last_load_abs = load_abs;
    s_pitch_stall.last_dir = dir;
    s_pitch_stall.valid = true;

    if (s_pitch_stall.confirm_count < STALL_CONFIRM_SAMPLES) {
        return false;
    }

    if (dir > 0 && current_pos < s_pitch_stall.runtime_max) {
        s_pitch_stall.runtime_max = current_pos;
    } else if (dir < 0 && current_pos > s_pitch_stall.runtime_min) {
        s_pitch_stall.runtime_min = current_pos;
    }
    pitch_stall_reset();
    scs_write_pos(SERVO_ID_PITCH, (uint16_t)current_pos, 20, 0);
    ESP_LOGW(TAG, "Pitch stall detected at raw=%d (dir=%d, cur=%d, load=%d); clamped to [%d, %d]",
             current_pos, dir, current_abs, load_abs,
             s_pitch_stall.runtime_min, s_pitch_stall.runtime_max);
    return true;
}

/* -------------------------------------------------------------------------
 * PY32L020 Base IO Expander & WS2812C LED Driver
 * ------------------------------------------------------------------------- */

static esp_err_t py32_write_reg(uint8_t reg, const uint8_t *data, size_t len)
{
    if (!s_py32_dev) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t buf[68];
    if (len + 1 > sizeof(buf)) {
        return ESP_ERR_NO_MEM;
    }
    buf[0] = reg;
    memcpy(buf + 1, data, len);
    return i2c_master_transmit(s_py32_dev, buf, len + 1, 50);
}

static esp_err_t py32_write_reg8(uint8_t reg, uint8_t val)
{
    return py32_write_reg(reg, &val, 1);
}

static bool py32_read_reg8(uint8_t reg, uint8_t *val_out)
{
    if (!s_py32_dev) {
        return false;
    }
    return i2c_master_transmit_receive(s_py32_dev, &reg, 1, val_out, 1, 50) == ESP_OK;
}

static void py32_set_bit(uint8_t reg, uint8_t mask, bool high)
{
    uint8_t val = 0;
    if (!py32_read_reg8(reg, &val)) {
        val = 0;
    }
    if (high) {
        val |= mask;
    } else {
        val &= (uint8_t)(~mask);
    }
    py32_write_reg8(reg, val);
}

static void stackchan_set_leds_rgb(uint8_t r, uint8_t g, uint8_t b);

static void py32_init(i2c_master_bus_handle_t bus)
{
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = PY32_I2C_ADDR,
        .scl_speed_hz = 100000,
    };

    if (i2c_master_bus_add_device(bus, &dev_cfg, &s_py32_dev) != ESP_OK) {
        ESP_LOGW(TAG, "PY32 base IO expander add device failed");
        s_py32_dev = NULL;
        return;
    }

    /* PY32 MCU on the robot base may boot slowly; retry version read for ~1.2 s (as M5Stack does). */
    uint8_t version = 0;
    bool found = false;
    int64_t deadline = esp_timer_get_time() + (int64_t)PY32_BOOT_TIMEOUT_MS * 1000;
    while (true) {
        if (py32_read_reg8(PY32_REG_VERSION, &version) && version != 0x00 && version != 0xFF) {
            found = true;
            break;
        }
        if (esp_timer_get_time() >= deadline) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(PY32_BOOT_RETRY_MS));
    }

    if (!found) {
        ESP_LOGI(TAG, "PY32 base not responding at 0x%02X after %d ms (standalone CoreS3)",
                 PY32_I2C_ADDR, PY32_BOOT_TIMEOUT_MS);
        i2c_master_bus_rm_device(s_py32_dev);
        s_py32_dev = NULL;
        return;
    }

    /* Configure Pin 0 (VM_EN - Servo motor power) as output, pull-up, High */
    py32_set_bit(PY32_REG_GPIO_M_L, 0x01, true);   /* Pin 0 output */
    py32_set_bit(PY32_REG_GPIO_PU_L, 0x01, true);  /* Pull-up */
    py32_set_bit(PY32_REG_GPIO_O_L, 0x01, true);   /* High -> enable servo power */
    vTaskDelay(pdMS_TO_TICKS(200));

    /* Configure Pin 13 (RGB LED) as output, pull-up, push-pull. The
     * pull-down must be cleared too (M5's BSP init order, and the old
     * MuseChan fork's base_leds_init): left enabled it fights the LED
     * data line and the base LEDs stay dark. */
    py32_set_bit(PY32_REG_GPIO_M_H, 0x20, true);   /* Pin 13 (bit 5 of high reg) */
    py32_set_bit(PY32_REG_GPIO_PU_H, 0x20, true);
    py32_set_bit(PY32_REG_GPIO_PD_H, 0x20, false); /* No pull-down */
    py32_set_bit(PY32_REG_GPIO_DRV_H, 0x20, false);/* Push-pull */

    /* Set LED count to 12 and clear */
    py32_write_reg8(PY32_REG_LED_CFG, PY32_LED_COUNT & 0x3F);
    vTaskDelay(pdMS_TO_TICKS(50));
    stackchan_set_leds_rgb(0, 0, 0);

    /* Boot self-test: one bright amber flash so a dark base is visible
     * as an LED-path fault, not a mode/pattern question. */
    stackchan_set_leds_rgb(255, 140, 0);
    vTaskDelay(pdMS_TO_TICKS(600));
    stackchan_set_leds_rgb(0, 0, 0);

    ESP_LOGI(TAG, "PY32 base IO expander initialized (ver=0x%02X, servo power on, 12 LEDs ready)", version);
}

static void stackchan_set_leds_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_py32_dev) {
        return;
    }
    /* Convert RGB888 to RGB565 */
    uint16_t c565 = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
    uint8_t ram[PY32_LED_COUNT * 2];
    for (int i = 0; i < PY32_LED_COUNT; i++) {
        ram[i * 2] = (uint8_t)(c565 & 0xFF);
        ram[i * 2 + 1] = (uint8_t)((c565 >> 8) & 0xFF);
    }
    esp_err_t err = py32_write_reg(PY32_REG_LED_RAM_START, ram, sizeof(ram));
    if (err == ESP_OK) {
        /* Trigger refresh: bit 6 of REG_LED_CFG */
        err = py32_write_reg8(PY32_REG_LED_CFG, (PY32_LED_COUNT & 0x3F) | (1 << 6));
    }
    if (err != ESP_OK) {
        static bool warned;
        if (!warned) {
            warned = true;
            ESP_LOGW(TAG, "base LED write failed: %s", esp_err_to_name(err));
        }
    }
}

/* -------------------------------------------------------------------------
 * Background Motion & Expressive State Animation Task
 * ------------------------------------------------------------------------- */

static void stackchan_motion_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Stack-Chan motion & LED task started (power-save enabled)");

    /* Center servos at startup */
    vTaskDelay(pdMS_TO_TICKS(300));
    scs_set_torque(SERVO_ID_YAW, true);
    scs_set_torque(SERVO_ID_PITCH, true);
    scs_write_pos(SERVO_ID_YAW, YAW_CENTER, 60, 0);
    scs_write_pos(SERVO_ID_PITCH, PITCH_CENTER, 60, 0);
    stackchan_set_leds_rgb(0, 30, 45);

    uint32_t tick = 0;
    muse_mode_t prev_mode = MUSE_MODE_BOOT;
    bool torque_active = true;
    uint32_t idle_settle_ticks = 0;
    int last_yaw = -1, last_pitch = -1;   /* last goals written; -1 = none */
    int prev_target_yaw = YAW_CENTER, prev_target_pitch = PITCH_CENTER;
    uint32_t last_move_tick = 0;   /* last tick the goal changed (start-up centring counts) */
    bool led_blink_override = false;   /* servo blink owns the LEDs this tick */
    bool prev_speak_blink = false;     /* for speak-blink edge logs */
    bool prev_capture_blink = false;   /* for capture-blink edge logs */
    bool quiet = false;   /* asleep or off: torque and LEDs off, and nothing written */

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(40)); /* 25 Hz loop */
        if (s_motion_stop) {
            s_motion_stopped = true;
            while (s_motion_stop) {
                ulTaskNotifyTake(pdTRUE, portMAX_DELAY);   /* power_off writes now; it wakes us if it fails */
            }
            s_motion_stopped = false;
            quiet = true;   /* power_off released torque and turned the LEDs off */
            torque_active = false;
        }
        tick++;

        float secs_in_mode = 0.0f;
        muse_mode_t mode = muse_state_mode(&secs_in_mode);

        /* Asleep (the screen dark) or powered off: torque and LEDs off once,
         * then no servo or LED writes until it wakes. */
        if (mode == MUSE_MODE_OFF ||
            (muse_state_asleep() && !muse_hatch_speak_playing() && !s_capture_active)) {
            if (!quiet) {
                scs_set_torque(SERVO_ID_YAW, false);
                scs_set_torque(SERVO_ID_PITCH, false);
                stackchan_set_leds_rgb(0, 0, 0);
                pitch_stall_reset();
                torque_active = false;
                quiet = true;
            }
            continue;
        }
        bool woke = quiet;   /* as on a mode change: the mode takes torque back */
        quiet = false;
        float level = muse_state_level();
        float t = (float)(esp_timer_get_time() % 31415926) / 1000000.0f;

        /* Check battery power */
        muse_power_t power = muse_state_power();
        bool on_battery = !power.usb;
        bool low_battery = on_battery && ((power.battery_pct >= 0 && power.battery_pct <= 20) ||
                                          (power.battery_mv > 0 && power.battery_mv <= 3500));

        /* Low battery safety guard: release servo torque and turn off LEDs to protect battery cell */
        if (low_battery && torque_active) {
            ESP_LOGW(TAG, "Battery LOW (%d%%, %d mV): releasing servo torque",
                     power.battery_pct, power.battery_mv);
            scs_set_torque(SERVO_ID_YAW, false);
            scs_set_torque(SERVO_ID_PITCH, false);
            stackchan_set_leds_rgb(0, 0, 0);
            pitch_stall_reset();
            torque_active = false;
        }

        if (mode != prev_mode || woke) {
            ESP_LOGD(TAG, "Mode changed: %d -> %d", prev_mode, mode);
            /* Quiet head (owner request): mode changes never take torque.
             * Only an explicit stackchan.look (below) and the start-up
             * centring move the servos; otherwise torque stays released
             * so the head is silent. */
            prev_mode = mode;
        }

        int target_yaw = YAW_CENTER;
        int target_pitch = PITCH_CENTER;

        switch (mode) {
        case MUSE_MODE_BOOT: {
            target_yaw = YAW_CENTER;
            target_pitch = PITCH_CENTER;
            float pulse = 0.5f + 0.5f * sinf(t * 4.0f);
            stackchan_set_leds_rgb((uint8_t)(40 * pulse), (uint8_t)(30 * pulse), (uint8_t)(5 * pulse));
            break;
        }

        case MUSE_MODE_IDLE: {
            /* Quiet head: no periodic glance. Torque release after
             * centring is handled generically below. */
            target_pitch = PITCH_CENTER;
            target_yaw = YAW_CENTER;
            break;
        }

        case MUSE_MODE_LISTENING: {
            if (low_battery) {
                stackchan_set_leds_rgb(0, 0, 0);
                break;
            }
            /* Quiet head: no attentive nodding; LEDs only. */
            target_pitch = PITCH_CENTER;
            target_yaw = YAW_CENTER;

            /* Soft glowing blue LEDs indicating active listening */
            float pulse = 0.6f + 0.4f * sinf(t * 3.5f);
            stackchan_set_leds_rgb(0, (uint8_t)(25 * pulse), (uint8_t)(90 * pulse));
            break;
        }

        case MUSE_MODE_THINKING: {
            if (low_battery) {
                stackchan_set_leds_rgb(0, 0, 0);
                break;
            }
            /* Quiet head: no curious tilting; LEDs only. */
            target_yaw = YAW_CENTER;
            target_pitch = PITCH_CENTER;

            /* Soft purple / magenta shimmer */
            float pulse = 0.5f + 0.5f * sinf(t * 4.0f);
            stackchan_set_leds_rgb((uint8_t)(70 * pulse), (uint8_t)(15 * pulse), (uint8_t)(75 * pulse));
            break;
        }

        case MUSE_MODE_SPEAKING: {
            if (low_battery) {
                stackchan_set_leds_rgb(0, 0, 0);
                break;
            }
            /* Quiet head: no conversational micro-movements; LEDs only. */
            target_pitch = PITCH_CENTER;
            target_yaw = YAW_CENTER;

            /* Cheerful friendly turquoise LEDs reacting to speech level,
             * blinking while speaking (owner request): ~2 Hz square wave
             * at this task's 25 Hz tick, dim (not dark) in the off phase
             * so it reads as a blink, not a dropout. device.speak sets
             * this mode too, so announcements blink the same way. */
            uint8_t brightness = (uint8_t)(170 + 85.0f * level);
            if ((tick / 6) % 2 == 0) {
                stackchan_set_leds_rgb(0, brightness, (uint8_t)(brightness * 0.75f));
            } else {
                stackchan_set_leds_rgb(0, 12, 9);
            }
            break;
        }

        default:
            target_yaw = YAW_CENTER;
            target_pitch = PITCH_CENTER;
            stackchan_set_leds_rgb(0, 0, 0);
            break;
        }

        /* stackchan.look override: hold the commanded aim (torque back on
         * even from idle) until it expires. Below it, the happy wiggle:
         * a 2 s small head movement on the happy face / head pat. These
         * are the only things that move the head besides the start-up
         * centring, and an explicit look cancels a running wiggle. */
        bool look_active = esp_timer_get_time() < s_look_until_us && !low_battery;
        bool happy_active = false;
        /* Speech cancels a running wiggle too: if playback starts
         * mid-wiggle, stop it and let the centre target + settle
         * below bring the head back to front. */
        bool talking = mode == MUSE_MODE_SPEAKING || muse_hatch_speak_playing();
        if (look_active || low_battery || talking) {
            s_happy_start_us = 0;
        } else if (s_happy_start_us) {
            happy_active = happy_motion_targets(esp_timer_get_time() - s_happy_start_us,
                                                &target_yaw, &target_pitch);
            if (!happy_active) {
                s_happy_start_us = 0;   /* done: centre + settle + release below */
            }
        }
        if (look_active || happy_active) {
            if (look_active) {
                target_yaw = s_look_yaw_raw;
                target_pitch = s_look_pitch_raw;
            }
            if (!torque_active) {
                scs_set_torque(SERVO_ID_YAW, true);
                scs_set_torque(SERVO_ID_PITCH, true);
                pitch_stall_reset();
                torque_active = true;
                last_yaw = last_pitch = -1;   /* force a fresh goal write */
            }
            idle_settle_ticks = 0;
        } else if (torque_active) {
            /* No look in effect: the target is centre (above). Give the
             * head ~1.4 s to get there, then release torque so the servos
             * go completely silent, whatever the mode. */
            if (++idle_settle_ticks > 35) {
                scs_set_torque(SERVO_ID_YAW, false);
                scs_set_torque(SERVO_ID_PITCH, false);
                pitch_stall_reset();
                torque_active = false;
                last_yaw = last_pitch = -1;
                if (mode == MUSE_MODE_IDLE) {
                    stackchan_set_leds_rgb(0, 0, 0); /* LEDs off in idle */
                }
            }
        }

        /* Apply safety clamps (including runtime pitch stall limits) */
        target_yaw = clamp_int(target_yaw, YAW_MIN, YAW_MAX);
        target_pitch = clamp_int(target_pitch, s_pitch_stall.runtime_min, s_pitch_stall.runtime_max);

        /* Servo-motion LED blink (owner request): while the head is
         * actually moving -- the goal changed within the last second
         * (a look aim, the happy wiggle's moving targets, the return
         * to centre, the start-up centring) and torque is on -- blink
         * warm amber at ~2 Hz, overriding the mode pattern above.
         * Speaking keeps its own turquoise blink, and a held look
         * (goal static) stops blinking once the head arrives. */
        if (target_yaw != prev_target_yaw || target_pitch != prev_target_pitch) {
            prev_target_yaw = target_yaw;
            prev_target_pitch = target_pitch;
            last_move_tick = tick;
        }
        bool servo_blink = torque_active && !low_battery &&
                           mode != MUSE_MODE_SPEAKING && tick - last_move_tick < 25;
        if (servo_blink) {
            if ((tick / 6) % 2 == 0) {
                stackchan_set_leds_rgb(180, 100, 0);
            } else {
                stackchan_set_leds_rgb(0, 0, 0);
            }
        } else if (led_blink_override && mode == MUSE_MODE_IDLE) {
            /* Blink window over in idle (whose pattern writes nothing):
             * don't leave the amber phase lit during a held look. Other
             * modes repaint their pattern every tick anyway. */
            stackchan_set_leds_rgb(0, 0, 0);
        }
        led_blink_override = servo_blink;

        /* device.speak playback blink (owner request): keyed off the
         * announcement actually playing, not the conversation mode, so
         * it lights even if the mode has already fallen back to idle
         * or the screen dozed. Same turquoise ~2 Hz as speaking. */
        bool speak_blink = muse_hatch_speak_playing() && !low_battery;
        if (speak_blink != prev_speak_blink) {
            ESP_LOGI(TAG, "speak LED blink %s", speak_blink ? "on" : "off");
            prev_speak_blink = speak_blink;
        }
        if (speak_blink) {
            if ((tick / 6) % 2 == 0) {
                stackchan_set_leds_rgb(0, 255, 190);
            } else {
                stackchan_set_leds_rgb(0, 20, 15);
            }
            led_blink_override = true;
        }

        /* Capture blink: white ~4 Hz while camera.capture runs, so a
         * photo being taken is visible without a face/mode switch
         * (that panicked during capture). Priority: speech turquoise
         * above wins; this overrides the servo amber and the mode
         * pattern. When it ends in idle, the led_blink_override clear
         * above turns the LEDs off; other modes repaint every tick. */
        bool capture_blink = s_capture_active && !low_battery &&
                             !speak_blink && mode != MUSE_MODE_SPEAKING;
        if (capture_blink != prev_capture_blink) {
            ESP_LOGI(TAG, "capture LED blink %s", capture_blink ? "on" : "off");
            prev_capture_blink = capture_blink;
        }
        if (capture_blink) {
            if ((tick / 3) % 2 == 0) {
                stackchan_set_leds_rgb(200, 200, 200);
            } else {
                stackchan_set_leds_rgb(0, 0, 0);
            }
            led_blink_override = true;
        }

        /* Write goals only when they change (plus a 1 s refresh while
         * holding a look, which also re-checks pitch stall): re-sending
         * the same goal at 12.5 Hz keeps the servos audibly busy. */
        if (torque_active && !low_battery && (tick % 2 == 0) &&
            (target_yaw != last_yaw || target_pitch != last_pitch || tick % 25 == 0)) {
            scs_write_pos(SERVO_ID_YAW, (uint16_t)target_yaw, 35, 0);
            last_yaw = target_yaw;
            if (!pitch_check_stall(target_pitch)) {
                scs_write_pos(SERVO_ID_PITCH, (uint16_t)target_pitch, 35, 0);
                last_pitch = target_pitch;
            }
        }
    }
}

/* -------------------------------------------------------------------------
 * Muse Board Interface Implementation
 * ------------------------------------------------------------------------- */

#if CONFIG_MUSE_STACKCHAN_CAMERA
static void stackchan_camera_power(void)
{
    (void)bsp_feature_enable(BSP_FEATURE_CAMERA, true);
}
#endif

/* The base LEDs run on the 5 V bus rail: AW9523 P1_7 (BOOST_EN, the
 * SY7088 boost) and P0_1 (BUS_OUT_EN) must both be on, as in M5Unified
 * and the old MuseChan fork. The espressif BSP never touches either
 * pin, so without this the PY32 LED engine runs but the LEDs stay
 * dark (the servos have their own VM_EN rail and keep working). */
static void base_5v_enable(void)
{
    /* Go through the BSP's esp_io_expander handle, NOT raw register
     * writes: the AW9523 driver caches the direction/output registers
     * and rewrites them wholesale on every bsp_feature_enable() (LCD,
     * touch, speaker, mic, camera...), so bits set behind its back --
     * as a raw read-modify-write does -- are silently cleared the next
     * time any feature is enabled. That is why the LEDs lit at boot
     * (self-test, before the camera/speaker enables) but stayed dark
     * while device.speak played: opening the speaker turned the 5 V
     * rail back off. Setting the pins through the driver keeps its
     * cache in sync, so later feature enables preserve them.
     * BUS_OUT_EN = AW9523 P0_1 (pin 1), BOOST_EN = P1_7 (pin 15). */
    esp_io_expander_handle_t io = bsp_io_expander_init();
    if (!io) {
        ESP_LOGW(TAG, "io expander unavailable; base 5V rail not enabled");
        return;
    }
    const uint32_t rail = IO_EXPANDER_PIN_NUM_1 | IO_EXPANDER_PIN_NUM_15;
    esp_err_t err = esp_io_expander_set_dir(io, rail, IO_EXPANDER_OUTPUT);
    if (err == ESP_OK) {
        err = esp_io_expander_set_level(io, rail, 1);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "base 5V rail enable failed: %s", esp_err_to_name(err));
        return;
    }
    ESP_LOGI(TAG, "base 5V rail enabled (BOOST_EN + BUS_OUT_EN via io_expander)");
}

static esp_err_t init(void)
{
    ESP_RETURN_ON_ERROR(bsp_i2c_init(), TAG, "i2c init");
    base_5v_enable();

    /* Initialize AXP2101 PMU first for power sensing and power key */
    esp_err_t err = muse_pmu_init(bsp_i2c_get_handle(), true);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "PMU unavailable (%s): no talk button or battery status", esp_err_to_name(err));
    } else {
        s_pmu = true;
        (void)muse_pmu_set_key_shutdown(true);
    }

    /* Initialize PY32L020 Base IO Expander & WS2812C LEDs (with boot retry) */
    py32_init(bsp_i2c_get_handle());

    /* Head-pat reaction (Si12T touch -> happy face + meow, no head motion) */
    (void)stackchan_pet_start(bsp_i2c_get_handle());

    /* Boot beep: PC-98 style "pipo" once audio opens (owner request) */
    stackchan_boot_beep_start();

#if CONFIG_MUSE_STACKCHAN_CAMERA
    /* GC0308 camera: release its reset (AW9523 P1_0) and power the rail
     * (AXP2101 ALDO3 3.3 V) through the BSP, then register the backend.
     * Without this, camera.capture reports "camera unavailable". */
    err = bsp_feature_enable(BSP_FEATURE_CAMERA, true);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "camera power enable failed: %s", esp_err_to_name(err));
    }
    /* Re-assert rail + reset before every capture: the sensor is powered
     * down between captures and the shared PMU/expander may have been
     * touched since boot. A sensor left in reset floats the DVP pins. */
    camera_gc0308_set_power_cb(stackchan_camera_power);
    if (stackchan_camera_prepare() != ESP_OK) {
        ESP_LOGW(TAG, "Muse camera unavailable: no memory");
    } else {
        camera_register(camera_gc0308());
    }
#endif

    /* Initialize Servos UART (1 Mbps, GPIO 6 TX / GPIO 7 RX) */
    scs_uart_init();

    /* Spawn background motion & LED task */
    BaseType_t res = xTaskCreateWithCaps(stackchan_motion_task, "stk_act", 4096, NULL, 2, &s_motion_task, MUSE_BIG_CAPS);
    if (res != pdPASS) {
        res = xTaskCreate(stackchan_motion_task, "stk_act", 4096, NULL, 2, &s_motion_task);
        if (res != pdPASS) {
            ESP_LOGW(TAG, "Failed to create Stack-Chan motion task");
        }
    }

    return ESP_OK;
}

static lv_display_t *display_start(lv_indev_t **touch)
{
    bsp_display_cfg_t cfg = {
        .lvgl_port_cfg = ESP_LVGL_PORT_INIT_CONFIG(),
        .buffer_size = BSP_LCD_H_RES * CONFIG_BSP_LCD_DRAW_BUF_HEIGHT,
        .double_buffer = true,
        .flags = { .buff_dma = true, .buff_spiram = false },
    };
    cfg.lvgl_port_cfg.task_affinity = MUSE_UI_CORE;
    cfg.lvgl_port_cfg.task_priority = MUSE_UI_PRIORITY;
    cfg.lvgl_port_cfg.task_stack = 10240;
    lv_display_t *disp = bsp_display_start_with_config(&cfg);
    if (!disp) {
        return NULL;
    }
    *touch = bsp_display_get_input_dev();
    return *touch ? disp : NULL;
}

static bool display_lock(int timeout_ms)
{
    return bsp_display_lock(timeout_ms < 0 ? 0 : (uint32_t)timeout_ms);
}

static void set_brightness(int pct)
{
    bsp_display_brightness_set(pct);
}

static esp_err_t audio_init(esp_codec_dev_handle_t *spk, esp_codec_dev_handle_t *mic)
{
    const i2s_std_config_t cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(MUSE_AUDIO_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = BSP_I2S_MCLK,
            .bclk = BSP_I2S_SCLK,
            .ws = BSP_I2S_LCLK,
            .dout = BSP_I2S_DOUT,
            .din = BSP_I2S_DSIN,
        },
    };
    ESP_RETURN_ON_ERROR(bsp_audio_init(&cfg), TAG, "duplex audio init");
    *spk = s_spk = bsp_audio_codec_speaker_init();
    *mic = s_mic = bsp_audio_codec_microphone_init();
    return *spk && *mic ? ESP_OK : ESP_FAIL;
}

static void set_mic_gain(esp_codec_dev_handle_t mic, int db)
{
    db = (db / 3) * 3;
    esp_codec_dev_set_in_gain(mic, db == 33 ? 34.5f : (float)db);
}

static unsigned poll_buttons(void)
{
    static unsigned tick;
    if (!s_pmu || tick++ % PMU_KEY_EVERY) {
        return 0;
    }
    unsigned key = muse_pmu_poll_key();
    bool press = key & MUSE_PMU_KEY_PRESS, release = key & MUSE_PMU_KEY_RELEASE;
    if (press != release) {
        (void)muse_pmu_set_key_shutdown(release);
    }
    return (press ? MUSE_BTN_TALK_PRESS : 0) | (release ? MUSE_BTN_TALK_RELEASE : 0);
}

static esp_err_t read_power(muse_power_t *out)
{
    return s_pmu ? muse_pmu_read_power(out) : ESP_ERR_INVALID_STATE;
}

static esp_err_t power_off_now(void)
{
    ESP_RETURN_ON_ERROR(bsp_display_backlight_off(), TAG, "backlight off");
    bsp_display_lock(0);
    esp_err_t err = lvgl_port_stop();
    bsp_display_unlock();
    ESP_RETURN_ON_ERROR(err, TAG, "display stop");
    if (s_spk) {
        esp_codec_dev_close(s_spk);
    }
    if (s_mic) {
        esp_codec_dev_close(s_mic);
    }
    scs_set_torque(SERVO_ID_YAW, false);
    scs_set_torque(SERVO_ID_PITCH, false);
    stackchan_set_leds_rgb(0, 0, 0);
    return muse_pmu_power_off();
}

static esp_err_t power_off(void)
{
    ESP_RETURN_ON_FALSE(s_pmu, ESP_ERR_INVALID_STATE, TAG, "no PMU");
    /* The motion task stops between writes first, so power_off's own servo
     * and LED writes are the last ones. */
    if (s_motion_task) {
        s_motion_stop = true;
        for (int waited = 0; !s_motion_stopped && waited < MOTION_STOP_WAIT_MS; waited += 10) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    esp_err_t err = power_off_now();
    /* Only reached if it didn't power off: the motion task carries on. */
    s_motion_stop = false;
    if (s_motion_task) {
        xTaskNotifyGive(s_motion_task);
    }
    return err;
}

/* SAFE mode (muse_board_t.safe_display_off): the backlight off on the AXP2101. */
static void safe_display_off(void)
{
    if (bsp_i2c_init() == ESP_OK) {
        bsp_display_backlight_off();   /* the AXP2101's backlight LDO off (the BSP opens the PMU itself) */
    }
}

static const muse_board_t s_board = {
    .name = "M5Stack Stack-Chan",
    .width = BSP_LCD_H_RES,
    .height = BSP_LCD_V_RES,
    .round = false,
    .touch = true,
    .diagonal_in = 2.0f,
    .talk_button = "power",
    .talk_hint = { LV_ALIGN_TOP_LEFT, 8, 8 },
    .touch_talk = true,
    .frame_ms = 40,
    .init = init,
    .display_start = display_start,
    .display_lock = display_lock,
    .display_unlock = bsp_display_unlock,
    .set_brightness = set_brightness,
    .safe_display_off = safe_display_off,
    .audio_init = audio_init,
    .mic_slot = -1,
    .set_mic_gain = set_mic_gain,
    .poll_buttons = poll_buttons,
    .read_power = read_power,
    .charged = MUSE_CHARGED_DONE,   /* the AXP2101's charge-done state */
    .power_off = power_off,
};

const muse_board_t *muse_board_get(void)
{
    return &s_board;
}
