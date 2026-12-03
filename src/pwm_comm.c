/**
 * @file
 * @brief PWM communication component
 * @internal
 *
 * @copyright (C) 2025 Melexis N.V.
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
 *
 * @endinternal
 *
 * @ingroup lib_pwm_comm
 *
 * @details This file contains the implementations of the PWM communication component.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sdkconfig.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/mcpwm_cap.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

#include "pwm_comm.h"

static const char *TAG = "pwmcomm";

static uint32_t resolution = LEDC_TIMER_10_BIT;

static mcpwm_cap_timer_handle_t cap_timer = NULL;
static mcpwm_cap_channel_handle_t cap_chan_pos = NULL;
static mcpwm_cap_channel_handle_t cap_chan_neg = NULL;
static uint32_t cap_timer_res_hz = 0;

static portMUX_TYPE fg_spinlock = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t prev_pos_edge_ticks = 0;
static volatile uint32_t prev_period_ticks = 0;
static volatile uint32_t last_pos_edge_ticks = 0;
static volatile uint32_t high_ticks_pending = 0;
static volatile bool has_pos_edge = false;
static volatile bool has_neg_edge = false;
static uint32_t last_period_ticks = 0;
static uint32_t last_high_ticks = 0;
static int64_t last_pulse_time_us = 0;

static bool module_enabled = false;

static bool IRAM_ATTR fg_capture_cb(mcpwm_cap_channel_handle_t cap_channel,
                                    const mcpwm_capture_event_data_t *edata,
                                    void *user_data) {
    (void)cap_channel;
    (void)user_data;

    if (edata->cap_edge == MCPWM_CAP_EDGE_POS) {
        if (has_pos_edge) {
            uint32_t period_ticks = edata->cap_value - last_pos_edge_ticks;
            if (period_ticks > 0) {
                if (has_neg_edge && (high_ticks_pending <= period_ticks)) {
                    int64_t now = esp_timer_get_time();
                    portENTER_CRITICAL_ISR(&fg_spinlock);
                    last_period_ticks = period_ticks;
                    last_high_ticks = high_ticks_pending;
                    last_pulse_time_us = now;
                    portEXIT_CRITICAL_ISR(&fg_spinlock);
                }
                prev_pos_edge_ticks = last_pos_edge_ticks;
                prev_period_ticks = period_ticks;
            }
        }
        last_pos_edge_ticks = edata->cap_value;
        has_pos_edge = true;
        has_neg_edge = false;
    } else {
        if (has_pos_edge) {
            int32_t diff = (int32_t)(edata->cap_value - last_pos_edge_ticks);
            if (diff >= 0) {
                if (!has_neg_edge) {
                    high_ticks_pending = (uint32_t)diff;
                    has_neg_edge = true;
                }
            } else if (prev_period_ticks > 0) {
                /* NEG edge latched in hardware just before POS edge, but POS ISR ran first */
                uint32_t prev_high = edata->cap_value - prev_pos_edge_ticks;
                if (prev_high <= prev_period_ticks) {
                    int64_t now = esp_timer_get_time();
                    portENTER_CRITICAL_ISR(&fg_spinlock);
                    last_period_ticks = prev_period_ticks;
                    last_high_ticks = prev_high;
                    last_pulse_time_us = now;
                    portEXIT_CRITICAL_ISR(&fg_spinlock);
                }
            }
        }
    }

    return false;
}

esp_err_t pwmcomm_init(uint32_t frequency) {
    ledc_timer_config_t timer_conf = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = resolution,
        .freq_hz = frequency,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_conf));

    if (cap_timer == NULL) {
        mcpwm_capture_timer_config_t cap_timer_conf = {
            .clk_src = MCPWM_CAPTURE_CLK_SRC_DEFAULT,
            .group_id = 0,
        };
        ESP_ERROR_CHECK(mcpwm_new_capture_timer(&cap_timer_conf, &cap_timer));
        ESP_ERROR_CHECK(mcpwm_capture_timer_get_resolution(cap_timer, &cap_timer_res_hz));
    }

    portENTER_CRITICAL(&fg_spinlock);
    prev_pos_edge_ticks = 0;
    prev_period_ticks = 0;
    has_pos_edge = false;
    has_neg_edge = false;
    last_period_ticks = 0;
    last_high_ticks = 0;
    last_pulse_time_us = 0;
    portEXIT_CRITICAL(&fg_spinlock);
    module_enabled = false;

    ESP_LOGI(TAG, "Fan driver initialized: PWM on GPIO %d, FG on GPIO %d",
             CONFIG_PWM_COMM_TX, CONFIG_PWM_COMM_RX);

    return ESP_OK;
}

esp_err_t pwmcomm_enable(void) {
    if (module_enabled) {
        return ESP_OK;
    }

    esp_err_t err;

    ledc_channel_config_t ch_conf = {
        .gpio_num = CONFIG_PWM_COMM_TX,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
        .flags.output_invert = 0
    };
    err = ledc_channel_config(&ch_conf);

    if (err == ESP_OK) {
        mcpwm_capture_channel_config_t cap_pos_conf = {
            .gpio_num = CONFIG_PWM_COMM_RX,
            .prescale = 1,
            .flags.neg_edge = false,
            .flags.pos_edge = true,
            .flags.pull_up = true,
        };
        err = mcpwm_new_capture_channel(cap_timer, &cap_pos_conf, &cap_chan_pos);
    }

    if (err == ESP_OK) {
        mcpwm_capture_channel_config_t cap_neg_conf = {
            .gpio_num = CONFIG_PWM_COMM_RX,
            .prescale = 1,
            .flags.neg_edge = true,
            .flags.pos_edge = false,
            .flags.pull_up = true,
        };
        err = mcpwm_new_capture_channel(cap_timer, &cap_neg_conf, &cap_chan_neg);
    }

    if (err == ESP_OK) {
        mcpwm_capture_event_callbacks_t cbs = {
            .on_cap = fg_capture_cb,
        };
        err = mcpwm_capture_channel_register_event_callbacks(cap_chan_pos, &cbs, NULL);
        if (err == ESP_OK) {
            err = mcpwm_capture_channel_register_event_callbacks(cap_chan_neg, &cbs, NULL);
        }
    }

    if (err == ESP_OK) {
        err = mcpwm_capture_channel_enable(cap_chan_pos);
        if (err == ESP_OK) {
            err = mcpwm_capture_channel_enable(cap_chan_neg);
        }
    }

    if (err == ESP_OK) {
        err = mcpwm_capture_timer_enable(cap_timer);
    }

    if (err == ESP_OK) {
        err = mcpwm_capture_timer_start(cap_timer);
    }

    portENTER_CRITICAL(&fg_spinlock);
    prev_pos_edge_ticks = 0;
    prev_period_ticks = 0;
    has_pos_edge = false;
    has_neg_edge = false;
    last_period_ticks = 0;
    last_high_ticks = 0;
    last_pulse_time_us = 0;
    portEXIT_CRITICAL(&fg_spinlock);
    module_enabled = true;

    ESP_LOGI(TAG, "enabled");

    return err;
}

esp_err_t pwmcomm_disable(void) {
    if (!module_enabled) {
        return ESP_OK;
    }

    /* Stop PWM output (set duty to 0) */
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);

    /* Disable and delete MCPWM capture channels and stop timer */
    if (cap_chan_pos != NULL) {
        mcpwm_capture_channel_disable(cap_chan_pos);
        mcpwm_del_capture_channel(cap_chan_pos);
        cap_chan_pos = NULL;
    }

    if (cap_chan_neg != NULL) {
        mcpwm_capture_channel_disable(cap_chan_neg);
        mcpwm_del_capture_channel(cap_chan_neg);
        cap_chan_neg = NULL;
    }

    if (cap_timer != NULL) {
        mcpwm_capture_timer_stop(cap_timer);
        mcpwm_capture_timer_disable(cap_timer);
    }

    gpio_reset_pin(CONFIG_PWM_COMM_RX);
    gpio_reset_pin(CONFIG_PWM_COMM_TX);

    module_enabled = false;

    ESP_LOGI(TAG, "disabled");

    return ESP_OK;
}

bool pwmcomm_enabled(void) {
    return module_enabled;
}

esp_err_t pwmcomm_setFrequency(uint32_t frequency) {
    if (!module_enabled) {
        return ESP_ERR_INVALID_STATE;
    }

    return ledc_set_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, frequency);
}

uint32_t pwmcomm_getFrequency(void) {
    return ledc_get_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0);
}

esp_err_t pwmcomm_setDuty(uint32_t duty) {
    if (!module_enabled) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err;

    if (duty > ((1 << resolution) - 1)) {
        duty = (1 << resolution) - 1;
    }

    err = ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);

    if (err == ESP_OK) {
        err = ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    }

    return err;
}

uint32_t pwmcomm_getDuty(void) {
    return ledc_get_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

int32_t pwmcomm_getFgPeriod(void) {
    if (!module_enabled) {
        return -1;
    }

    portENTER_CRITICAL(&fg_spinlock);
    uint32_t period_ticks = last_period_ticks;
    int64_t pulse_time_us = last_pulse_time_us;
    portEXIT_CRITICAL(&fg_spinlock);

    if ((period_ticks == 0) || (cap_timer_res_hz == 0)) {
        return -1;
    }

    int64_t period_us = (((int64_t)period_ticks * 1000000LL) + (cap_timer_res_hz / 2)) / cap_timer_res_hz;
    int64_t now = esp_timer_get_time();
    if ((now - pulse_time_us) > (period_us * 5)) {
        /* no pulses for too long, probably stopped */
        return -1;
    }
    if ((period_us > INT32_MAX) || (period_us <= 0)) {
        return -1;
    }
    return (int32_t)period_us;
}

int32_t pwmcomm_getFgDuty(void) {
    if (!module_enabled) {
        return -1;
    }

    portENTER_CRITICAL(&fg_spinlock);
    uint32_t period_ticks = last_period_ticks;
    uint32_t high_ticks = last_high_ticks;
    int64_t pulse_time_us = last_pulse_time_us;
    portEXIT_CRITICAL(&fg_spinlock);

    if ((period_ticks == 0) || (cap_timer_res_hz == 0) || (high_ticks > period_ticks)) {
        return -1;
    }

    int64_t period_us = (((int64_t)period_ticks * 1000000LL) + (cap_timer_res_hz / 2)) / cap_timer_res_hz;
    int64_t now = esp_timer_get_time();
    if ((now - pulse_time_us) > (period_us * 5)) {
        /* no pulses for too long after at least 1 pulse was measured, return static pin level as 0% or 100% */
        return (gpio_get_level(CONFIG_PWM_COMM_RX) != 0) ? (1 << resolution) : 0;
    }

    uint32_t duty = (uint32_t)((((uint64_t)high_ticks * (1ULL << resolution)) + (period_ticks / 2)) / period_ticks);
    if (duty > (1U << resolution)) {
        duty = 1U << resolution;
    }
    return (int32_t)duty;
}
