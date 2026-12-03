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
#include <stdint.h>

#include "sdkconfig.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "pwm_comm.h"

static const char *TAG = "pwmcomm";

static uint32_t resolution = LEDC_TIMER_10_BIT;

static volatile int64_t last_pulse_time_us = 0;
static volatile int64_t last_period_us = 0;

static bool module_enabled = false;

/** filter glitches (~5 kHz max) */
#define FG_MIN_PULSE_INTERVAL_US 200

static void fg_gpio_isr(void *arg) {
    int64_t now = esp_timer_get_time();
    int64_t last = last_pulse_time_us;

    // Debounce / glitch filter
    if ((last != 0) && ((now - last) > FG_MIN_PULSE_INTERVAL_US)) {
        last_period_us = now - last;
    }

    last_pulse_time_us = now;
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

    static bool isr_service_installed = false;
    if (!isr_service_installed) {
        esp_err_t err = gpio_install_isr_service(0);
        if (err != ESP_ERR_INVALID_STATE) {
            ESP_ERROR_CHECK(err);
        }
        isr_service_installed = true;
    }

    last_pulse_time_us = 0;
    last_period_us = 0;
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
        gpio_config_t io_conf = {
            .pin_bit_mask = 1ULL << CONFIG_PWM_COMM_RX,
                .mode = GPIO_MODE_INPUT,
                .pull_up_en = true,
                .pull_down_en = false,
                .intr_type = GPIO_INTR_POSEDGE,
        };
        err = gpio_config(&io_conf);
    }

    if (err == ESP_OK) {
        err = gpio_isr_handler_add(CONFIG_PWM_COMM_RX, fg_gpio_isr, NULL);
    }

    last_pulse_time_us = 0;
    last_period_us = 0;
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

    /* Detach ISR and deinit FG pin */
    gpio_isr_handler_remove(CONFIG_PWM_COMM_RX);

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

    int64_t now = esp_timer_get_time();
    if ((now - last_pulse_time_us) > ((int64_t)last_period_us * 5)) {
        /* no pulses for too long, probably stopped */
        return -1;
    }
    if ((last_period_us > INT32_MAX) || (last_period_us <= 0)) {
        return -1;
    }
    return (int32_t)last_period_us;
}
