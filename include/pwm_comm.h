/**
 * @file
 * @brief PWM communication component definitions.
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
 * @details This file contains the definitions of the PWM communication component.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** initialize the pwm communication module
 *
 * @param[in]  frequency  new frequency to output [Hz] (can later be changed via pwmcomm_setFrequency()).
 * @returns  error code representing the result of the action.
 */
esp_err_t pwmcomm_init(uint32_t frequency);

/** enable the pwm communication interface
 *
 * @returns  error code representing the result of the action.
 */
esp_err_t pwmcomm_enable(void);

/** disable the pwm communication interface
 *
 * @returns  error code representing the result of the action.
 */
esp_err_t pwmcomm_disable(void);

/** check whether the pwm communication interface is enabled
 *
 * @retval  true  interface is enabled.
 * @retval  false  otherwise
 */
bool pwmcomm_enabled(void);

/** change the PWM frequency
 *
 * You may want to call pwmcomm_disable() before changing frequencies if your system can’t
 * tolerate an abrupt frequency jump.
 *
 * @param[in]  frequency  new frequency to output [Hz].
 * @returns  error code representing the result of the action.
 */
esp_err_t pwmcomm_setFrequency(uint32_t frequency);

/** get the PWM frequency
 *
 * @returns  current frequency on the output [Hz].
 */
uint32_t pwmcomm_getFrequency(void);

/** change the PWM duty cycle
 *
 * @param[in]  duty  new duty cycle to output [duty/1024 %].
 * @returns  error code representing the result of the action.
 */
esp_err_t pwmcomm_setDuty(uint32_t duty);

/** get the PWM duty cycle
 *
 * @returns  current duty cycle on the output [duty/1024 %].
 */
uint32_t pwmcomm_getDuty(void);

/** get the last period information from the FG signal
 *
 * @returns  last period of the FG pulse [us] (-1 if unknown).
 */
int32_t pwmcomm_getFgPeriod(void);

/** get the last duty cycle information from the FG signal
 *
 * @returns  last duty cycle of the FG pulse [duty/1024 %] (-1 if unknown).
 */
int32_t pwmcomm_getFgDuty(void);

#ifdef __cplusplus
}
#endif
