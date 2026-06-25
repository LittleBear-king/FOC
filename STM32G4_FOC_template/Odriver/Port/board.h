#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "stm32g4xx_hal.h"
#include "cmsis_os.h"
#include "tim.h"
#include "arm_math.h"

#ifndef osKernelSysTickFrequency
#define osKernelSysTickFrequency osKernelGetSysTimerFreq()
#endif

#define TIM_TIME_BASE TIM17

#define TIM_1_8_CLOCK_HZ        170000000UL
#define TIM_APB1_CLOCK_HZ       170000000UL
#define TIM_1_8_PERIOD_CLOCKS   8000UL
#define TIM_1_8_RCR             1UL

#define CONTROL_TIMER_PERIOD_TICKS \
    (2UL * TIM_1_8_PERIOD_CLOCKS * (TIM_1_8_RCR + 1UL))
#define MAX_CONTROL_LOOP_UPDATE_TO_CURRENT_UPDATE_DELTA \
    (TIM_1_8_PERIOD_CLOCKS / 2UL)

static const float current_meas_period =
    ((float)CONTROL_TIMER_PERIOD_TICKS / (float)TIM_1_8_CLOCK_HZ);
static const int current_meas_hz =
    (int)((float)TIM_1_8_CLOCK_HZ / (float)CONTROL_TIMER_PERIOD_TICKS);

#ifdef __cplusplus
struct CriticalSectionContext {
    CriticalSectionContext(const CriticalSectionContext&) = delete;
    CriticalSectionContext& operator=(const CriticalSectionContext&) = delete;

    CriticalSectionContext() : primask_(__get_PRIMASK()) {
        __disable_irq();
    }

    ~CriticalSectionContext() {
        if (primask_ == 0U) {
            __enable_irq();
        }
    }

    uint32_t primask_;
    bool exit_ = false;
};

#define CRITICAL_SECTION() \
    for (CriticalSectionContext __critical_section_context; \
         !__critical_section_context.exit_; \
         __critical_section_context.exit_ = true)
#endif
