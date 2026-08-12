#pragma once

/*
 * AT32M412 平台定义（AT32M412-LV-Motor-EV V1.0 评估板，AT32M412CBT7）。
 *
 * 与 Odriver/Platform/stm32g431.hpp 平行，实现 platform.hpp 定义的
 * motorcontrol_platform 接口。BSP 细节参考雅特力 pmsm_foc_magnetic_encoder 工程
 * （KTH7824 方案，已在 EV 板上跑通）。
 *
 * 关键硬件：
 *   - PWM：TMR1 中心对齐 + 互补输出 + 死区 + Break(CMP1)
 *   - 电流：TWO_SHUNT (U/V) + MOSFET RDS(ON)，ADC1/ADC2 注入采样
 *   - 编码器：KTH7824 (SPI2, CS=PA15)；增量接口 TMR3(PB4/PB5)，Index EXINT3(PB3)
 *   - 调试串口：USART1 (PB6 TX / PB7 RX)
 *   - LED：PC14 (ERROR)，PC15 (STATUS1)
 */

#include <stdbool.h>
#include <stdint.h>

#include "at32m412_416.h"
#include "cmsis_gcc.h"
#include "cmsis_os.h"

#include <Platform/product_config.h>


/* ========================================================================== */
/* 板卡基本信息                                                               */
/* ========================================================================== */

#define HW_VERSION_MAJOR          1
#define HW_VERSION_MINOR          0
#define HW_VERSION_VOLTAGE        24

#define AXIS_COUNT                1
#define GPIO_COUNT                17

/* 母线分压：V_SENSE_GAIN = 3.0/(47.0+3.0) = 0.06 */
#define VBUS_S_DIVIDER_RATIO      (50.0f / 3.0f)
/* MOSFET RDS(ON) 等效采样电阻 */
#define SHUNT_RESISTANCE          (0.0026f)
#define DEFAULT_BRAKE_RESISTANCE  (0.47f)
#define DEFAULT_ERROR_PIN         0
#define DEFAULT_MIN_DC_VOLTAGE    ODRIVE_AT32_MIN_DC_VOLTAGE

/* 电流采样有效电压范围（与 AT32 EV 板 OPA 输出范围对齐） */
#define CURRENT_SENSE_MIN_VOLT    (0.05f)
#define CURRENT_SENSE_MAX_VOLT    (3.25f)


/* ========================================================================== */
/* 控制定时器（TMR1）                                                         */
/* ========================================================================== */

#define TIM_TIME_BASE             TMR1
#define TIM_1_8_CLOCK_HZ          ODRIVE_AT32_CONTROL_TIMER_CLOCK_HZ
#define TIM_APB1_CLOCK_HZ         ODRIVE_AT32_APB1_TIMER_CLOCK_HZ
#define TIM_1_8_PERIOD_CLOCKS     ODRIVE_AT32_PWM_PERIOD_TICKS
#define TIM_1_8_RCR               ODRIVE_AT32_PWM_REPETITION_COUNTER

/* 控制环中断：TMR1 溢出（中心对齐下溢） */
#define ControlLoop_IRQHandler    TMR1_OVF_TMR10_IRQHandler
#define ControlLoop_IRQn          TMR1_OVF_TMR10_IRQn


/* ========================================================================== */
/* 默认GPIO功能                                                               */
/* ========================================================================== */

#ifdef __cplusplus
#include <MotorControl/odrive_types.hpp>

#define DEFAULT_GPIO_MODES \
    ODriveIntf::GPIO_MODE_UART_A, \
    ODriveIntf::GPIO_MODE_UART_A, \
    ODriveIntf::GPIO_MODE_DIGITAL, \
    ODriveIntf::GPIO_MODE_ANALOG_IN, \
    ODriveIntf::GPIO_MODE_ANALOG_IN, \
    ODriveIntf::GPIO_MODE_ANALOG_IN, \
    ODriveIntf::GPIO_MODE_DIGITAL, \
    ODriveIntf::GPIO_MODE_DIGITAL, \
    ODriveIntf::GPIO_MODE_DIGITAL, \
    ODriveIntf::GPIO_MODE_ENC0, \
    ODriveIntf::GPIO_MODE_ENC0, \
    ODriveIntf::GPIO_MODE_ENC0, \
    ODriveIntf::GPIO_MODE_DIGITAL, \
    ODriveIntf::GPIO_MODE_DIGITAL, \
    ODriveIntf::GPIO_MODE_DIGITAL, \
    ODriveIntf::GPIO_MODE_DIGITAL, \
    ODriveIntf::GPIO_MODE_DIGITAL,
#endif


/* ========================================================================== */
/* ADC与控制环调试数据                                                        */
/* ========================================================================== */

typedef struct {
    uint32_t config_mismatch_flags;
    uint32_t system_core_clock_hz;
    uint32_t tim1_arr_runtime;
    uint32_t tim1_rcr_runtime;

    uint32_t injected_count;
    uint32_t timer_update_count;
    uint32_t timer_update_missed_count;
    uint32_t control_loop_count;
    uint32_t adc_bad_timing_count;

    uint32_t current_valid_count;
    uint32_t current_invalid_count;

    uint32_t pwm_update_count;
    uint32_t adc_trigger_missed_count;
    uint32_t current_sample_count;
    uint32_t pwm_fallback_count;

    /* dc_calib 等待超时现场（调试用） */
    uint32_t adc_miss_elapsed_ticks;
    uint32_t adc_miss_adc2_sts;
    uint32_t adc_miss_adc1_sts;
    uint32_t adc_miss_tmr1_sts;
    uint32_t adc_miss_pcce_adc1;
    uint32_t adc_miss_pcce_adc2;

    bool counting_down;
    uint32_t pwm_ccr[3];

    uint16_t phase_raw[3];
    uint16_t command_raw;
    uint16_t vbus_raw;
    float vbus_voltage_v;

    float phase_current_a[3];
    float phase_current_b[3];
    float phase_current_c[3];
    float current_alpha_beta_a[2];
    float current_alpha_beta_b[2];
    float current_alpha_beta_c[2];
} odrive_board_adc_debug_t;

extern volatile odrive_board_adc_debug_t odrive_board_adc_debug;

/* ========================================================================== */
/* 平台级函数（由 at32m412.cpp 实现，供应用层调用）                           */
/* ========================================================================== */

#ifdef __cplusplus
extern "C" {
#endif

void system_init(void);
bool board_init(void);
void start_timers(void);
void start_adc_pwm(void);
void poll_regular_channels(void);
void odrive_tim1_update_irqhandler(void);
void odrive_tim1_break_irqhandler(void);
void odrive_adc_irqhandler(void);

void at32_debug_printf(const char* format, ...);

#ifdef __cplusplus
}
#endif

/* C++ 安全制动接口（与 stm32g431.hpp 一致） */
void safety_critical_arm_brake_resistor(void);
void safety_critical_disarm_brake_resistor(void);
void safety_critical_apply_brake_resistor_timings(
    uint32_t low_off, uint32_t high_on);
