/**
 * @file    foc_platform_stm32g4.c
 * @brief   STM32G4 HAL 平台适配实现，负责 PWM/ADC/COMP/Hall 与 FOC Runtime 对接。
 *
 * 关键函数:
 * - foc_platform_stm32g4_init_port(): 注册平台回调给 FOC Runtime。
 * - foc_platform_stm32g4_start(): 启动功率控制相关外设。
 * - foc_platform_stm32g4_control_timing_begin()/end(): 记录快环执行时间和周期裕量。
 */
#include "foc_platform_stm32g4.h"

#include <string.h>

#include "adc.h"
#include "comp.h"
#include "dac.h"
#include "gpio.h"
#include "main.h"
#include "opamp.h"
#include "tim.h"
#include "usart.h"

#include "common_perf.h"
#include "foc_config.h"
#include "foc_hall.h"
#include "foc_math.h"

typedef struct
{
    uint16_t latest_vbus_raw;
    uint16_t latest_command_raw;
    foc_hall_t hall;
    uint32_t hall_last_edge_cycle;
    bool pwm_outputs_enabled;
    common_perf_loop_t control_perf_loop;
    foc_platform_control_timing_t control_timing;
} foc_platform_stm32g4_context_t;

//static 
foc_platform_stm32g4_context_t g_platform_ctx;

static uint32_t foc_platform_stm32g4_seconds_to_cycles(float seconds)
{
    float cycles = seconds * (float)SystemCoreClock;

    if (cycles < 1.0f)
    {
        return 1U;
    }

    return (uint32_t)cycles;
}

static float foc_platform_stm32g4_cycles_to_seconds(uint32_t cycles)
{
    if (SystemCoreClock == 0U)
    {
        return 0.0f;
    }

    return (float)cycles / (float)SystemCoreClock;
}

static float foc_platform_stm32g4_cycles_to_us(uint32_t cycles)
{
    return foc_platform_stm32g4_cycles_to_seconds(cycles) * 1000000.0f;
}

static void foc_platform_stm32g4_control_timing_init(void)
{
    uint32_t execution_budget_cycles =
        foc_platform_stm32g4_seconds_to_cycles(FOC_CFG_SAMPLE_PERIOD_S *
                                               FOC_CFG_CONTROL_EXECUTION_BUDGET_RATIO);
    uint32_t period_limit_cycles =
        foc_platform_stm32g4_seconds_to_cycles(FOC_CFG_SAMPLE_PERIOD_S *
                                               FOC_CFG_CONTROL_PERIOD_LIMIT_RATIO);

    common_perf_init();
    common_perf_loop_init(&g_platform_ctx.control_perf_loop,
                          execution_budget_cycles,
                          period_limit_cycles);

    (void)memset(&g_platform_ctx.control_timing,
                 0,
                 sizeof(g_platform_ctx.control_timing));
    g_platform_ctx.control_timing.execution_budget_cycles =
        execution_budget_cycles;
    g_platform_ctx.control_timing.period_limit_cycles =
        period_limit_cycles;
    g_platform_ctx.control_timing.execution_budget_us =
        foc_platform_stm32g4_cycles_to_us(execution_budget_cycles);
    g_platform_ctx.control_timing.period_limit_us =
        foc_platform_stm32g4_cycles_to_us(period_limit_cycles);
}

static uint32_t foc_platform_stm32g4_pwm_period_counts(void)
{
    /*
     * PWM 周期由 CubeMX/板级时钟配置决定，平台适配层只读取 ARR，不再重复写死 7999。
     * 这样迁移到不同 PWM 频率或其他 G4 型号时，不会出现定时器配置与占空比换算脱节。
     */
    return __HAL_TIM_GET_AUTORELOAD(&htim1);
}

static uint8_t foc_platform_stm32g4_read_hall_state(void)
{
    uint8_t hall_state = 0U;

    hall_state |= (uint8_t)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);
    hall_state |= (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) << 1);
    hall_state |= (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6) << 2);
    return hall_state;
}

static void foc_platform_stm32g4_pwm_enable_outputs(void *user_data)
{
    foc_platform_stm32g4_context_t *context = (foc_platform_stm32g4_context_t *)user_data;
    uint32_t period = foc_platform_stm32g4_pwm_period_counts();

    if (context->pwm_outputs_enabled ||
        (__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_BREAK) != RESET))
    {
        return;
    }

    /*
     * 启动互补 PWM 前先写三相中点，避免 CCR 中残留的旧占空比在使能瞬间
     * 形成不可控电压矢量。最终硬件安全仍应依赖 TIM1 Break/比较器链路。
     */
    TIM1->CCR1 = period / 2U;
    TIM1->CCR2 = period / 2U;
    TIM1->CCR3 = period / 2U;

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
    context->pwm_outputs_enabled = true;
}

static void foc_platform_stm32g4_pwm_disable_outputs(void *user_data)
{
    foc_platform_stm32g4_context_t *context = (foc_platform_stm32g4_context_t *)user_data;
    uint32_t period = foc_platform_stm32g4_pwm_period_counts();

    /*
     * 先把比较值恢复中点，再停止主/互补输出。硬件过流不能等待软件执行本函数，
     * 必须由 BKIN/COMP 在硬件时钟级直接清除输出使能。
     */
    TIM1->CCR1 = period / 2U;
    TIM1->CCR2 = period / 2U;
    TIM1->CCR3 = period / 2U;

    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_3);
    context->pwm_outputs_enabled = false;
}

static void foc_platform_stm32g4_stop_peripherals(void)
{
    foc_platform_stm32g4_pwm_disable_outputs(&g_platform_ctx);
    (void)HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_4);
    (void)HAL_TIM_Base_Stop(&htim1);
    (void)HAL_ADCEx_InjectedStop_IT(&hadc1);
    (void)HAL_ADCEx_InjectedStop(&hadc2);
    (void)HAL_TIMEx_HallSensor_Stop_IT(&htim4);
    (void)HAL_COMP_Stop(&hcomp1);
    (void)HAL_DAC_Stop(&hdac1, DAC_CHANNEL_1);
    (void)HAL_DAC_Stop(&hdac3, DAC_CHANNEL_1);
    (void)HAL_OPAMP_Stop(&hopamp1);
    (void)HAL_OPAMP_Stop(&hopamp2);
    (void)HAL_OPAMP_Stop(&hopamp3);
}

static void foc_platform_stm32g4_pwm_write(void *user_data, const foc_phase_duty_t *duty)
{
    uint32_t period = foc_platform_stm32g4_pwm_period_counts();
    foc_platform_stm32g4_context_t *context = (foc_platform_stm32g4_context_t *)user_data;

    if ((!common_math_isfinite(duty->duty_a)) ||
        (!common_math_isfinite(duty->duty_b)) ||
        (!common_math_isfinite(duty->duty_c)))
    {
        foc_platform_stm32g4_pwm_disable_outputs(context);
        return;
    }

    /*
     * 调制层已按 min_duty/max_duty 保留采样窗口，这里再次限制到物理 [0,1]，
     * 作为平台边界的最后防线。中心对齐模式应启用 CCR 预装载并在周期边界更新。
     */
    TIM1->CCR1 = (uint32_t)(foc_math_clampf(duty->duty_a, 0.0f, 1.0f) * (float)period);
    TIM1->CCR2 = (uint32_t)(foc_math_clampf(duty->duty_b, 0.0f, 1.0f) * (float)period);
    TIM1->CCR3 = (uint32_t)(foc_math_clampf(duty->duty_c, 0.0f, 1.0f) * (float)period);
}

static bool foc_platform_stm32g4_get_feedback(void *user_data,
                                              foc_feedback_source_t source,
                                              foc_electrical_angle_feedback_t *feedback)
{
    foc_platform_stm32g4_context_t *context = (foc_platform_stm32g4_context_t *)user_data;

    (void)memset(feedback, 0, sizeof(*feedback));

    switch (source)
    {
    case FOC_FEEDBACK_SOURCE_HALL:
        return foc_hall_get_feedback_elapsed_s(
            &context->hall,
            foc_platform_stm32g4_cycles_to_seconds(
                DWT->CYCCNT - context->hall_last_edge_cycle),
            feedback);

    case FOC_FEEDBACK_SOURCE_ENCODER:
    case FOC_FEEDBACK_SOURCE_SENSORLESS:
    default:
        break;
    }

    /*
     * 当前 STM32G4 板级适配只接入 Hall。编码器需要单独实现 ABZ/SPI 驱动；
     * 无感反馈由 Runtime 调用 Observer 生成，不应从平台传感器接口伪造。
     */
    return false;
}

static bool foc_platform_stm32g4_hardware_fault_active(void *user_data)
{
    (void)user_data;

    /*
     * COMP1 已在 CubeMX 中路由到 TIM1 Break。BIF 由硬件置位，软件只读取并锁存，
     * 不在运行路径自动清除；必须停机、排除原因并重新初始化后才能再次使能。
     */
    return __HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_BREAK) != RESET;
}

static bool foc_platform_stm32g4_clear_hardware_fault(void *user_data)
{
    foc_platform_stm32g4_context_t *context = (foc_platform_stm32g4_context_t *)user_data;

    /*
     * 只有比较器输出已经恢复为低电平时才允许清 Break；否则清标志会掩盖仍存在的
     * 过流条件。清除动作不自动使能 PWM，后续仍需新的运行请求和完整启动状态机。
     */
    if (HAL_COMP_GetOutputLevel(&hcomp1) == COMP_OUTPUT_LEVEL_HIGH)
    {
        return false;
    }

    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_BREAK);
    context->pwm_outputs_enabled = false;
    return __HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_BREAK) == RESET;
}

static bool foc_platform_stm32g4_get_temperature_c(void *user_data, float *temperature_c)
{
    (void)user_data;
    (void)temperature_c;

    /* 当前硬件工程尚未配置 NTC ADC 通道，明确返回无效，避免使用伪造温度。 */
    return false;
}

static void foc_platform_stm32g4_set_status_led(void *user_data, bool on)
{
    (void)user_data;
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void foc_platform_stm32g4_init_port(foc_port_t *port)
{
    foc_hall_config_t hall_config;
    uint32_t index = 0U;

    memset(&g_platform_ctx, 0, sizeof(g_platform_ctx));
    memset(port, 0, sizeof(*port));
    memset(&hall_config, 0, sizeof(hall_config));

    for (index = 0U; index < 8U; ++index)
    {
        hall_config.sector_by_state[index] = -1;
    }

    /*
     * 当前板卡正转状态序列：101 -> 100 -> 110 -> 010 -> 011 -> 001。
     * 更改霍尔接线或相线顺序时只修改此映射和角度偏置，不修改通用估算算法。
     */
    hall_config.sector_by_state[0x05U] = 0;
    hall_config.sector_by_state[0x04U] = 1;
    hall_config.sector_by_state[0x06U] = 2;
    hall_config.sector_by_state[0x02U] = 3;
    hall_config.sector_by_state[0x03U] = 4;
    hall_config.sector_by_state[0x01U] = 5;
    hall_config.electrical_offset_rad = FOC_CFG_HALL_OFFSET_RAD;
    hall_config.edge_timeout_ms = FOC_CFG_HALL_EDGE_TIMEOUT_MS;
    hall_config.pll_bandwidth_rad_s = FOC_CFG_HALL_PLL_BANDWIDTH_RAD_S;
    foc_hall_init(&g_platform_ctx.hall, &hall_config);

    port->user_data = &g_platform_ctx;
    port->pwm_enable_outputs = foc_platform_stm32g4_pwm_enable_outputs;
    port->pwm_disable_outputs = foc_platform_stm32g4_pwm_disable_outputs;
    port->pwm_write = foc_platform_stm32g4_pwm_write;
    port->get_feedback = foc_platform_stm32g4_get_feedback;
    port->hardware_fault_active = foc_platform_stm32g4_hardware_fault_active;
    port->clear_hardware_fault = foc_platform_stm32g4_clear_hardware_fault;
    port->get_temperature_c = foc_platform_stm32g4_get_temperature_c;
    port->set_status_led = foc_platform_stm32g4_set_status_led;
}

bool foc_platform_stm32g4_start(void)
{
    /*
     * STM32G4 内置 OPAMP 的失调和增益存在器件公差，上电先自校准再启动，
     * 可以显著减小电流零点漂移，避免把模拟前端误差误判成 PI 参数问题。
     */
    if ((HAL_OPAMP_SelfCalibrate(&hopamp1) != HAL_OK) ||
        (HAL_OPAMP_SelfCalibrate(&hopamp2) != HAL_OK) ||
        (HAL_OPAMP_SelfCalibrate(&hopamp3) != HAL_OK) ||
        (HAL_OPAMP_Start(&hopamp1) != HAL_OK) ||
        (HAL_OPAMP_Start(&hopamp2) != HAL_OK) ||
        (HAL_OPAMP_Start(&hopamp3) != HAL_OK) ||
        (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) ||
        (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK))
    {
        goto startup_failed;
    }

    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC);
    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_EOC);
    __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_JEOC);

    /*
     * 先建立 DAC 比较阈值、比较器硬件关断和霍尔反馈，再启动 ADC/TIM 触发。
     * 这样第一拍控制中断到来时，保护链和位置反馈已经处于可用状态。
     */
    foc_platform_stm32g4_control_timing_init();

    if ((HAL_DAC_SetValue(&hdac3, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 3000U) != HAL_OK) ||
        (HAL_DAC_Start(&hdac3, DAC_CHANNEL_1) != HAL_OK) ||
        (HAL_DAC_Start(&hdac1, DAC_CHANNEL_1) != HAL_OK) ||
        (HAL_COMP_Start(&hcomp1) != HAL_OK) ||
        (HAL_TIMEx_HallSensor_Start_IT(&htim4) != HAL_OK))
    {
        goto startup_failed;
    }

    if (HAL_COMP_GetOutputLevel(&hcomp1) == COMP_OUTPUT_LEVEL_HIGH)
    {
        goto startup_failed;
    }

    foc_hall_set_initial_state(&g_platform_ctx.hall,
                               foc_platform_stm32g4_read_hall_state());
    g_platform_ctx.hall_last_edge_cycle = DWT->CYCCNT;

    /*
     * 电流通道使用 PWM 硬件触发的注入组。ADC1 开中断作为一拍 FOC 的统一入口，
     * ADC2 同步启动但不重复触发控制 ISR。
     */
    if ((HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK) ||
        (HAL_ADCEx_InjectedStart(&hadc2) != HAL_OK))
    {
        goto startup_failed;
    }

    /*
     * TIM1 CH4 只作为 ADC 触发时基，不接功率输出。采样点应位于开关噪声较小且
     * 三相电流可观测的位置；当前值需结合中心对齐模式和 ADC 触发极性核对。
     */
    TIM1->CCR4 = foc_platform_stm32g4_pwm_period_counts() - 1U;
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_BREAK);

    if ((HAL_TIM_Base_Start(&htim1) != HAL_OK) ||
        (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK))
    {
        goto startup_failed;
    }

    return true;

startup_failed:
    foc_platform_stm32g4_stop_peripherals();
    return false;
}

void foc_platform_stm32g4_control_timing_begin(void)
{
    /*
     * DWT->CYCCNT 由 common_perf_loop_t 作为通用 tick 源使用。
     * 本函数只负责快环测点实例的 begin，以及把周期统计同步到平台调试结构。
     */
    common_perf_loop_begin(&g_platform_ctx.control_perf_loop);

    g_platform_ctx.control_timing.last_period_cycles =
        g_platform_ctx.control_perf_loop.last_period_ticks;
    g_platform_ctx.control_timing.max_period_cycles =
        g_platform_ctx.control_perf_loop.max_period_ticks;
    g_platform_ctx.control_timing.last_period_us =
        foc_platform_stm32g4_cycles_to_us(
            g_platform_ctx.control_timing.last_period_cycles);
    g_platform_ctx.control_timing.max_period_us =
        foc_platform_stm32g4_cycles_to_us(
            g_platform_ctx.control_timing.max_period_cycles);
}

bool foc_platform_stm32g4_control_timing_end(void)
{
    bool timing_ok =
        common_perf_loop_end(&g_platform_ctx.control_perf_loop);

    g_platform_ctx.control_timing.last_execution_cycles =
        g_platform_ctx.control_perf_loop.last_execution_ticks;
    g_platform_ctx.control_timing.max_execution_cycles =
        g_platform_ctx.control_perf_loop.max_execution_ticks;
    g_platform_ctx.control_timing.last_period_cycles =
        g_platform_ctx.control_perf_loop.last_period_ticks;
    g_platform_ctx.control_timing.max_period_cycles =
        g_platform_ctx.control_perf_loop.max_period_ticks;
    g_platform_ctx.control_timing.last_execution_us =
        foc_platform_stm32g4_cycles_to_us(
            g_platform_ctx.control_timing.last_execution_cycles);
    g_platform_ctx.control_timing.max_execution_us =
        foc_platform_stm32g4_cycles_to_us(
            g_platform_ctx.control_timing.max_execution_cycles);
    g_platform_ctx.control_timing.last_period_us =
        foc_platform_stm32g4_cycles_to_us(
            g_platform_ctx.control_timing.last_period_cycles);
    g_platform_ctx.control_timing.max_period_us =
        foc_platform_stm32g4_cycles_to_us(
            g_platform_ctx.control_timing.max_period_cycles);

    return timing_ok;
}

void foc_platform_stm32g4_get_control_timing(foc_platform_control_timing_t *timing)
{
    if (timing != 0)
    {
        *timing = g_platform_ctx.control_timing;
    }
}

void foc_platform_stm32g4_poll_regular_channels(void)
{
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 1U) == HAL_OK)
    {
        g_platform_ctx.latest_command_raw = (uint16_t)HAL_ADC_GetValue(&hadc1);
    }

    HAL_ADC_Start(&hadc2);
    if (HAL_ADC_PollForConversion(&hadc2, 1U) == HAL_OK)
    {
        g_platform_ctx.latest_vbus_raw = (uint16_t)HAL_ADC_GetValue(&hadc2);
    }
}

void foc_platform_stm32g4_build_adc_sample(foc_adc_raw_sample_t *sample)
{
    /*
     * 在平台层固定 ADC 寄存器到 A/B/C 相的映射。
     * 更换 PCB、ADC Rank 或 OPAMP 通道时只修改此处，算法层不感知寄存器布局。
     */
    sample->phase_raw[0] = (uint16_t)hadc1.Instance->JDR1;
    sample->phase_raw[1] = (uint16_t)hadc2.Instance->JDR1;
    sample->phase_raw[2] = (uint16_t)hadc1.Instance->JDR2;
    sample->vbus_raw = g_platform_ctx.latest_vbus_raw;
    sample->command_raw = g_platform_ctx.latest_command_raw;
}

float foc_platform_stm32g4_get_command_unit(void)
{
    return (float)g_platform_ctx.latest_command_raw * FOC_CFG_POT_LSB_TO_UNIT;
}

void foc_platform_stm32g4_on_hall_capture(void)
{
    uint32_t now_cycle = DWT->CYCCNT;
    uint8_t hall_state = foc_platform_stm32g4_read_hall_state();
    float edge_period_s =
        foc_platform_stm32g4_cycles_to_seconds(
            now_cycle - g_platform_ctx.hall_last_edge_cycle);

    foc_hall_on_edge(&g_platform_ctx.hall,
                     hall_state,
                     edge_period_s);

    if (g_platform_ctx.hall.valid)
    {
        g_platform_ctx.hall_last_edge_cycle = now_cycle;
    }
}
