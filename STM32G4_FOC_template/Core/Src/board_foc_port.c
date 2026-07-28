/**
 * @file board_foc_port.c
 * @brief 当前 STM32G4 开发板的 SguanFOC 硬件移植实现。
 *
 * 这里集中处理与硬件强相关的操作：
 * - OPAMP 启动与校准
 * - ADC 注入采样与 VBUS DMA 采样启动
 * - TIM1 三相互补 PWM 输出
 * - TIM1 CH4 电流采样触发和 TIM6 VBUS 采样触发
 *
 * 注意：本文件只做“板级硬件边界”，不放 FOC 算法逻辑。
 */

#include "board_foc_port.h"

#include <stdbool.h>
#include <stddef.h>

#include "adc.h"
#include "kth7824.h"
#include "main.h"
#include "opamp.h"
#include "spi.h"
/* FOC_BRINGUP_TEST BEGIN: temporary call path from ADC ISR to SguanFOC high loop. */
#include "SguanFOC.h"
/* FOC_BRINGUP_TEST END */
#include "tim.h"

#define BOARD_FOC_ADC_FULL_SCALE       4095.0f
#define BOARD_FOC_ADC_VREF             3.3f
#define BOARD_FOC_VBUS_DIVIDER_RATIO   26.0f
#define BOARD_FOC_MIN_VALID_VBUS       1.0f
#define BOARD_FOC_ENCODER_SAMPLE_PERIOD_S  (5.0e-5f)
#define BOARD_FOC_ENCODER_POLE_PAIRS       (7.0f)
#define BOARD_FOC_ENCODER_SPI_TIMEOUT_MS   (2U)

/**
 * @brief ADC 调试观察变量。
 *
 * 电流 raw 值在 HAL_ADCEx_InjectedConvCpltCallback() 中更新；
 * VBUS raw 值由 ADC2 regular DMA 更新。
 */
volatile uint16_t BoardFoc_DebugCurrentU_Raw;
volatile uint16_t BoardFoc_DebugCurrentV_Raw;
volatile uint16_t BoardFoc_DebugCurrentW_Raw;
volatile uint16_t BoardFoc_DebugVbus_Raw;
volatile float BoardFoc_DebugVbus_Voltage;
volatile uint32_t BoardFoc_DebugUpdateCount;

/* FOC_BRINGUP_TEST BEGIN: KTH7824 encoder debug observation, remove after encoder bring-up passes. */
volatile uint16_t BoardFoc_DebugEncoderRawAngle;
volatile float BoardFoc_DebugEncoderMechanicalRad;
volatile float BoardFoc_DebugEncoderMechanicalSpeedRadS;
volatile uint32_t BoardFoc_DebugEncoderSampleCount;
volatile uint32_t BoardFoc_DebugEncoderErrorCount;
volatile uint8_t BoardFoc_DebugEncoderValid;
/* FOC_BRINGUP_TEST END */

/** @brief 防止基础采样链路重复启动。 */
static bool initial_started;

/** @brief 防止三相 PWM 输出重复启动。 */
static bool motor_pwm_started;

/** @brief KTH7824 absolute encoder state. */
static kth7824_t board_foc_encoder;

/** @brief Prevents repeated KTH7824 state initialization. */
static bool board_foc_encoder_started;

/* FOC_BRINGUP_TEST BEGIN: dry-run gates, remove after high-loop bring-up passes. */
static bool motor_pwm_output_allowed;

static bool high_loop_allowed;
/* FOC_BRINGUP_TEST END */

/**
 * @brief 统一检查 HAL 返回值。
 * @param status HAL 函数返回状态。
 *
 * 外设启动失败时直接进入 Error_Handler，避免在采样或 PWM 未正确启动时继续运行。
 */
static void BoardFoc_RequireHalOk(HAL_StatusTypeDef status)
{
    if (status != HAL_OK) {
        Error_Handler();
    }
}

/**
 * @brief Enable the Cortex-M cycle counter used for short encoder CS timing gaps.
 */
static void BoardFoc_EnableCycleCounter(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/**
 * @brief Drive the KTH7824 chip-select line.
 * @param user_data Unused board-port context.
 * @param selected true selects the encoder, false releases it.
 *
 * The current board wiring uses PA4 as a software-controlled, active-low CS.
 */
static void BoardFoc_EncoderSelect(void *user_data, bool selected)
{
    (void)user_data;

    HAL_GPIO_WritePin(GPIOA,
                      GPIO_PIN_4,
                      selected ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/**
 * @brief Busy-wait for the short KTH7824 inter-frame delay.
 * @param user_data Unused board-port context.
 * @param delay_us Delay in microseconds.
 */
static void BoardFoc_EncoderDelayUs(void *user_data, uint32_t delay_us)
{
    const uint32_t cycles_per_us = SystemCoreClock / 1000000U;
    const uint32_t wait_cycles = cycles_per_us * delay_us;
    const uint32_t start_cycles = DWT->CYCCNT;

    (void)user_data;

    while ((uint32_t)(DWT->CYCCNT - start_cycles) < wait_cycles) {
    }
}

/**
 * @brief Millisecond delay used by optional KTH7824 register write helpers.
 * @param user_data Unused board-port context.
 * @param delay_ms Delay in milliseconds.
 */
static void BoardFoc_EncoderDelayMs(void *user_data, uint32_t delay_ms)
{
    (void)user_data;
    HAL_Delay(delay_ms);
}

/**
 * @brief Transfer one 16-bit KTH7824 SPI frame over SPI3.
 * @param user_data Unused board-port context.
 * @param tx_word Frame to transmit, MSB first.
 * @param rx_word Received frame, MSB first.
 * @return true when the HAL SPI transaction completed.
 */
static bool BoardFoc_EncoderTransfer16(void *user_data,
                                       uint16_t tx_word,
                                       uint16_t *rx_word)
{
    uint8_t tx_data[2] = {
        (uint8_t)(tx_word >> 8),
        (uint8_t)tx_word
    };
    uint8_t rx_data[2] = {0U, 0U};
    HAL_StatusTypeDef status;

    (void)user_data;

    status = HAL_SPI_TransmitReceive(&hspi3,
                                     tx_data,
                                     rx_data,
                                     sizeof(tx_data),
                                     BOARD_FOC_ENCODER_SPI_TIMEOUT_MS);

    if (status != HAL_OK) {
        return false;
    }

    if (rx_word != NULL) {
        *rx_word = (uint16_t)(((uint16_t)rx_data[0] << 8) | rx_data[1]);
    }

    return true;
}

/**
 * @brief Initialize the KTH7824 board-port binding once.
 */
static void BoardFoc_InitEncoder(void)
{
    const kth7824_config_t config = {
        .user_data = NULL,
        .transfer16 = BoardFoc_EncoderTransfer16,
        .select = BoardFoc_EncoderSelect,
        .delay_us = BoardFoc_EncoderDelayUs,
        .delay_ms = BoardFoc_EncoderDelayMs,
        .pole_pairs = BOARD_FOC_ENCODER_POLE_PAIRS,
        .electrical_offset_rad = 0.0f,
        .invert_direction = false
    };

    if (board_foc_encoder_started) {
        return;
    }

    BoardFoc_EnableCycleCounter();
    BoardFoc_EncoderSelect(NULL, false);
    kth7824_init(&board_foc_encoder, &config);
    board_foc_encoder_started = true;
}

/**
 * @brief Read and publish one KTH7824 encoder sample.
 * @param elapsed_s Time since the previous sample, used only for debug speed estimation.
 * @return true when a SPI frame was received successfully.
 */
static bool BoardFoc_UpdateEncoder(float elapsed_s)
{
    bool ok;

    if (!board_foc_encoder_started) {
        BoardFoc_InitEncoder();
    }

    ok = kth7824_update_elapsed_s(&board_foc_encoder, elapsed_s);

    BoardFoc_DebugEncoderRawAngle = board_foc_encoder.raw_angle;
    BoardFoc_DebugEncoderMechanicalRad = board_foc_encoder.mechanical_angle_rad;
    BoardFoc_DebugEncoderMechanicalSpeedRadS =
        board_foc_encoder.mechanical_speed_rad_s;
    BoardFoc_DebugEncoderSampleCount = board_foc_encoder.sample_count;
    BoardFoc_DebugEncoderErrorCount = board_foc_encoder.error_count;
    BoardFoc_DebugEncoderValid = (ok && board_foc_encoder.valid) ? 1U : 0U;

    return ok;
}

/**
 * @brief 将 PWM 比较值限制在 TIM1 ARR 范围内。
 * @param duty SguanFOC 输出的比较值。
 * @return 不超过当前 TIM1 ARR 的比较值。
 */
static uint32_t BoardFoc_ClampDuty(uint32_t duty)
{
    const uint32_t pwm_period = __HAL_TIM_GET_AUTORELOAD(&htim1);

    if (duty > pwm_period) {
        return pwm_period;
    }

    return duty;
}

/**
 * @brief 启动 FOC 运行前必须先启动的采样/触发链路。
 *
 * 启动顺序：
 * 1. OPAMP 自校准并启动，保证电流采样前端可用。
 * 2. ADC1/ADC2 自校准。
 * 3. ADC2 regular DMA 启动，用 TIM6_TRGO 周期采样母线电压。
 * 4. ADC1/ADC2 injected 启动，等待 TIM1_CC4 触发采样相电流。
 * 5. TIM1 CH4 启动，产生电流采样触发点。
 * 6. TIM6 启动，产生 VBUS 采样触发点。
 *
 * 这里不启动 CH1/2/3/1N/2N/3N 功率 PWM 输出。
 */
void BoardFoc_InitialInit(void)
{
    if (initial_started) {
        return;
    }

    BoardFoc_InitEncoder();

    BoardFoc_RequireHalOk(HAL_OPAMP_SelfCalibrate(&hopamp1));
    BoardFoc_RequireHalOk(HAL_OPAMP_SelfCalibrate(&hopamp2));
    BoardFoc_RequireHalOk(HAL_OPAMP_SelfCalibrate(&hopamp3));

    BoardFoc_RequireHalOk(HAL_OPAMP_Start(&hopamp1));
    BoardFoc_RequireHalOk(HAL_OPAMP_Start(&hopamp2));
    BoardFoc_RequireHalOk(HAL_OPAMP_Start(&hopamp3));

    BoardFoc_RequireHalOk(HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED));
    BoardFoc_RequireHalOk(HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED));

    BoardFoc_RequireHalOk(HAL_ADC_Start_DMA(&hadc2, (uint32_t *)&BoardFoc_DebugVbus_Raw, 1));
    BoardFoc_RequireHalOk(HAL_ADCEx_InjectedStart_IT(&hadc1));
    BoardFoc_RequireHalOk(HAL_ADCEx_InjectedStart(&hadc2));

    TIM1->CCR4 = __HAL_TIM_GET_AUTORELOAD(&htim1) - 1U;
    BoardFoc_RequireHalOk(HAL_TIM_Base_Start(&htim1));
    BoardFoc_RequireHalOk(HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4));
    BoardFoc_RequireHalOk(HAL_TIM_Base_Start(&htim6));

    initial_started = true;
}

/* FOC_BRINGUP_TEST BEGIN: dry-run gate control, remove after high-loop bring-up passes. */
void BoardFoc_SetMotorPwmOutputAllowed(uint8_t allowed)
{
    motor_pwm_output_allowed = (allowed != 0U);
}

void BoardFoc_SetHighLoopAllowed(uint8_t allowed)
{
    high_loop_allowed = (allowed != 0U);
}
/* FOC_BRINGUP_TEST END */

/**
 * @brief 启动三相互补 PWM 输出。
 *
 * 在开启输出前先写入三相 50% 占空比。对于中心对齐互补 PWM，
 * 三相同占空比近似对应零矢量，能减少启动瞬间的相间电压冲击。
 */
void BoardFoc_StartMotorInit(void)
{
    /* FOC_BRINGUP_TEST: keep power PWM outputs disabled during high-loop dry run. */
    if (!motor_pwm_output_allowed) {
        return;
    }

    if (motor_pwm_started) {
        return;
    }

    const uint32_t zero_vector_duty = (__HAL_TIM_GET_AUTORELOAD(&htim1) + 1U) / 2U;
    BoardFoc_SetPwmDuty(zero_vector_duty, zero_vector_duty, zero_vector_duty);

    BoardFoc_RequireHalOk(HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1));
    BoardFoc_RequireHalOk(HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2));
    BoardFoc_RequireHalOk(HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3));
    BoardFoc_RequireHalOk(HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1));
    BoardFoc_RequireHalOk(HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2));
    BoardFoc_RequireHalOk(HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3));

    motor_pwm_started = true;
}

/**
 * @brief 毫秒级阻塞延时。
 * @param ms 延时时间，单位 ms。
 */
void BoardFoc_DelayMs(uint32_t ms)
{
    HAL_Delay(ms);
}

/**
 * @brief ADC 注入组转换完成回调。
 * @param hadc 触发回调的 ADC 句柄。
 *
 * 电流采样由 TIM1_CC4 触发，因此这里锁存到的 U/V/W 原始值来自 PWM 周期内的
 * 正常采样点，而不是主循环中的异步读取。
 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc != &hadc1) {
        return;
    }

    BoardFoc_DebugCurrentU_Raw = (uint16_t)hadc1.Instance->JDR1;
    BoardFoc_DebugCurrentV_Raw = (uint16_t)hadc2.Instance->JDR1;
    BoardFoc_DebugCurrentW_Raw = (uint16_t)hadc1.Instance->JDR2;
    BoardFoc_DebugVbus_Voltage = BoardFoc_GetVbusVoltage();
    BoardFoc_DebugUpdateCount++;

    /* FOC_BRINGUP_TEST BEGIN: dry-run SguanFOC high loop from the PWM-triggered ADC ISR. */
    Sguan.foc.Real_VBUS = BoardFoc_DebugVbus_Voltage;
    if (high_loop_allowed && (BoardFoc_DebugVbus_Voltage >= BOARD_FOC_MIN_VALID_VBUS)) {
        SguanFOC_High_Loop();
    }
    /* FOC_BRINGUP_TEST END */
}

/**
 * @brief 读取两电阻采样使用的相电流 ADC 原始值。
 * @param current_ch 0 为 U/A 相，1 为 V/B 相。
 * @return ADC injected data register 原始值。
 *
 * 通道映射：
 * - 0 -> ADC1 JDR1：PA2 / ADC1_IN3 / OPAMP1_OUT
 * - 1 -> ADC2 JDR1：PA6 / ADC2_IN3 / OPAMP2_OUT
 */
int32_t BoardFoc_ReadPhaseCurrentRaw(int32_t current_ch)
{
    switch (current_ch) {
    case 0:
        return (int32_t)BoardFoc_DebugCurrentU_Raw;
    case 1:
        return (int32_t)BoardFoc_DebugCurrentV_Raw;
    default:
        return 0;
    }
}

/**
 * @brief 写入 TIM1 三相 PWM 比较寄存器。
 * @param duty_u U/A 相 CCR1。
 * @param duty_v V/B 相 CCR2。
 * @param duty_w W/C 相 CCR3。
 */
void BoardFoc_SetPwmDuty(uint32_t duty_u, uint32_t duty_v, uint32_t duty_w)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, BoardFoc_ClampDuty(duty_u));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, BoardFoc_ClampDuty(duty_v));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, BoardFoc_ClampDuty(duty_w));
}

/**
 * @brief 将 VBUS ADC 原始值换算成母线电压。
 * @return 母线电压，单位 V。
 *
 * 当前默认：
 * - ADC 满量程：4095
 * - VDDA：3.3 V
 * - 母线分压比：26:1
 *
 * 这些值来自当前硬件设计阶段的估算。正式上板后，应使用万用表测量实际母线电压，
 * 再校准 BOARD_FOC_ADC_VREF 和 BOARD_FOC_VBUS_DIVIDER_RATIO。
 */
float BoardFoc_GetVbusVoltage(void)
{
    const float adc_voltage = ((float)BoardFoc_DebugVbus_Raw / BOARD_FOC_ADC_FULL_SCALE) *
                              BOARD_FOC_ADC_VREF;

    return adc_voltage * BOARD_FOC_VBUS_DIVIDER_RATIO;
}

/**
 * @brief Read the KTH7824 absolute encoder mechanical angle.
 * @return Mechanical angle in rad, wrapped to 0~2*pi when the encoder is valid.
 */
float BoardFoc_ReadEncoderMechanicalRad(void)
{
    (void)BoardFoc_UpdateEncoder(BOARD_FOC_ENCODER_SAMPLE_PERIOD_S);
    return board_foc_encoder.mechanical_angle_rad;
}

/* FOC_BRINGUP_TEST BEGIN: KTH7824 encoder debug observation, remove after encoder bring-up passes. */
void BoardFoc_UpdateEncoderDebug(void)
{
    (void)BoardFoc_UpdateEncoder(0.001f);
}
/* FOC_BRINGUP_TEST END */
