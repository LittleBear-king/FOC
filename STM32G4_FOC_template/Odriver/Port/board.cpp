/*
 * Board layer ported from ODrive's Board/v3/board.cpp.
 *
 * The object graph follows ODrive's firmware. Hardware initialization and the
 * current-sampling ISR are adapted to this STM32G4 single-axis board.
 */

#include <board.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <optional>

#include <odrive_main.h>
#include <low_level.h>
#include <task_timer.hpp>
#include <Drivers/STM32/stm32_spi_arbiter.hpp>

#include <adc.h>
#include <comp.h>
#include <dac.h>
#include <gpio.h>
#include <main.h>
#include <opamp.h>
#include <spi.h>
#include <tim.h>
#include <usart.h>
#include <usb_device.h>

#if __has_include(<dma.h>)
#include <dma.h>
#define ODRIVE_BOARD_HAS_DMA_INIT 1
#else
#define ODRIVE_BOARD_HAS_DMA_INIT 0
#endif

#ifdef HAL_FDCAN_MODULE_ENABLED
#include <fdcan.h>
#endif

extern "C" void SystemClock_Config(void);

#define ControlLoop_IRQHandler TIM8_UP_IRQHandler
#define ControlLoop_IRQn TIM8_UP_IRQn

bool TaskTimer::enabled = false;

Stm32SpiArbiter spi3_arbiter{&hspi3};
Stm32SpiArbiter& ext_spi_arbiter = spi3_arbiter;

UART_HandleTypeDef* uart_a = &huart3;
UART_HandleTypeDef* uart_b = nullptr;
UART_HandleTypeDef* uart_c = nullptr;

extern const uint32_t stack_size_default_task = 2048;

G4GateDriver m0_gate_driver;

const float fet_thermistor_poly_coeffs[] = {
    363.93910201f, -462.15369634f, 307.55129571f, -27.72569531f
};
const size_t fet_thermistor_num_coeffs =
    sizeof(fet_thermistor_poly_coeffs) / sizeof(fet_thermistor_poly_coeffs[0]);

OnboardThermistorCurrentLimiter fet_thermistors[AXIS_COUNT] = {
    {
        11,
        &fet_thermistor_poly_coeffs[0],
        fet_thermistor_num_coeffs
    },
};

OffboardThermistorCurrentLimiter motor_thermistors[AXIS_COUNT];

Motor motors[AXIS_COUNT] = {
    {
        &htim1,
        0b111,
        1.0f / SHUNT_RESISTANCE,
        m0_gate_driver,
        m0_gate_driver,
        fet_thermistors[0],
        motor_thermistors[0]
    },
};

Encoder encoders[AXIS_COUNT] = {
    {
        &htim4,
        Stm32Gpio::none,
        {GPIOB, GPIO_PIN_6},
        {GPIOB, GPIO_PIN_7},
        {GPIOB, GPIO_PIN_8},
        &spi3_arbiter
    },
};

Endstop endstops[2 * AXIS_COUNT];
MechanicalBrake mechanical_brakes[AXIS_COUNT];
SensorlessEstimator sensorless_estimators[AXIS_COUNT];
Controller controllers[AXIS_COUNT];
TrapezoidalTrajectory trap[AXIS_COUNT];

std::array<Axis, AXIS_COUNT> axes{{
    {
        0,
        1,
        2,
        osPriorityHigh,
        encoders[0],
        sensorless_estimators[0],
        controllers[0],
        motors[0],
        trap[0],
        endstops[0],
        endstops[1],
        mechanical_brakes[0],
    },
}};

Stm32Gpio gpios[GPIO_COUNT] = {
    {nullptr, 0},          // GPIO0 dummy, matches ODrive numbering
    {GPIOB, GPIO_PIN_10},  // GPIO1 USART3_TX
    {GPIOB, GPIO_PIN_11},  // GPIO2 USART3_RX
    {GPIOA, GPIO_PIN_0},   // GPIO3 ADC2_IN1
    {GPIOB, GPIO_PIN_12},  // GPIO4 ADC1_IN11
    {nullptr, 0},          // GPIO5
    {nullptr, 0},          // GPIO6
    {nullptr, 0},          // GPIO7
    {nullptr, 0},          // GPIO8
    {GPIOB, GPIO_PIN_6},   // ENC0_A / Hall A
    {GPIOB, GPIO_PIN_7},   // ENC0_B / Hall B
    {GPIOB, GPIO_PIN_8},   // ENC0_Z / Hall C on this board
    {nullptr, 0},
    {nullptr, 0},
    {nullptr, 0},
    {nullptr, 0},
    {nullptr, 0},
};

std::array<GpioFunction, 3> alternate_functions[GPIO_COUNT] = {
    /* GPIO0 */ {{}},
    /* GPIO1 */ {{{ODrive::GPIO_MODE_UART_A, GPIO_AF7_USART3}}},
    /* GPIO2 */ {{{ODrive::GPIO_MODE_UART_A, GPIO_AF7_USART3}}},
    /* GPIO3 */ {{}},
    /* GPIO4 */ {{}},
    /* GPIO5 */ {{}},
    /* GPIO6 */ {{}},
    /* GPIO7 */ {{}},
    /* GPIO8 */ {{}},
    /* ENC0_A */ {{{ODrive::GPIO_MODE_ENC0, GPIO_AF2_TIM4}}},
    /* ENC0_B */ {{{ODrive::GPIO_MODE_ENC0, GPIO_AF2_TIM4}}},
    /* ENC0_Z */ {{{ODrive::GPIO_MODE_ENC0, GPIO_AF2_TIM4}}},
    /* GPIO12 */ {{}},
    /* GPIO13 */ {{}},
    /* GPIO14 */ {{}},
    /* GPIO15 */ {{}},
    /* GPIO16 */ {{}},
};

PwmInput pwm0_input{&htim4, {0, 0, 0, 0}};

namespace {

constexpr uint32_t kCurrentSampleTicks =
    TIM_1_8_PERIOD_CLOCKS * (TIM_1_8_RCR + 1U);

uint16_t latest_command_raw = 0U;
uint16_t latest_vbus_raw = 0U;
bool counting_direction_valid = false;

void enable_cycle_counter()
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void set_status_led(bool on)
{
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void poll_regular_channels()
{
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 1U) == HAL_OK) {
        latest_command_raw = static_cast<uint16_t>(HAL_ADC_GetValue(&hadc1));
    }

    HAL_ADC_Start(&hadc2);
    if (HAL_ADC_PollForConversion(&hadc2, 1U) == HAL_OK) {
        latest_vbus_raw = static_cast<uint16_t>(HAL_ADC_GetValue(&hadc2));
        vbus_sense_adc_cb(latest_vbus_raw);
    }
}

static bool hardware_fault_active()
{
    return __HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_BREAK) != RESET;
}

static bool clear_hardware_fault()
{
    if (HAL_COMP_GetOutputLevel(&hcomp1) == COMP_OUTPUT_LEVEL_HIGH) {
        return false;
    }

    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_BREAK);
    return !hardware_fault_active();
}

#if ODRIVE_G4_ENABLE_JSCOPE_DEBUG
static void record_jscope_adc_sample(
    uint32_t slot,
    uint16_t raw_a,
    uint16_t raw_b,
    uint16_t raw_c,
    const std::optional<Iph_ABC_t>& current)
{
    if (slot == 0U) {
        odrv_dbg_sample0_raw_a = raw_a;
        odrv_dbg_sample0_raw_b = raw_b;
        odrv_dbg_sample0_raw_c = raw_c;
        if (current.has_value()) {
            odrv_dbg_sample0_ia = current->phA;
            odrv_dbg_sample0_ib = current->phB;
            odrv_dbg_sample0_ic = current->phC;
            odrv_dbg_sample0_isum = current->phA + current->phB + current->phC;
            odrv_dbg_sample0_valid = 1U;
        } else {
            odrv_dbg_sample0_valid = 0U;
        }
    } else {
        odrv_dbg_sample1_raw_a = raw_a;
        odrv_dbg_sample1_raw_b = raw_b;
        odrv_dbg_sample1_raw_c = raw_c;
        if (current.has_value()) {
            odrv_dbg_sample1_ia = current->phA;
            odrv_dbg_sample1_ib = current->phB;
            odrv_dbg_sample1_ic = current->phC;
            odrv_dbg_sample1_isum = current->phA + current->phB + current->phC;
            odrv_dbg_sample1_valid = 1U;
        } else {
            odrv_dbg_sample1_valid = 0U;
        }
    }
}
#endif

static bool fetch_and_reset_adcs(std::optional<Iph_ABC_t>* current0, uint32_t jscope_slot)
{
    const bool all_adcs_done =
        (__HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_JEOS) != 0U) &&
        (__HAL_ADC_GET_FLAG(&hadc2, ADC_FLAG_JEOS) != 0U);

    if (!all_adcs_done) {
        return false;
    }

    const uint16_t raw_a = static_cast<uint16_t>(hadc1.Instance->JDR1);
    const uint16_t raw_b = static_cast<uint16_t>(hadc2.Instance->JDR1);
    const uint16_t raw_c = static_cast<uint16_t>(hadc1.Instance->JDR2);

    odrive_board_adc_debug.phase_raw[0] = raw_a;
    odrive_board_adc_debug.phase_raw[1] = raw_b;
    odrive_board_adc_debug.phase_raw[2] = raw_c;
    odrive_board_adc_debug.command_raw = latest_command_raw;
    odrive_board_adc_debug.vbus_raw = latest_vbus_raw;
    odrive_board_adc_debug.vbus_voltage_v = vbus_voltage;

    if (m0_gate_driver.is_ready()) {
        std::optional<float> phA = motors[0].phase_current_from_adcval(raw_a);
        std::optional<float> phB = motors[0].phase_current_from_adcval(raw_b);
        std::optional<float> phC = motors[0].phase_current_from_adcval(raw_c);

        if (phA.has_value() && phB.has_value() && phC.has_value()) {
            *current0 = {*phA, *phB, *phC};
            odrive_board_adc_debug.current_valid_count++;
            odrive_board_adc_debug.phase_current_a[0] = *phA;
            odrive_board_adc_debug.phase_current_a[1] = *phB;
            odrive_board_adc_debug.phase_current_a[2] = *phC;
            odrive_board_adc_debug.current_alpha_beta_a[0] = *phA;
            odrive_board_adc_debug.current_alpha_beta_a[1] =
                (*phA + 2.0f * *phB) * 0.57735026919f;
        } else {
            odrive_board_adc_debug.current_invalid_count++;
        }
    }

#if ODRIVE_G4_ENABLE_JSCOPE_DEBUG
    record_jscope_adc_sample(jscope_slot, raw_a, raw_b, raw_c, *current0);
#else
    (void)jscope_slot;
#endif

    ADC1->ISR = ADC_FLAG_JEOC | ADC_FLAG_JEOS | ADC_FLAG_EOC | ADC_FLAG_OVR;
    ADC2->ISR = ADC_FLAG_JEOC | ADC_FLAG_JEOS | ADC_FLAG_EOC | ADC_FLAG_OVR;

    return true;
}

} // namespace

extern "C" {

volatile odrive_board_adc_debug_t odrive_board_adc_debug = {};

#if ODRIVE_G4_ENABLE_JSCOPE_DEBUG
volatile uint32_t odrv_dbg_sample0_valid = 0U;
volatile uint32_t odrv_dbg_sample1_valid = 0U;
volatile uint16_t odrv_dbg_sample0_raw_a = 0U;
volatile uint16_t odrv_dbg_sample0_raw_b = 0U;
volatile uint16_t odrv_dbg_sample0_raw_c = 0U;
volatile uint16_t odrv_dbg_sample1_raw_a = 0U;
volatile uint16_t odrv_dbg_sample1_raw_b = 0U;
volatile uint16_t odrv_dbg_sample1_raw_c = 0U;
volatile float odrv_dbg_sample0_ia = 0.0f;
volatile float odrv_dbg_sample0_ib = 0.0f;
volatile float odrv_dbg_sample0_ic = 0.0f;
volatile float odrv_dbg_sample0_isum = 0.0f;
volatile float odrv_dbg_sample1_ia = 0.0f;
volatile float odrv_dbg_sample1_ib = 0.0f;
volatile float odrv_dbg_sample1_ic = 0.0f;
volatile float odrv_dbg_sample1_isum = 0.0f;
volatile float odrv_dbg_current_ia = 0.0f;
volatile float odrv_dbg_current_ib = 0.0f;
volatile float odrv_dbg_current_ic = 0.0f;
volatile float odrv_dbg_current_isum = 0.0f;
volatile float odrv_dbg_dc_calib_ia = 0.0f;
volatile float odrv_dbg_dc_calib_ib = 0.0f;
volatile float odrv_dbg_dc_calib_ic = 0.0f;
#endif

#ifdef HAL_FDCAN_MODULE_ENABLED
FDCAN_RxHeaderTypeDef RxHeader = {};
FDCAN_TxHeaderTypeDef TxHeader = {};
uint8_t RxData[8] = {};
uint8_t TxData[8] = {};
#endif

void MX_USB_DEVICE_Init(void)
{
    MX_USB_Device_Init();
}

void system_init(void)
{
    HAL_Init();
    SystemClock_Config();
    enable_cycle_counter();
}

bool board_init(void)
{
    MX_GPIO_Init();
#if ODRIVE_BOARD_HAS_DMA_INIT
    MX_DMA_Init();
#endif
    MX_ADC1_Init();
    MX_ADC2_Init();
    MX_OPAMP1_Init();
    MX_OPAMP2_Init();
    MX_OPAMP3_Init();
    MX_TIM1_Init();
    MX_COMP1_Init();
    MX_DAC1_Init();
    MX_DAC3_Init();
    MX_USART3_UART_Init();
    MX_SPI3_Init();
    MX_TIM4_Init();
#ifdef HAL_FDCAN_MODULE_ENABLED
    MX_FDCAN1_Init();
#endif

    HAL_NVIC_SetPriority(ControlLoop_IRQn, 6U, 0U);
    HAL_NVIC_EnableIRQ(ControlLoop_IRQn);

    __HAL_DBGMCU_FREEZE_TIM1();

    if ((HAL_OPAMP_SelfCalibrate(&hopamp1) != HAL_OK) ||
        (HAL_OPAMP_SelfCalibrate(&hopamp2) != HAL_OK) ||
        (HAL_OPAMP_SelfCalibrate(&hopamp3) != HAL_OK) ||
        (HAL_OPAMP_Start(&hopamp1) != HAL_OK) ||
        (HAL_OPAMP_Start(&hopamp2) != HAL_OK) ||
        (HAL_OPAMP_Start(&hopamp3) != HAL_OK) ||
        (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) ||
        (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK)) {
        return false;
    }

    if ((HAL_DAC_SetValue(&hdac3, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 3000U) != HAL_OK) ||
        (HAL_DAC_Start(&hdac3, DAC_CHANNEL_1) != HAL_OK) ||
        (HAL_DAC_Start(&hdac1, DAC_CHANNEL_1) != HAL_OK) ||
        (HAL_COMP_Start(&hcomp1) != HAL_OK) ||
        (HAL_TIMEx_HallSensor_Start_IT(&htim4) != HAL_OK)) {
        return false;
    }

    if (!clear_hardware_fault()) {
        return false;
    }

    poll_regular_channels();

    return true;
}

void start_timers(void)
{
    CRITICAL_SECTION() {
        if ((HAL_ADCEx_InjectedStart(&hadc1) != HAL_OK) ||
            (HAL_ADCEx_InjectedStart(&hadc2) != HAL_OK)) {
            motors[0].disarm_with_error(Motor::ERROR_BAD_TIMING);
            return;
        }

        TIM1->CCR4 = TIM_1_8_PERIOD_CLOCKS - 1U;

        __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC | ADC_FLAG_JEOS);
        __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_EOC);
        __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_OVR);
        __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_JEOC | ADC_FLAG_JEOS);
        __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_EOC);
        __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_OVR);

        __HAL_TIM_CLEAR_IT(&htim1, TIM_IT_UPDATE);
        __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_UPDATE);

        (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
        (void)HAL_TIM_Base_Start_IT(&htim1);
    }
}

volatile uint32_t timestamp_ = 0U;
volatile bool counting_down_ = false;

void odrive_tim1_update_irqhandler(void)
{
    COUNT_IRQ(TIM1_UP_TIM16_IRQn);

    if ((__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_UPDATE) == RESET) ||
        (__HAL_TIM_GET_IT_SOURCE(&htim1, TIM_IT_UPDATE) == RESET)) {
        return;
    }

    __HAL_TIM_CLEAR_IT(&htim1, TIM_IT_UPDATE);
    odrive_board_adc_debug.timer_update_count++;

    const bool counting_down = (TIM1->CR1 & TIM_CR1_DIR) != 0U;
    const bool timer_update_missed =
        counting_direction_valid && (counting_down_ == counting_down);

    if (timer_update_missed) {
        motors[0].disarm_with_error(Motor::ERROR_TIMER_UPDATE_MISSED);
        odrive_board_adc_debug.timer_update_missed_count++;
        return;
    }

    counting_direction_valid = true;
    counting_down_ = counting_down;
    odrive_board_adc_debug.counting_down = counting_down;
    timestamp_ += kCurrentSampleTicks;

    const bool real_current_sample_half_cycle =
#if ODRIVE_G4_REAL_CURRENT_ON_COUNTING_DOWN
        counting_down;
#else
        !counting_down;
#endif

    if (real_current_sample_half_cycle) {
        TaskTimer::enabled = odrv.task_timers_armed_;
        odrv.sampling_cb();
        NVIC->STIR = static_cast<uint32_t>(ControlLoop_IRQn) & 0x1FFUL;
    } else {
        TIM1->CCR1 =
        TIM1->CCR2 =
        TIM1->CCR3 =
            TIM_1_8_PERIOD_CLOCKS / 2U;
        odrive_board_adc_debug.pwm_ccr[0] = TIM1->CCR1;
        odrive_board_adc_debug.pwm_ccr[1] = TIM1->CCR2;
        odrive_board_adc_debug.pwm_ccr[2] = TIM1->CCR3;
        odrive_board_adc_debug.pwm_fallback_count++;
    }
}

void ControlLoop_IRQHandler(void)
{
    COUNT_IRQ(ControlLoop_IRQn);

    const uint32_t timestamp = timestamp_;
    std::optional<Iph_ABC_t> current0;
    std::optional<Iph_ABC_t> current1;

    odrive_board_adc_debug.control_loop_count++;

    if (!fetch_and_reset_adcs(&current0, 0U)) {
        motors[0].disarm_with_error(Motor::ERROR_BAD_TIMING);
        odrive_board_adc_debug.adc_bad_timing_count++;
    }

#if !ODRIVE_G4_USE_SECOND_ADC_SAMPLE_FOR_CURRENT
    if (!(TIM1->BDTR & TIM_BDTR_MOE_Msk)) {
        current0 = Iph_ABC_t{0.0f, 0.0f, 0.0f};
    }

    motors[0].current_meas_cb(timestamp, current0);
    odrv.control_loop_cb(timestamp);
#endif

    MEASURE_TIME(odrv.task_times_.dc_calib_wait) {
        while (__HAL_ADC_GET_FLAG(&hadc2, ADC_FLAG_JEOS) == 0U) {
        }
    }

    if (!fetch_and_reset_adcs(&current1, 1U)) {
        motors[0].disarm_with_error(Motor::ERROR_BAD_TIMING);
        odrive_board_adc_debug.adc_bad_timing_count++;
    }

#if ODRIVE_G4_USE_SECOND_ADC_SAMPLE_FOR_CURRENT
    if (!(TIM1->BDTR & TIM_BDTR_MOE_Msk)) {
        current1 = Iph_ABC_t{0.0f, 0.0f, 0.0f};
    }

    motors[0].current_meas_cb(timestamp, current1);
    odrv.control_loop_cb(timestamp);
    motors[0].dc_calib_cb(timestamp, current0);
#else
    motors[0].dc_calib_cb(timestamp + kCurrentSampleTicks, current1);
#endif
    motors[0].pwm_update_cb(timestamp + 3U * kCurrentSampleTicks);

    if (timestamp_ != timestamp + kCurrentSampleTicks) {
        motors[0].disarm_with_error(Motor::ERROR_CONTROL_DEADLINE_MISSED);
    }

    odrv.task_timers_armed_ = odrv.task_timers_armed_ && !TaskTimer::enabled;
    TaskTimer::enabled = false;
}

void odrive_adc_injected_callback(void)
{
    odrive_board_adc_debug.injected_count++;
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    if (hadc == &hadc1) {
        odrive_adc_injected_callback();
    }
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef* hspi)
{
    HAL_SPI_TxRxCpltCallback(hspi);
}

void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef* hspi)
{
    HAL_SPI_TxRxCpltCallback(hspi);
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef* hspi)
{
    if (hspi == &hspi3) {
        spi3_arbiter.on_complete();
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == Button3_Pin) {
        odrv.clear_errors();
        clear_hardware_fault();
    }
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef* htim)
{
    if (htim == &htim4) {
        encoders[0].sample_now();
    }
}

void odrive_background_task_1ms(void)
{
    poll_regular_channels();

    if (hardware_fault_active()) {
        motors[0].disarm_with_error(Motor::ERROR_DRV_FAULT);
    }

    set_status_led(axes[0].motor_.is_armed_ || odrv.any_error());
}

int fputc(int ch, FILE* f)
{
    (void)f;
    while ((USART3->ISR & USART_ISR_TXE_TXFNF) == 0U) {
    }
    USART3->TDR = static_cast<uint8_t>(ch);
    return ch;
}

#ifdef HAL_FDCAN_MODULE_ENABLED
void FDCAN_Config(void)
{
    FDCAN_FilterTypeDef sFilterConfig = {};

    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);

    sFilterConfig.IdType = FDCAN_EXTENDED_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_RANGE;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1 = 0x00000000;
    sFilterConfig.FilterID2 = 0x01ffffff;
    HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig);

    TxHeader.Identifier = 0x1B;
    TxHeader.IdType = FDCAN_EXTENDED_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0x52;

    HAL_FDCAN_Start(&hfdcan1);
}
#endif

} // extern "C"
