/*
 * Board layer ported from ODrive's Board/v3/board.cpp.
 *
 * The object graph follows ODrive's firmware. Hardware initialization and the
 * current-sampling ISR are adapted to this STM32G4 single-axis board.
 */

#include <Platform/stm32g431.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <optional>

#include <Platform/application.hpp>
#include <Platform/platform.hpp>
#include <task_timer.hpp>
#include <Drivers/STM32/stm32_spi_arbiter.hpp>
#include <Drivers/STM32/stm32_system.h>
#include <Drivers/KTH7824/kth7824.h>

#include <adc.h>
#include <comp.h>
#include <dac.h>
#include <gpio.h>
#include <main.h>
#include <opamp.h>
#include <spi.h>
#include <tim.h>
#include <usart.h>
#include <cmsis_os.h>
#include <arm_math.h>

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

extern "C" float our_arm_sin_f32(float angle_radians)
{
    return arm_sin_f32(angle_radians);
}

extern "C" float our_arm_cos_f32(float angle_radians)
{
    return arm_cos_f32(angle_radians);
}

#define ControlLoop_IRQHandler TIM8_UP_IRQHandler
#define ControlLoop_IRQn TIM8_UP_IRQn

bool TaskTimer::enabled = false;

namespace {

constexpr uint32_t adc_resolution_bits = 12U;
constexpr uint32_t adc_code_count = 1UL << adc_resolution_bits;
constexpr uint32_t adc_midpoint = adc_code_count / 2UL;
constexpr float adc_full_scale = static_cast<float>(adc_code_count);
constexpr float adc_ref_voltage = 3.3f;
constexpr uint16_t analog_channel_count = 16U;
constexpr uint32_t kCurrentSampleTicks =
    TIM_1_8_PERIOD_CLOCKS * (TIM_1_8_RCR + 1U);

Stm32SpiArbiter::SpiTask encoder_spi_task{};
Stm32Gpio encoder_cs_gpio = Stm32Gpio::none;
motorcontrol_platform::SpiCallback encoder_spi_callback = nullptr;
void* encoder_spi_context = nullptr;
uint16_t analog_samples[analog_channel_count] = {};
uint16_t latest_command_raw = 0U;
uint16_t latest_vbus_raw = 0U;
bool counting_direction_valid = false;
bool gate_driver_configured = false;
bool gate_driver_is_ready = false;
bool gate_driver_is_enabled = false;
kth7824_t kth7824_encoder{};

void kth7824_select(void*, bool selected);
void kth7824_delay_us(void*, uint32_t delay_us);
void kth7824_delay_ms(void*, uint32_t delay_ms);
bool kth7824_transfer16(void*, uint16_t tx_word, uint16_t* rx_word);

} // namespace

Stm32SpiArbiter spi3_arbiter{&hspi3};
Stm32SpiArbiter& ext_spi_arbiter = spi3_arbiter;

const kth7824_config_t kth7824_hw_config = {
    .user_data = nullptr,
    .transfer16 = kth7824_transfer16,
    .select = kth7824_select,
    .delay_us = kth7824_delay_us,
    .delay_ms = kth7824_delay_ms,
    .pole_pairs = 0.0f,
    .electrical_offset_rad = 0.0f,
    .invert_direction = false,
};

UART_HandleTypeDef* uart_a = &huart3;
UART_HandleTypeDef* uart_b = nullptr;
UART_HandleTypeDef* uart_c = nullptr;

Stm32Gpio gpios[GPIO_COUNT] = {
    {nullptr, 0},
    {GPIOB, GPIO_PIN_10},
    {GPIOB, GPIO_PIN_11},
    {GPIOA, GPIO_PIN_0},
    {GPIOB, GPIO_PIN_12},
    {nullptr, 0},
    {nullptr, 0},
    {nullptr, 0},
    {nullptr, 0},
    {GPIOB, GPIO_PIN_6},
    {GPIOB, GPIO_PIN_7},
    {GPIOB, GPIO_PIN_8},
    {nullptr, 0},
    {nullptr, 0},
    {nullptr, 0},
    {nullptr, 0},
    {nullptr, 0},
};

std::array<GpioFunction, 3> alternate_functions[GPIO_COUNT] = {
    /* GPIO0 */ {{}} ,
    /* GPIO1 */ {{{ODriveIntf::GPIO_MODE_UART_A, GPIO_AF7_USART3}}},
    /* GPIO2 */ {{{ODriveIntf::GPIO_MODE_UART_A, GPIO_AF7_USART3}}},
    /* GPIO3 */ {{}},
    /* GPIO4 */ {{}},
    /* GPIO5 */ {{}},
    /* GPIO6 */ {{}},
    /* GPIO7 */ {{}},
    /* GPIO8 */ {{}},
    /* ENC0_A */ {{{ODriveIntf::GPIO_MODE_ENC0, GPIO_AF2_TIM4}}},
    /* ENC0_B */ {{{ODriveIntf::GPIO_MODE_ENC0, GPIO_AF2_TIM4}}},
    /* ENC0_Z */ {{{ODriveIntf::GPIO_MODE_ENC0, GPIO_AF2_TIM4}}},
    /* GPIO12 */ {{}},
    /* GPIO13 */ {{}},
    /* GPIO14 */ {{}},
    /* GPIO15 */ {{}},
    /* GPIO16 */ {{}},
};

volatile odrive_board_adc_debug_t odrive_board_adc_debug = {};
volatile uint32_t timestamp_ = 0U;
volatile bool counting_down_ = false;

void safety_critical_arm_brake_resistor(void) {
    CRITICAL_SECTION() {
        for (auto& axis : axes) {
            axis.motor_.I_bus_ = 0.0f;
        }
        odrv.brake_resistor_armed_ = true;
    }
}

void safety_critical_disarm_brake_resistor(void) {
    const bool was_armed = odrv.brake_resistor_armed_;
    CRITICAL_SECTION() {
        odrv.brake_resistor_armed_ = false;
    }
    if (was_armed) {
        for (auto& axis : axes) {
            axis.motor_.disarm();
        }
    }
}

void safety_critical_apply_brake_resistor_timings(
    uint32_t low_off, uint32_t high_on) {
    (void)low_off;
    (void)high_on;
}

extern "C" void vbus_sense_adc_cb(uint32_t adc_value) {
    odrv.vbus_voltage_ = static_cast<float>(adc_value) * adc_ref_voltage *
                         VBUS_S_DIVIDER_RATIO / adc_full_scale;
}

namespace motorcontrol_platform {

bool brake_resistor_required() {
    return odrv.config_.enable_brake_resistor;
}

bool brake_resistor_armed() {
    return odrv.brake_resistor_armed_;
}

void update_brake_current() {
    float ibus_sum = 0.0f;
    for (auto& axis : axes) {
        if (axis.motor_.is_armed_) {
            ibus_sum += axis.motor_.I_bus_;
        }
    }

    float brake_current = 0.0f;
    if (odrv.config_.enable_brake_resistor) {
        if (!(odrv.config_.brake_resistance > 0.0f)) {
            odrv.disarm_with_error(ODrive::ERROR_INVALID_BRAKE_RESISTANCE);
            return;
        }
        brake_current = std::max(
            -ibus_sum - odrv.config_.max_regen_current, 0.0f);
    }

    odrv.brake_resistor_current_ = brake_current;
    odrv.ibus_ += odrv.ibus_report_filter_k_ * (ibus_sum - odrv.ibus_);

    if (ibus_sum > odrv.config_.dc_max_positive_current) {
        odrv.disarm_with_error(ODrive::ERROR_DC_BUS_OVER_CURRENT);
    } else if (ibus_sum < odrv.config_.dc_max_negative_current) {
        odrv.disarm_with_error(ODrive::ERROR_DC_BUS_OVER_REGEN_CURRENT);
    }
}

void write_mechanical_brake(uint16_t pin, bool state) {
    if (pin < GPIO_COUNT &&
        odrv.config_.gpio_modes[pin] == ODriveIntf::GPIO_MODE_MECH_BRAKE) {
        gpios[pin].write(state);
    }
}

} // namespace motorcontrol_platform

namespace {

void kth7824_select(void*, bool selected) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9,
                      selected ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void kth7824_delay_us(void*, uint32_t delay_us) {
    if ((delay_us == 0U) || (SystemCoreClock == 0U)) {
        return;
    }
    const uint32_t start_cycle = DWT->CYCCNT;
    uint32_t delay_cycles = (SystemCoreClock / 1000000U) * delay_us;
    if (delay_cycles == 0U) {
        delay_cycles = 1U;
    }
    while ((uint32_t)(DWT->CYCCNT - start_cycle) < delay_cycles) {
        __NOP();
    }
}

void kth7824_delay_ms(void*, uint32_t delay_ms) {
    HAL_Delay(delay_ms);
}

bool kth7824_transfer16(void*, uint16_t tx_word, uint16_t* rx_word) {
    uint8_t tx_data[2] = {
        static_cast<uint8_t>(tx_word >> 8),
        static_cast<uint8_t>(tx_word & 0xffU),
    };
    uint8_t rx_data[2] = {};
    if (HAL_SPI_TransmitReceive(&hspi3, tx_data, rx_data,
                                sizeof(tx_data), 1U) != HAL_OK) {
        return false;
    }
    if (rx_word) {
        *rx_word = static_cast<uint16_t>(
            (static_cast<uint16_t>(rx_data[0]) << 8) | rx_data[1]);
    }
    return true;
}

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
    constexpr uint16_t command_adc_channel = 11U;
    constexpr uint16_t vbus_adc_channel = 1U;

    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 1U) == HAL_OK) {
        latest_command_raw = static_cast<uint16_t>(HAL_ADC_GetValue(&hadc1));
        motorcontrol_platform::store_analog_sample(
            command_adc_channel, latest_command_raw);
    }

    HAL_ADC_Start(&hadc2);
    if (HAL_ADC_PollForConversion(&hadc2, 1U) == HAL_OK) {
        latest_vbus_raw = static_cast<uint16_t>(HAL_ADC_GetValue(&hadc2));
        motorcontrol_platform::store_analog_sample(
            vbus_adc_channel, latest_vbus_raw);
        vbus_sense_adc_cb(latest_vbus_raw);
    }
}

bool hardware_fault_active()
{
    return __HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_BREAK) != RESET;
}

bool clear_hardware_fault()
{
    if (HAL_COMP_GetOutputLevel(&hcomp1) == COMP_OUTPUT_LEVEL_HIGH) {
        return false;
    }

    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_BREAK);
    return !hardware_fault_active();
}

bool fetch_and_reset_adcs(std::optional<Iph_ABC_t>* current0)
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
    odrive_board_adc_debug.vbus_voltage_v = odrv.vbus_voltage_;

    if (gate_driver_is_ready) {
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

    ADC1->ISR = ADC_FLAG_JEOC | ADC_FLAG_JEOS | ADC_FLAG_EOC | ADC_FLAG_OVR;
    ADC2->ISR = ADC_FLAG_JEOC | ADC_FLAG_JEOS | ADC_FLAG_EOC | ADC_FLAG_OVR;

    return true;
}

uint16_t channel_from_gpio(const Stm32Gpio& gpio)
{
    if (gpio.port_ == GPIOA) {
        if (gpio.pin_mask_ == GPIO_PIN_0) return 1U;
        if (gpio.pin_mask_ == GPIO_PIN_2 || gpio.pin_mask_ == GPIO_PIN_6) return 3U;
    } else if (gpio.port_ == GPIOB) {
        if (gpio.pin_mask_ == GPIO_PIN_1) return 12U;
        if (gpio.pin_mask_ == GPIO_PIN_12) return 11U;
    }
    return UINT16_MAX;
}

void encoder_spi_complete(void*, bool success)
{
    Stm32SpiArbiter::release_task(&encoder_spi_task);
    if (encoder_spi_callback) {
        encoder_spi_callback(encoder_spi_context, success);
    }
}

} // namespace

namespace motorcontrol_platform {

uint32_t enter_critical()
{
    const uint32_t state = __get_PRIMASK();
    __disable_irq();
    return state;
}

void exit_critical(uint32_t state)
{
    if (state == 0U) {
        __enable_irq();
    }
}

void delay_ms(uint32_t milliseconds)
{
    osDelay(milliseconds);
}

uint32_t monotonic_millis()
{
    return HAL_GetTick();
}

uint32_t monotonic_micros()
{
    uint32_t milliseconds;
    uint32_t cycles;
    do {
        milliseconds = HAL_GetTick();
        cycles = TIM_TIME_BASE->CNT;
    } while (milliseconds != HAL_GetTick());
    return 1000UL * milliseconds +
           cycles / (TIM_APB1_CLOCK_HZ / 1000000UL);
}

uint32_t task_timer_sample()
{
    constexpr uint32_t clocks_per_count =
        TIM_1_8_CLOCK_HZ / TIM_APB1_CLOCK_HZ;
    return clocks_per_count * TIM_TIME_BASE->CNT;
}

void* start_thread(void (*entry)(void*), void* context,
                   int32_t priority, uint32_t stack_size_bytes)
{
    const osThreadDef_t definition = {
        const_cast<char*>("axis"), reinterpret_cast<os_pthread>(entry),
        static_cast<osPriority>(priority), 0,
        stack_size_bytes / sizeof(StackType_t)};
    return osThreadCreate(&definition, context);
}

void wait_for_signal(uint32_t signal)
{
    (void)osSignalWait(static_cast<int32_t>(signal), osWaitForever);
}

} // namespace motorcontrol_platform

namespace motorcontrol_platform {

void pwm_start()
{
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    (void)HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    (void)HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    (void)HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
}

void pwm_set(const uint16_t timings[3], bool enable_on_update)
{
    TIM1->CCR1 = timings[0];
    TIM1->CCR2 = timings[1];
    TIM1->CCR3 = timings[2];
    if (enable_on_update) {
        TIM1->BDTR |= TIM_BDTR_AOE;
    }
}

void pwm_disable()
{
    TIM1->BDTR &= ~TIM_BDTR_AOE;
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
}

bool pwm_enabled()
{
    return (TIM1->BDTR & TIM_BDTR_MOE) != 0U;
}

bool current_sense_configure(float requested_gain, float* actual_gain)
{
    (void)requested_gain;
    constexpr float gain =
        adc_ref_voltage /
        (adc_full_scale * 0.001f * ODRIVE_G4_CURRENT_LSB_TO_AMP);
    if (actual_gain) {
        *actual_gain = gain;
    }
    gate_driver_configured = true;
    return true;
}

bool current_sample_valid(uint32_t sample)
{
    constexpr uint32_t lower_bound = static_cast<uint32_t>(
        adc_full_scale * CURRENT_SENSE_MIN_VOLT / adc_ref_voltage);
    constexpr uint32_t upper_bound = static_cast<uint32_t>(
        adc_full_scale * CURRENT_SENSE_MAX_VOLT / adc_ref_voltage);
    return sample >= lower_bound && sample <= upper_bound;
}

float current_sample_to_voltage(uint32_t sample)
{
    const int32_t centered_sample =
        static_cast<int32_t>(sample) - static_cast<int32_t>(adc_midpoint);
    return static_cast<float>(centered_sample) *
           (adc_ref_voltage / adc_full_scale);
}

bool gate_driver_init()
{
    gate_driver_is_ready = gate_driver_configured;
    return gate_driver_is_ready;
}

void gate_driver_check()
{
}

bool gate_driver_ready()
{
    return gate_driver_is_ready;
}

uint32_t gate_driver_error()
{
    return gate_driver_is_ready ? 0U : 1U;
}

void gate_driver_enable(bool enabled)
{
    gate_driver_is_enabled = enabled;
}

void encoder_incremental_start()
{
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
}

int16_t encoder_incremental_read()
{
    return static_cast<int16_t>(TIM4->CNT);
}

void encoder_incremental_write(int32_t count)
{
    TIM4->CNT = static_cast<uint32_t>(count);
}

bool encoder_index_subscribe(Callback, void*)
{
    return false;
}

void encoder_index_unsubscribe()
{
}

uint8_t encoder_hall_read()
{
    return (gpios[9].read() ? 1U : 0U)
         | (gpios[10].read() ? 2U : 0U)
         | (gpios[11].read() ? 4U : 0U);
}

float encoder_analog_read(uint16_t gpio_num)
{
    return motorcontrol_platform::read_analog_relative(
        motorcontrol_platform::gpio_to_analog_channel(gpio_num));
}

void encoder_spi_configure(int mode, uint16_t cs_gpio_num)
{
    encoder_cs_gpio = (mode == 260)
        ? Stm32Gpio{GPIOA, GPIO_PIN_15}
        : (cs_gpio_num < GPIO_COUNT ? gpios[cs_gpio_num] : Stm32Gpio::none);

    encoder_cs_gpio.config(GPIO_MODE_OUTPUT_PP, GPIO_PULLUP);
    encoder_cs_gpio.write(true);

    encoder_spi_task.config = {
        .Mode = SPI_MODE_MASTER,
        .Direction = SPI_DIRECTION_2LINES,
        .DataSize = SPI_DATASIZE_16BIT,
        .CLKPolarity = (mode == 258 || mode == 260 || mode == 261)
                     ? SPI_POLARITY_HIGH : SPI_POLARITY_LOW,
        .CLKPhase = SPI_PHASE_2EDGE,
        .NSS = SPI_NSS_SOFT,
        .BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16,
        .FirstBit = SPI_FIRSTBIT_MSB,
        .TIMode = SPI_TIMODE_DISABLE,
        .CRCCalculation = SPI_CRCCALCULATION_DISABLE,
        .CRCPolynomial = 10,
    };
}

bool encoder_spi_start(
    uint16_t* tx, uint16_t* rx, SpiCallback callback, void* context)
{
    if (!Stm32SpiArbiter::acquire_task(&encoder_spi_task)) {
        return false;
    }

    encoder_spi_callback = callback;
    encoder_spi_context = context;
    encoder_spi_task.ncs_gpio = encoder_cs_gpio;
    encoder_spi_task.tx_buf = reinterpret_cast<uint8_t*>(tx);
    encoder_spi_task.rx_buf = reinterpret_cast<uint8_t*>(rx);
    encoder_spi_task.length = 1;
    encoder_spi_task.on_complete = encoder_spi_complete;
    encoder_spi_task.on_complete_ctx = nullptr;
    encoder_spi_task.next = nullptr;
    ext_spi_arbiter.transfer_async(&encoder_spi_task);
    return true;
}

bool encoder_kth7824_init(float pole_pairs)
{
    kth7824_config_t config = kth7824_hw_config;
    config.pole_pairs = pole_pairs;
    kth7824_init(&kth7824_encoder, &config);
    kth7824_select(nullptr, false);
    return true;
}

bool encoder_kth7824_read(uint16_t* raw_angle)
{
    return kth7824_read_raw_angle(&kth7824_encoder, raw_angle);
}

bool gpio_read(uint16_t pin)
{
    return pin < GPIO_COUNT ? gpios[pin].read() : false;
}

bool gpio_write(uint16_t pin, bool state)
{
    if (pin >= GPIO_COUNT) {
        return false;
    }
    gpios[pin].write(state);
    return true;
}

bool gpio_configure(uint16_t index, ODriveIntf::GpioMode mode)
{
    if (index >= GPIO_COUNT) {
        return false;
    }
    Stm32Gpio gpio = gpios[index];
    if (!gpio) {
        return true; /* 引脚不可用，跳过（与旧行为一致） */
    }

    GPIO_InitTypeDef GPIO_InitStruct;
    GPIO_InitStruct.Pin = gpio.pin_mask_;

    // Set Alternate Function setting for this GPIO mode
    if (mode == ODriveIntf::GPIO_MODE_DIGITAL ||
        mode == ODriveIntf::GPIO_MODE_DIGITAL_PULL_UP ||
        mode == ODriveIntf::GPIO_MODE_DIGITAL_PULL_DOWN ||
        mode == ODriveIntf::GPIO_MODE_MECH_BRAKE ||
        mode == ODriveIntf::GPIO_MODE_STATUS ||
        mode == ODriveIntf::GPIO_MODE_ANALOG_IN) {
        GPIO_InitStruct.Alternate = 0;
    } else {
        auto it = std::find_if(
                alternate_functions[index].begin(),
                alternate_functions[index].end(),
                [mode](auto a) { return a.mode == mode; });

        if (it == alternate_functions[index].end()) {
            return false; // this GPIO doesn't support the selected mode
        }
        GPIO_InitStruct.Alternate = it->alternate_function;
    }

    switch (mode) {
        case ODriveIntf::GPIO_MODE_DIGITAL: {
            GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
            GPIO_InitStruct.Pull = GPIO_NOPULL;
            GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
        } break;
        case ODriveIntf::GPIO_MODE_DIGITAL_PULL_UP: {
            GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
            GPIO_InitStruct.Pull = GPIO_PULLUP;
            GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
        } break;
        case ODriveIntf::GPIO_MODE_DIGITAL_PULL_DOWN: {
            GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
            GPIO_InitStruct.Pull = GPIO_PULLDOWN;
            GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
        } break;
        case ODriveIntf::GPIO_MODE_ANALOG_IN: {
            GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
            GPIO_InitStruct.Pull = GPIO_NOPULL;
        } break;
        case ODriveIntf::GPIO_MODE_UART_A: {
            GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
            GPIO_InitStruct.Pull = (index == 0) ? GPIO_PULLDOWN : GPIO_PULLUP;
            GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        } break;
        case ODriveIntf::GPIO_MODE_UART_B: {
            GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
            GPIO_InitStruct.Pull = (index == 0) ? GPIO_PULLDOWN : GPIO_PULLUP;
            GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        } break;
        case ODriveIntf::GPIO_MODE_UART_C: {
            GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
            GPIO_InitStruct.Pull = (index == 0) ? GPIO_PULLDOWN : GPIO_PULLUP;
            GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        } break;
        case ODriveIntf::GPIO_MODE_CAN_A: {
            GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
            GPIO_InitStruct.Pull = GPIO_NOPULL;
            GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        } break;
        case ODriveIntf::GPIO_MODE_I2C_A: {
            GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
            GPIO_InitStruct.Pull = GPIO_PULLUP;
            GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        } break;
        case ODriveIntf::GPIO_MODE_PWM: {
            GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
            GPIO_InitStruct.Pull = GPIO_PULLDOWN;
            GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
        } break;
        case ODriveIntf::GPIO_MODE_ENC0:
        case ODriveIntf::GPIO_MODE_ENC1:
        case ODriveIntf::GPIO_MODE_ENC2: {
            GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
            GPIO_InitStruct.Pull = GPIO_NOPULL;
            GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
        } break;
        case ODriveIntf::GPIO_MODE_MECH_BRAKE:
        case ODriveIntf::GPIO_MODE_STATUS: {
            GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
            GPIO_InitStruct.Pull = GPIO_NOPULL;
            GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
        } break;
        default: {
            return false;
        }
    }

    HAL_GPIO_Init(gpio.port_, &GPIO_InitStruct);
    return true;
}

bool gpio_subscribe(uint16_t pin, bool rising, bool falling,
                    void (*callback)(void*), void* context)
{
    return pin < GPIO_COUNT &&
           gpios[pin].subscribe(rising, falling, callback, context);
}

void gpio_unsubscribe(uint16_t pin)
{
    if (pin < GPIO_COUNT) {
        gpios[pin].unsubscribe();
    }
}

uint16_t gpio_to_analog_channel(uint16_t pin)
{
    return pin < GPIO_COUNT ? channel_from_gpio(gpios[pin]) : UINT16_MAX;
}

float read_analog_relative(uint16_t channel)
{
    return channel < analog_channel_count
        ? static_cast<float>(analog_samples[channel]) / adc_full_scale
        : NAN;
}

void store_analog_sample(uint16_t channel, uint16_t raw_value)
{
    if (channel < analog_channel_count) {
        analog_samples[channel] = raw_value;
    }
}

} // namespace motorcontrol_platform

extern "C" {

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

void start_adc_pwm(void) {
    for (auto& axis : axes) {
        axis.motor_.disarm();
    }

    const uint16_t half_period =
        static_cast<uint16_t>(TIM_1_8_PERIOD_CLOCKS / 2U);
    const uint16_t timings[3] = {half_period, half_period, half_period};
    motorcontrol_platform::pwm_set(timings, false);
    motorcontrol_platform::pwm_start();

    osDelay(2);
    start_timers();

    if (odrv.config_.enable_brake_resistor) {
        safety_critical_arm_brake_resistor();
    }
}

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

    if (!fetch_and_reset_adcs(&current0)) {
        motors[0].disarm_with_error(Motor::ERROR_BAD_TIMING);
        odrive_board_adc_debug.adc_bad_timing_count++;
    }

#if !ODRIVE_G4_USE_SECOND_ADC_SAMPLE_FOR_CURRENT
    if (!(TIM1->BDTR & TIM_BDTR_MOE_Msk)) {
        current0 = Iph_ABC_t{0.0f, 0.0f, 0.0f};
    }

    odrv.do_fast_checks();
    motors[0].current_meas_cb(timestamp, current0, odrv.vbus_voltage_);
    odrv.control_loop_cb(timestamp);
#endif

    MEASURE_TIME(odrv.task_times_.dc_calib_wait) {
        while (__HAL_ADC_GET_FLAG(&hadc2, ADC_FLAG_JEOS) == 0U) {
        }
    }

    if (!fetch_and_reset_adcs(&current1)) {
        motors[0].disarm_with_error(Motor::ERROR_BAD_TIMING);
        odrive_board_adc_debug.adc_bad_timing_count++;
    }

#if ODRIVE_G4_USE_SECOND_ADC_SAMPLE_FOR_CURRENT
    if (!(TIM1->BDTR & TIM_BDTR_MOE_Msk)) {
        current1 = Iph_ABC_t{0.0f, 0.0f, 0.0f};
    }

    odrv.do_fast_checks();
    motors[0].current_meas_cb(timestamp, current1, odrv.vbus_voltage_);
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

} // extern "C"
