/*
 * AT32M412 平台实现（AT32M412-LV-Motor-EV V1.0 评估板）。
 *
 * 与 stm32g431.cpp 平行，实现 platform.hpp 定义的 motorcontrol_platform 接口。
 * 硬件配置参考雅特力 pmsm_foc_magnetic_encoder 工程（KTH7824 方案，已在 EV 板跑通）。
 *
 * 移植阶段（见 docs/PORTING_AT32M412_CN.md）：
 *   - 阶段 A-C 已实现：时钟、GPIO、PWM(TMR1+Break)、ADC 注入电流采样、KTH7824(SPI2)
 *   - 阶段 D 待完成：控制环 ISR 与 ODrive 采样/控制回调闭合
 *   - 阶段 E-G 待完成：编码器联调、电机校准、NVM、CANopen
 */

#include <Platform/at32m412.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <optional>

#include <Platform/application.hpp>
#include <Platform/platform.hpp>
#include <task_timer.hpp>
#include <Drivers/KTH7824/kth7824.h>
#include <cmsis_os.h>
#include <arm_math.h>

/* AT32 固件库与 BSP */
extern "C" {
#include "at32m412_416.h"
#include "at32m412_416_conf.h"
#include "at32m412_416_clock.h"
}

extern "C" float our_arm_sin_f32(float angle_radians)
{
    return arm_sin_f32(angle_radians);
}

extern "C" float our_arm_cos_f32(float angle_radians)
{
    return arm_cos_f32(angle_radians);
}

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

/* TMR1 CH4 触发 ADC 注入采样的比较值；参照 AT32 惯例位于周期末端，
   具体位置需在阶段 C 硬件标定时微调 */
constexpr uint16_t adc_trigger_position =
    static_cast<uint16_t>(TIM_1_8_PERIOD_CLOCKS - 1U - 64U);

/* AT32 EV 板：TWO_SHUNT (U/V) + MOSFET RDS(ON) 采样
   电流 = (V_adc - offset) / (RDS * OP_GAIN)
   零偏由软件在 dc_calib 阶段标定，这里仅提供 ADC 原始值 → 电压换算 */
constexpr float current_sense_gain = 1.0f; /* 电压到电流换算在 Motor 层完成 */

/* KTH7824 SPI 后端状态（阶段 E 异步 SPI 路径使用） */
[[maybe_unused]] motorcontrol_platform::SpiCallback encoder_spi_callback = nullptr;
[[maybe_unused]] void* encoder_spi_context = nullptr;
kth7824_t kth7824_encoder{};

/* 编码器 Index（EXINT3/PB3）回调状态 */
motorcontrol_platform::Callback encoder_index_callback = nullptr;
void* encoder_index_context = nullptr;

/* 普通模拟量采样缓存（索引 = ADC 通道号） */
uint16_t analog_samples[analog_channel_count] = {};
uint16_t latest_vbus_raw = 0U;

bool counting_direction_valid = false;
bool gate_driver_configured = false;
bool gate_driver_is_ready = false;
bool gate_driver_is_enabled = false;

volatile uint32_t timestamp_ = 0U;
volatile bool counting_down_ = false;

/* ------------------------------------------------------------------ */
/* 内部函数原型                                                        */
/* ------------------------------------------------------------------ */

void kth7824_select(void*, bool selected);
void kth7824_delay_us(void*, uint32_t delay_us);
void kth7824_delay_ms(void*, uint32_t delay_ms);
bool kth7824_transfer16(void*, uint16_t tx_word, uint16_t* rx_word);

void enable_cycle_counter();
void set_status_led(bool on);
bool hardware_fault_active();
bool clear_hardware_fault();
bool fetch_and_reset_adcs(std::optional<Iph_ABC_t>* current0);
void adc_preempt_init();
void tmr_pwm_init();
void ocp_cmp_init();
void opa_init();

} // namespace

volatile odrive_board_adc_debug_t odrive_board_adc_debug = {};

/* ------------------------------------------------------------------ */
/* 平台实现：安全制动（与 stm32g431.cpp 同构）                         */
/* ------------------------------------------------------------------ */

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
    (void)pin;
    (void)state; /* AT32 EV 板无机械制动输出，预留 */
}

} // namespace motorcontrol_platform

/* ------------------------------------------------------------------ */
/* KTH7824 SPI 后端（AT32 SPI2）                                       */
/* ------------------------------------------------------------------ */

namespace {

void kth7824_select(void*, bool selected) {
    /* KTH7824 CS 为低有效：选中时拉低 */
    gpio_bits_write(GPIOA, GPIO_PINS_15, selected ? FALSE : TRUE);
}

void kth7824_delay_us(void*, uint32_t delay_us) {
    if ((delay_us == 0U) || (system_core_clock == 0U)) {
        return;
    }
    const uint32_t start_cycle = DWT->CYCCNT;
    uint32_t delay_cycles = (system_core_clock / 1000000U) * delay_us;
    if (delay_cycles == 0U) {
        delay_cycles = 1U;
    }
    while ((uint32_t)(DWT->CYCCNT - start_cycle) < delay_cycles) {
        __NOP();
    }
}

void kth7824_delay_ms(void*, uint32_t delay_ms) {
    osDelay(delay_ms);
}

bool kth7824_transfer16(void*, uint16_t tx_word, uint16_t* rx_word) {
    uint16_t rx = 0U;
    uint8_t retry = 0U;

    /* 等待发送缓冲空（TDBE） */
    while (spi_i2s_flag_get(SPI2, SPI_I2S_TDBE_FLAG) == RESET) {
        if (++retry > 200U) {
            return false;
        }
    }
    spi_i2s_data_transmit(SPI2, tx_word);

    /* 等待接收缓冲满（RDBF）——16 位帧传输需要数个 μs，
       必须等待完成再读，否则读到上一帧的陈旧数据。 */
    retry = 0U;
    while (spi_i2s_flag_get(SPI2, SPI_I2S_RDBF_FLAG) == RESET) {
        if (++retry > 200U) {
            return false;
        }
    }
    rx = spi_i2s_data_receive(SPI2);
    if (rx_word) {
        *rx_word = rx;
    }
    return true;
}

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

void enable_cycle_counter()
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void set_status_led(bool on)
{
    /* ERROR_LED: PC14，STATUS1_LED: PC15，低电平点亮 */
    gpio_bits_write(GPIOC, GPIO_PINS_14, on ? TRUE : FALSE);
    gpio_bits_write(GPIOC, GPIO_PINS_15, on ? FALSE : TRUE);
}

bool hardware_fault_active()
{
    return tmr_flag_get(TMR1, TMR_BRK_FLAG) != RESET;
}

bool clear_hardware_fault()
{
    /* CMP1 输出仍为过流状态则不允许清除故障 */
    if (cmp_output_value_get(CMP1_SELECTION) != RESET) {
        return false;
    }
    tmr_flag_clear(TMR1, TMR_BRK_FLAG);
    return !hardware_fault_active();
}

/* 读取 ADC 注入采样结果，重构三相电流（TWO_SHUNT: C = -(A+B)） */
bool fetch_and_reset_adcs(std::optional<Iph_ABC_t>* current0)
{
    const bool all_adcs_done =
        (adc_flag_get(ADC1, ADC_PCCE_FLAG) != RESET) &&
        (adc_flag_get(ADC2, ADC_PCCE_FLAG) != RESET);

    if (!all_adcs_done) {
        return false;
    }

    const uint16_t raw_a =
        adc_preempt_conversion_data_get(ADC1, ADC_PREEMPT_CHANNEL_1);
    const uint16_t raw_b =
        adc_preempt_conversion_data_get(ADC2, ADC_PREEMPT_CHANNEL_1);

    odrive_board_adc_debug.phase_raw[0] = raw_a;
    odrive_board_adc_debug.phase_raw[1] = raw_b;
    odrive_board_adc_debug.phase_raw[2] = 0U;
    odrive_board_adc_debug.command_raw = 0U;
    odrive_board_adc_debug.vbus_raw = latest_vbus_raw;
    odrive_board_adc_debug.vbus_voltage_v = odrv.vbus_voltage_;

    if (gate_driver_is_ready) {
        std::optional<float> phA = motors[0].phase_current_from_adcval(raw_a);
        std::optional<float> phB = motors[0].phase_current_from_adcval(raw_b);

        if (phA.has_value() && phB.has_value()) {
            /* TWO_SHUNT：C 相由三相电流和为零重构 */
            *current0 = {*phA, *phB, -(*phA + *phB)};
            odrive_board_adc_debug.current_valid_count++;
            odrive_board_adc_debug.phase_current_a[0] = *phA;
            odrive_board_adc_debug.phase_current_b[0] = *phB;
            odrive_board_adc_debug.phase_current_c[0] = -(*phA + *phB);
            odrive_board_adc_debug.current_alpha_beta_a[0] = *phA;
            odrive_board_adc_debug.current_alpha_beta_b[0] =
                (*phA + 2.0f * *phB) * 0.57735026919f;
        } else {
            odrive_board_adc_debug.current_invalid_count++;
        }
    }

    adc_flag_clear(ADC1, ADC_PCCE_FLAG | ADC_PCCS_FLAG);
    adc_flag_clear(ADC2, ADC_PCCE_FLAG | ADC_PCCS_FLAG);

    return true;
}

} // namespace

/* ------------------------------------------------------------------ */
/* 平台实现：普通 ADC 通道轮询（母线电压等）                          */
/* ------------------------------------------------------------------ */

/* 软件触发 ADC1 普通通道，采样母线电压等普通模拟量（供应用层周期调用）
   注入采样（TMR1CH4）会抢占普通转换，故等待其在一个注入间隙内完成。 */
void poll_regular_channels()
{
    constexpr uint16_t vbus_adc_channel = 0U; /* PA0, ADC_CHANNEL_0 */

    adc_flag_clear(ADC1, ADC_OCCE_FLAG);
    adc_ordinary_software_trigger_enable(ADC1, TRUE);

    /* 16 位强制回绕计算经过时间（TMR10 65.5ms 回绕），避免超时误判 */
    const uint16_t wait_start = static_cast<uint16_t>(TMR10->cval);
    uint16_t elapsed_ticks = 0U;
    do {
        elapsed_ticks = static_cast<uint16_t>(
            static_cast<uint16_t>(TMR10->cval) - wait_start);
    } while ((adc_flag_get(ADC1, ADC_OCCE_FLAG) == RESET) &&
             (elapsed_ticks < 1000U));

    if (adc_flag_get(ADC1, ADC_OCCE_FLAG) != RESET) {
        adc_flag_clear(ADC1, ADC_OCCE_FLAG);
        latest_vbus_raw = adc_ordinary_conversion_data_get(ADC1);
        motorcontrol_platform::store_analog_sample(
            vbus_adc_channel, latest_vbus_raw);
        vbus_sense_adc_cb(latest_vbus_raw);
    }
}

/* ------------------------------------------------------------------ */
/* 平台实现：时间 / 临界区 / 线程                                      */
/* ------------------------------------------------------------------ */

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
    return static_cast<uint32_t>(xTaskGetTickCount());
}

/* TMR14 以 1 MHz 自由运行，提供微秒精度（16 位，65ms 回绕，与 ms 组合） */
uint32_t monotonic_micros()
{
    uint32_t milliseconds;
    uint32_t cycles;
    do {
        milliseconds = monotonic_millis();
        cycles = TMR10->cval;
    } while (milliseconds != monotonic_millis());
    return 1000UL * milliseconds + cycles;
}

uint32_t task_timer_sample()
{
    /* TMR10 1MHz → 换算为控制定时器时钟 ticks */
    constexpr uint32_t clocks_per_count = TIM_1_8_CLOCK_HZ / 1000000UL;
    return clocks_per_count * TMR10->cval;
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

/* ------------------------------------------------------------------ */
/* 平台实现：PWM（TMR1 中心对齐 + 互补 + 死区 + Break）               */
/* ------------------------------------------------------------------ */

namespace motorcontrol_platform {

void pwm_start()
{
    tmr_output_enable(TMR1, TRUE);
}

void pwm_set(const uint16_t timings[3], bool enable_on_update)
{
    tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_1, timings[0]);
    tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_2, timings[1]);
    tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_3, timings[2]);
    if (enable_on_update) {
        /* 在更新事件时自动使能输出（AOE, auto output enable） */
        TMR1->brk_bit.aoen = TRUE;
    }
}

void pwm_disable()
{
    /* AT32 硬件约束：TMR1CH4 触发 ADC 注入采样依赖主输出使能（ocmen）。
       软件"关断"改为零电压安全态（三相 50% 占空，净电压为 0），
       保持 ocmen=1 以维持电流采样；硬件过流仍由 CMP1 → Break 切断。 */
    TMR1->brk_bit.aoen = FALSE;
    const uint16_t half_period =
        static_cast<uint16_t>(TIM_1_8_PERIOD_CLOCKS / 2U);
    tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_1, half_period);
    tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_2, half_period);
    tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_3, half_period);
}

bool pwm_enabled()
{
    return TMR1->brk_bit.oen != FALSE;
}

bool current_sense_configure(float requested_gain, float* actual_gain)
{
    (void)requested_gain;
    /* AT32 EV 板：RDS(2.6mΩ) 采样，OPA 固定放大 10.78 倍。
       ODrive 换算链：current = amp_out_volt × rev_gain × shunt_conductance，
       其中 rev_gain = 1/actual_gain，shunt_conductance = 1/RDS。
       因此 actual_gain 必须返回 OPA 增益（10.78），
       使 LSB 电流 = (3.3/4096)/(RDS×OPA_gain) ≈ 0.02875 A/LSB。
       若返回 3.3/(4096×LSB_TO_AMP)=0.028，会把电流多乘 1/RDS ≈ 384 倍。 */
    constexpr float opa_gain = 10.78f;
    if (actual_gain) {
        *actual_gain = opa_gain;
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
    tmr_counter_enable(TMR3, TRUE);
}

int16_t encoder_incremental_read()
{
    return static_cast<int16_t>(tmr_counter_value_get(TMR3));
}

void encoder_incremental_write(int32_t count)
{
    tmr_counter_value_set(TMR3, static_cast<uint32_t>(count));
}

bool encoder_index_subscribe(Callback callback, void* context)
{
    if (!callback) {
        return false;
    }

    /* PB3 → EXINT 线 3（编码器 Index） */
    crm_periph_clock_enable(CRM_SCFG_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);
    scfg_exint_line_config(SCFG_PORT_SOURCE_GPIOB, SCFG_PINS_SOURCE3);

    gpio_init_type gpio_init_struct;
    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_mode = GPIO_MODE_INPUT;
    gpio_init_struct.gpio_out_type = GPIO_OUTPUT_OPEN_DRAIN;
    gpio_init_struct.gpio_pull = GPIO_PULL_NONE;
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init_struct.gpio_pins = GPIO_PINS_3;
    gpio_init(GPIOB, &gpio_init_struct);

    exint_init_type exint_struct;
    exint_default_para_init(&exint_struct);
    exint_struct.line_enable = TRUE;
    exint_struct.line_mode = EXINT_LINE_INTERRUPT;
    exint_struct.line_select = EXINT_LINE_3;
    exint_struct.line_polarity = EXINT_TRIGGER_RISING_EDGE;
    exint_init(&exint_struct);

    encoder_index_callback = callback;
    encoder_index_context = context;
    nvic_irq_enable(EXINT3_IRQn, 4, 0);
    return true;
}

void encoder_index_unsubscribe()
{
    NVIC_DisableIRQ(EXINT3_IRQn);
    exint_interrupt_enable(EXINT_LINE_3, FALSE);
    exint_flag_clear(EXINT_LINE_3);
    encoder_index_callback = nullptr;
    encoder_index_context = nullptr;
}

uint8_t encoder_hall_read()
{
    /* AT32 EV 板霍尔引脚：PB4/PB5/PB3（与增量编码器共用） */
    return (gpio_input_data_bit_read(GPIOB, GPIO_PINS_4) != RESET ? 1U : 0U)
         | (gpio_input_data_bit_read(GPIOB, GPIO_PINS_5) != RESET ? 2U : 0U)
         | (gpio_input_data_bit_read(GPIOB, GPIO_PINS_3) != RESET ? 4U : 0U);
}

float encoder_analog_read(uint16_t gpio_num)
{
    return motorcontrol_platform::read_analog_relative(
        motorcontrol_platform::gpio_to_analog_channel(gpio_num));
}

void encoder_spi_configure(int mode, uint16_t cs_gpio_num)
{
    (void)mode;
    (void)cs_gpio_num;
    /* 骨架阶段：SPI2 已固定为 KTH7824 配置，阶段 E 扩展多模式 */
}

bool encoder_spi_start(
    uint16_t* tx, uint16_t* rx, SpiCallback callback, void* context)
{
    (void)tx;
    (void)rx;
    (void)callback;
    (void)context;
    return false; /* 骨架阶段：SPI 编码器轮询读取，阶段 E 实现异步 */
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
    /* AT32 EV 板 GPIO 映射（骨架阶段的基础映射，阶段 E 完善）：
       GPIO0/1/2: 未定义；GPIO9/10/11: PB4/PB5/PB3（编码器输入） */
    switch (pin) {
        case 9:  return gpio_input_data_bit_read(GPIOB, GPIO_PINS_4) != RESET;
        case 10: return gpio_input_data_bit_read(GPIOB, GPIO_PINS_5) != RESET;
        case 11: return gpio_input_data_bit_read(GPIOB, GPIO_PINS_3) != RESET;
        default: return false;
    }
}
bool gpio_write(uint16_t pin, bool state)
{
    /* AT32 EV 板可输出引脚映射（骨架阶段基础映射，阶段 E 完善） */
    switch (pin) {
        case 3:  gpio_bits_write(GPIOA, GPIO_PINS_0, state ? TRUE : FALSE); return true;
        case 4:  gpio_bits_write(GPIOB, GPIO_PINS_4, state ? TRUE : FALSE); return true;
        case 5:  gpio_bits_write(GPIOB, GPIO_PINS_5, state ? TRUE : FALSE); return true;
        case 6:  gpio_bits_write(GPIOB, GPIO_PINS_6, state ? TRUE : FALSE); return true;
        case 7:  gpio_bits_write(GPIOB, GPIO_PINS_7, state ? TRUE : FALSE); return true;
        default: return false;
    }
}

bool gpio_configure(uint16_t index, ODriveIntf::GpioMode mode)
{
    (void)index;
    /* 骨架阶段：仅支持 STATUS 输出与基础数字输入；
       复用映射在阶段 E 按 AT32 EV 板资源完善。 */
    switch (mode) {
        case ODriveIntf::GPIO_MODE_STATUS:
        case ODriveIntf::GPIO_MODE_DIGITAL:
        case ODriveIntf::GPIO_MODE_DIGITAL_PULL_UP:
        case ODriveIntf::GPIO_MODE_DIGITAL_PULL_DOWN:
            return true;
        default:
            return false; /* 未支持的复用模式在 AT32 骨架阶段视为不可用 */
    }
}
bool gpio_subscribe(uint16_t pin, bool rising, bool falling,
                    void (*callback)(void*), void* context)
{
    (void)pin; (void)rising; (void)falling; (void)callback; (void)context;
    return false; /* 阶段 E 实现 EXINT 边沿订阅 */
}

void gpio_unsubscribe(uint16_t pin)
{
    (void)pin;
}

uint16_t gpio_to_analog_channel(uint16_t pin)
{
    /* AT32 EV 板可模拟输入的引脚 → ADC 通道映射（阶段 C 完善） */
    switch (pin) {
        case 3:  return 0U;  /* PA0 → ADC_CHANNEL_0（母线电压） */
        case 4:  return 3U;  /* 预留 */
        default: return UINT16_MAX;
    }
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

/* ------------------------------------------------------------------ */
/* 硬件初始化（与 stm32g431.cpp 的 system_init/board_init 对应）      */
/* ------------------------------------------------------------------ */

/* ------------------------------------------------------------------ */
/* 硬件初始化（BSP，参照 pmsm_foc_magnetic_encoder）                   */
/* ------------------------------------------------------------------ */

namespace {

void tmr_pwm_init()
{
    gpio_init_type gpio_init_struct;
    tmr_output_config_type tmr_output_struct;
    tmr_brkdt_config_type tmr_brkdt_struct;
    tmr_brkin_config_type tmr_brkin_struct;

    /* 使能 TMR1 与 PWM 引脚时钟 */
    crm_periph_clock_enable(CRM_TMR1_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);

    /* 高边 PA8/PA9/PA10 (MUX1)，低边 PC13(MUX10)/PB8/PB9(MUX1) */
    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_mode = GPIO_MODE_MUX;
    gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_pull = GPIO_PULL_DOWN;
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;

    gpio_init_struct.gpio_pins = GPIO_PINS_8;
    gpio_init(GPIOA, &gpio_init_struct);
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE8, GPIO_MUX_1);
    gpio_init_struct.gpio_pins = GPIO_PINS_9;
    gpio_init(GPIOA, &gpio_init_struct);
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE9, GPIO_MUX_1);
    gpio_init_struct.gpio_pins = GPIO_PINS_10;
    gpio_init(GPIOA, &gpio_init_struct);
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE10, GPIO_MUX_1);

    gpio_init_struct.gpio_pins = GPIO_PINS_13;
    gpio_init(GPIOC, &gpio_init_struct);
    gpio_pin_mux_config(GPIOC, GPIO_PINS_SOURCE13, GPIO_MUX_10);

    gpio_init_struct.gpio_pins = GPIO_PINS_8;
    gpio_init(GPIOB, &gpio_init_struct);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE8, GPIO_MUX_1);
    gpio_init_struct.gpio_pins = GPIO_PINS_9;
    gpio_init(GPIOB, &gpio_init_struct);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE9, GPIO_MUX_1);

    /* CH1-3 比较值输出缓冲（更新时装载） */
    tmr_output_channel_buffer_enable(TMR1, TMR_SELECT_CHANNEL_1, TRUE);
    tmr_output_channel_buffer_enable(TMR1, TMR_SELECT_CHANNEL_2, TRUE);
    tmr_output_channel_buffer_enable(TMR1, TMR_SELECT_CHANNEL_3, TRUE);

    /* 时基：中心对齐，周期 = TIM_1_8_PERIOD_CLOCKS，重复计数 = RCR */
    tmr_repetition_counter_set(TMR1, TIM_1_8_RCR);
    tmr_base_init(TMR1, TIM_1_8_PERIOD_CLOCKS, 0);
    tmr_cnt_dir_set(TMR1, TMR_COUNT_TWO_WAY_1);
    /* 死区时钟 = TMR1_CLK / 4 = 45MHz */
    tmr_clock_source_div_set(TMR1, TMR_CLOCK_DIV4);

    tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_1, 0);
    tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_2, 0);
    tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_3, 0);

    /* CH1-3 互补 PWM 输出（高有效，低边同相） */
    tmr_output_default_para_init(&tmr_output_struct);
    tmr_output_struct.oc_mode = TMR_OUTPUT_CONTROL_PWM_MODE_A;
    tmr_output_struct.oc_output_state = TRUE;
    tmr_output_struct.oc_polarity = TMR_OUTPUT_ACTIVE_HIGH;
    tmr_output_struct.oc_idle_state = FALSE;
    tmr_output_struct.occ_output_state = TRUE;
    tmr_output_struct.occ_polarity = TMR_OUTPUT_ACTIVE_HIGH;
    tmr_output_struct.occ_idle_state = FALSE;
    tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_1, &tmr_output_struct);
    tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_2, &tmr_output_struct);
    tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_3, &tmr_output_struct);

    /* CH4：ADC 注入采样触发输出 */
    tmr_output_struct.oc_mode = TMR_OUTPUT_CONTROL_PWM_MODE_A;
    tmr_output_struct.occ_output_state = FALSE;
    tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_4, &tmr_output_struct);
    tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_4, adc_trigger_position);

    /* 死区 400ns @ 45MHz = 18 ticks，Break 来自 CMP1 */
    tmr_brkdt_default_para_init(&tmr_brkdt_struct);
    tmr_brkdt_struct.brk_enable = TRUE;
    tmr_brkdt_struct.auto_output_enable = FALSE;
    tmr_brkdt_struct.deadtime = 18;
    tmr_brkdt_struct.fcsodis_state = TRUE;
    tmr_brkdt_struct.fcsoen_state = TRUE;
    tmr_brkdt_struct.brk_polarity = TMR_BRK_INPUT_ACTIVE_LOW;
    tmr_brkdt_struct.wp_level = TMR_WP_OFF;
    tmr_brkdt_config(TMR1, &tmr_brkdt_struct);

    tmr_brk_filter_value_set(TMR1, 3);

    tmr_brkin_struct.enable = TRUE;
    tmr_brkin_struct.polarity = TMR_BRKIN_SRC_POL_LOW;
    tmr_brkin_struct.source = TMR_BRKIN_SOURCE_CMP1;
    tmr_brkin_struct.brk_sel = TMR_BRK_SELECT_1;
    tmr_brk_input_config(TMR1, &tmr_brkin_struct);

    tmr_flag_clear(TMR1, TMR_OVF_FLAG | TMR_BRK_FLAG | TMR_C4_FLAG);
    tmr_interrupt_enable(TMR1, TMR_OVF_INT, TRUE);
    tmr_interrupt_enable(TMR1, TMR_BRK_INT, TRUE);

    tmr_one_cycle_mode_enable(TMR1, FALSE);
}

void ocp_cmp_init()
{
    cmp_init_type cmp_init_struct;
    gpio_init_type gpio_init_struct;
    uint16_t dac_ocp_ref;

    /* 过流阈值：50A × RDC(2mΩ) × DC_OP_GAIN(22.277) + 0.7351V ≈ 3.04V */
    constexpr float ocp_voltage = (50.0f * 0.002f * 22.277f) + 0.7351f;
    dac_ocp_ref = static_cast<uint16_t>(ocp_voltage / 3.3f * 63.0f);
    if (dac_ocp_ref > 63U) {
        dac_ocp_ref = 63U;
    }

    /* CMP1 非反相输入引脚 PB1 配置为模拟输入 */
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);
    gpio_init_struct.gpio_pins = GPIO_PINS_1;
    gpio_init_struct.gpio_mode = GPIO_MODE_ANALOG;
    gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_pull = GPIO_PULL_NONE;
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init(GPIOB, &gpio_init_struct);

    /* DAC1 作为 CMP1 反相参考 */
    crm_periph_clock_enable(CRM_DAC_PERIPH_CLOCK, TRUE);
    dac_reference_voltage_select(DAC1_SELECT, DAC_VDDA);
    dac_1_data_set(dac_ocp_ref);
    dac_enable(DAC1_SELECT, TRUE);

    crm_periph_clock_enable(CRM_SCFG_PERIPH_CLOCK, TRUE);

    cmp_default_para_init(&cmp_init_struct);
    cmp_init_struct.cmp_non_inverting = CMP_NON_INVERTING_INP3;
    cmp_init_struct.cmp_inverting = CMP_INVERTING_INM2;
    cmp_init_struct.cmp_polarity = CMP_POL_NON_INVERTING;
    cmp_init_struct.cmp_speed = CMP_SPEED_FAST;
    cmp_init_struct.cmp_hysteresis = CMP_HYSTERESIS_NONE;
    cmp_init(CMP1_SELECTION, &cmp_init_struct);

    cmp_filter_config(CMP1_SELECTION, 5, 0, TRUE);
    cmp_enable(CMP1_SELECTION, TRUE);
}

void opa_init()
{
    gpio_init_type gpio_init_struct;

    crm_periph_clock_enable(CRM_SCFG_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);

    /* OP 输入引脚配置为模拟：OP1(PA1/PA3), OP3(PB0/PB2), OP4(PB11/PB10) */
    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_mode = GPIO_MODE_ANALOG;
    gpio_init_struct.gpio_out_type = GPIO_OUTPUT_OPEN_DRAIN;
    gpio_init_struct.gpio_pull = GPIO_PULL_NONE;

    gpio_init_struct.gpio_pins = GPIO_PINS_1;
    gpio_init(GPIOA, &gpio_init_struct);
    gpio_init_struct.gpio_pins = GPIO_PINS_3;
    gpio_init(GPIOA, &gpio_init_struct);
    gpio_init_struct.gpio_pins = GPIO_PINS_0;
    gpio_init(GPIOB, &gpio_init_struct);
    gpio_init_struct.gpio_pins = GPIO_PINS_2;
    gpio_init(GPIOB, &gpio_init_struct);
    gpio_init_struct.gpio_pins = GPIO_PINS_11;
    gpio_init(GPIOB, &gpio_init_struct);
    gpio_init_struct.gpio_pins = GPIO_PINS_10;
    gpio_init(GPIOB, &gpio_init_struct);

    /* OP 输出接到 GPIO（ADC 采样输入） */
    op_internal_output_select(OP1, OP_INTERNAL_OUTPUT_GPIO);
    op_internal_output_select(OP3, OP_INTERNAL_OUTPUT_GPIO);
    op_internal_output_select(OP4, OP_INTERNAL_OUTPUT_GPIO);

    op_set_highspeed_mode_enable(OP1, FALSE);
    op_set_highspeed_mode_enable(OP3, FALSE);
    op_set_highspeed_mode_enable(OP4, FALSE);

    op_set_mode(OP1, OP_FUNCTIONAL_MODE);
    op_set_functional_mode(OP1, OP_STANDALONE_MODE);
    op_set_input_non_inverting(OP1, OP_NON_INVERTING_INPUT_INP0);
    op_set_input_inverting(OP1, OP_INVERTING_INPUT_INM0);

    op_set_mode(OP3, OP_FUNCTIONAL_MODE);
    op_set_functional_mode(OP3, OP_STANDALONE_MODE);
    op_set_input_non_inverting(OP3, OP_NON_INVERTING_INPUT_INP0);
    op_set_input_inverting(OP3, OP_INVERTING_INPUT_INM0);

    op_set_mode(OP4, OP_FUNCTIONAL_MODE);
    op_set_functional_mode(OP4, OP_STANDALONE_MODE);
    op_set_input_non_inverting(OP4, OP_NON_INVERTING_INPUT_INP2);
    op_set_input_inverting(OP4, OP_INVERTING_INPUT_INM0);

    /* 阶段 C：在此加入 opa_calibration 偏移校准 */
    op_enable(OP1, TRUE);
    op_enable(OP3, TRUE);
    op_enable(OP4, TRUE);
}

void adc_ordinary_config()
{
    gpio_init_type gpio_init_struct;
    adc_common_config_type adc_common_struct;
    adc_base_config_type adc_base_struct;

    crm_periph_clock_enable(CRM_ADC1_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOF_PERIPH_CLOCK, TRUE);

    /* PA0(母线电压), PF10(MOS温度), PF12(电位器) 模拟输入 */
    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_mode = GPIO_MODE_ANALOG;
    gpio_init_struct.gpio_out_type = GPIO_OUTPUT_OPEN_DRAIN;
    gpio_init_struct.gpio_pull = GPIO_PULL_NONE;
    gpio_init_struct.gpio_pins = GPIO_PINS_0;
    gpio_init(GPIOA, &gpio_init_struct);
    gpio_init_struct.gpio_pins = GPIO_PINS_10;
    gpio_init(GPIOF, &gpio_init_struct);
    gpio_init_struct.gpio_pins = GPIO_PINS_12;
    gpio_init(GPIOF, &gpio_init_struct);

    adc_common_default_para_init(&adc_common_struct);
    adc_common_struct.div = ADC_HCLK_DIV_6;       /* ADC_CLK = 180/6 = 30MHz */
    adc_common_struct.combine_mode = ADC_INDEPENDENT_MODE;
    adc_common_struct.tempervintrv_state = FALSE;
    adc_common_config(&adc_common_struct);

    adc_base_default_para_init(&adc_base_struct);
    adc_base_struct.sequence_mode = TRUE;
    adc_base_struct.repeat_mode = FALSE;
    adc_base_struct.data_align = ADC_RIGHT_ALIGNMENT;
    /* 仅母线电压一个普通通道：多通道序列结束后数据寄存器只保留最后
       一个通道的结果（CH24 温度/CH26 电位器会覆盖 vbus），
       需要多路普通采样时改用 DMA。 */
    adc_base_struct.ordinary_channel_length = 1;
    adc_base_config(ADC1, &adc_base_struct);
    adc_resolution_set(ADC1, ADC_RESOLUTION_12B);

    adc_ordinary_channel_set(ADC1, ADC_CHANNEL_0, 1, ADC_SAMPLETIME_1_5);   /* 母线电压 */

    /* 普通通道软件触发（无硬件触发源） */
    adc_ordinary_conversion_trigger_set(
        ADC1, ADC_ORDINARY_TRIG_TMR1CH1, ADC_ORDINARY_TRIG_EDGE_NONE);

    if (ADC1->ctrl2_bit.adcen != TRUE) {
        adc_enable(ADC1, TRUE);
        while (adc_flag_get(ADC1, ADC_RDY_FLAG) == RESET) {
        }
        adc_calibration_init(ADC1);
        while (adc_calibration_init_status_get(ADC1)) {
        }
        adc_calibration_start(ADC1);
        while (adc_calibration_status_get(ADC1)) {
        }
    }
}

void adc_preempt_init()
{
    gpio_init_type gpio_init_struct;
    adc_common_config_type adc_common_struct;
    adc_base_config_type adc_base_struct;

    crm_periph_clock_enable(CRM_ADC1_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_ADC2_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);

    /* 相电流采样引脚：A相 PB12(ch12), B相 PA2(ch2) */
    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_mode = GPIO_MODE_ANALOG;
    gpio_init_struct.gpio_out_type = GPIO_OUTPUT_OPEN_DRAIN;
    gpio_init_struct.gpio_pull = GPIO_PULL_NONE;
    gpio_init_struct.gpio_pins = GPIO_PINS_12;
    gpio_init(GPIOB, &gpio_init_struct);
    gpio_init_struct.gpio_pins = GPIO_PINS_2;
    gpio_init(GPIOA, &gpio_init_struct);

    /* ADC1 公共配置 */
    adc_common_default_para_init(&adc_common_struct);
    adc_common_struct.div = ADC_HCLK_DIV_6;
    adc_common_struct.combine_mode = ADC_INDEPENDENT_MODE;
    adc_common_struct.tempervintrv_state = FALSE;
    adc_common_config(&adc_common_struct);

    /* ADC1：注入通道1 = A相(PB12, ch12)。保留普通通道序列（3通道，vbus/温度/电位器） */
    adc_base_default_para_init(&adc_base_struct);
    adc_base_struct.sequence_mode = TRUE;
    adc_base_struct.repeat_mode = FALSE;
    adc_base_struct.data_align = ADC_RIGHT_ALIGNMENT;
    adc_base_struct.ordinary_channel_length = 3;
    adc_base_config(ADC1, &adc_base_struct);
    adc_resolution_set(ADC1, ADC_RESOLUTION_12B);

    adc_preempt_channel_length_set(ADC1, 1);
    adc_preempt_channel_set(ADC1, ADC_CHANNEL_12, 1, ADC_SAMPLETIME_1_5);
    adc_preempt_conversion_trigger_set(
        ADC1, ADC_PREEMPT_TRIG_TMR1CH4, ADC_PREEMPT_TRIG_EDGE_RISING);

    if (ADC1->ctrl2_bit.adcen != TRUE) {
        adc_enable(ADC1, TRUE);
        while (adc_flag_get(ADC1, ADC_RDY_FLAG) == RESET) {
        }
        adc_calibration_init(ADC1);
        while (adc_calibration_init_status_get(ADC1)) {
        }
        adc_calibration_start(ADC1);
        while (adc_calibration_status_get(ADC1)) {
        }
    }

    /* ADC2：注入通道1 = B相(PA2, ch2) */
    adc_base_default_para_init(&adc_base_struct);
    adc_base_struct.sequence_mode = TRUE;
    adc_base_struct.repeat_mode = FALSE;
    adc_base_struct.data_align = ADC_RIGHT_ALIGNMENT;
    adc_base_struct.ordinary_channel_length = 0;
    adc_base_config(ADC2, &adc_base_struct);
    adc_resolution_set(ADC2, ADC_RESOLUTION_12B);

    adc_preempt_channel_length_set(ADC2, 1);
    adc_preempt_channel_set(ADC2, ADC_CHANNEL_2, 1, ADC_SAMPLETIME_1_5);
    adc_preempt_conversion_trigger_set(
        ADC2, ADC_PREEMPT_TRIG_TMR1CH4, ADC_PREEMPT_TRIG_EDGE_RISING);

    if (ADC2->ctrl2_bit.adcen != TRUE) {
        adc_enable(ADC2, TRUE);
        while (adc_flag_get(ADC2, ADC_RDY_FLAG) == RESET) {
        }
        adc_calibration_init(ADC2);
        while (adc_calibration_init_status_get(ADC2)) {
        }
        adc_calibration_start(ADC2);
        while (adc_calibration_status_get(ADC2)) {
        }
    }
}

void encoder_timer_init()
{
    gpio_init_type gpio_init_struct;

    crm_periph_clock_enable(CRM_TMR3_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);

    /* PB4/PB5 为 TMR3 编码器输入 (MUX2) */
    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_mode = GPIO_MODE_MUX;
    gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_pull = GPIO_PULL_NONE;
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init_struct.gpio_pins = GPIO_PINS_4;
    gpio_init(GPIOB, &gpio_init_struct);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE4, GPIO_MUX_2);
    gpio_init_struct.gpio_pins = GPIO_PINS_5;
    gpio_init(GPIOB, &gpio_init_struct);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE5, GPIO_MUX_2);

    /* 16 位编码器计数（0xFFFF 周期，由算法写入任意初值） */
    tmr_base_init(TMR3, 0xFFFFU, 0);
    tmr_cnt_dir_set(TMR3, TMR_COUNT_UP);
    tmr_encoder_mode_config(TMR3, TMR_ENCODER_MODE_C,
                            TMR_INPUT_RISING_EDGE, TMR_INPUT_RISING_EDGE);
    tmr_counter_enable(TMR3, TRUE);
}

void debug_uart_init()
{
    gpio_init_type gpio_init_struct;

    crm_periph_clock_enable(CRM_USART1_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);

    /* USART1 TX=PB6, RX=PB7 (MUX7) */
    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_mode = GPIO_MODE_MUX;
    gpio_init_struct.gpio_pull = GPIO_PULL_NONE;
    gpio_init_struct.gpio_pins = GPIO_PINS_6;
    gpio_init(GPIOB, &gpio_init_struct);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE6, GPIO_MUX_7);

    gpio_init_struct.gpio_out_type = GPIO_OUTPUT_OPEN_DRAIN;
    gpio_init_struct.gpio_pull = GPIO_PULL_UP;
    gpio_init_struct.gpio_pins = GPIO_PINS_7;
    gpio_init(GPIOB, &gpio_init_struct);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE7, GPIO_MUX_7);

    usart_init(USART1, 115200, USART_DATA_8BITS, USART_STOP_1_BIT);
    usart_transmitter_enable(USART1, TRUE);
    usart_receiver_enable(USART1, TRUE);
    usart_enable(USART1, TRUE);
}

void mag_encoder_spi_init()
{
    gpio_init_type gpio_init_struct;
    spi_init_type spi_init_struct;

    /* CS: PA15 输出（低有效），默认拉高 */
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_pull = GPIO_PULL_NONE;
    gpio_init_struct.gpio_mode = GPIO_MODE_OUTPUT;
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init_struct.gpio_pins = GPIO_PINS_15;
    gpio_init(GPIOA, &gpio_init_struct);
    gpio_bits_write(GPIOA, GPIO_PINS_15, TRUE);

    /* SCK/MISO/MOSI: PB13/PB14/PB15 (MUX5) */
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_SPI2_PERIPH_CLOCK, TRUE);

    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_pull = GPIO_PULL_DOWN;
    gpio_init_struct.gpio_mode = GPIO_MODE_MUX;
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init_struct.gpio_pins = GPIO_PINS_13;
    gpio_init(GPIOB, &gpio_init_struct);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE13, GPIO_MUX_5);
    gpio_init_struct.gpio_pins = GPIO_PINS_14;
    gpio_init(GPIOB, &gpio_init_struct);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE14, GPIO_MUX_5);
    gpio_init_struct.gpio_pins = GPIO_PINS_15;
    gpio_init(GPIOB, &gpio_init_struct);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE15, GPIO_MUX_5);

    /* SPI2：主机，模式3（CPOL=1, CPHA=1），16位帧，分频32（≤10MHz） */
    spi_default_para_init(&spi_init_struct);
    spi_init_struct.transmission_mode = SPI_TRANSMIT_FULL_DUPLEX;
    spi_init_struct.master_slave_mode = SPI_MODE_MASTER;
    spi_init_struct.mclk_freq_division = SPI_MCLK_DIV_32;
    spi_init_struct.first_bit_transmission = SPI_FIRST_BIT_MSB;
    spi_init_struct.frame_bit_num = SPI_FRAME_16BIT;
    spi_init_struct.clock_polarity = SPI_CLOCK_POLARITY_HIGH;
    spi_init_struct.clock_phase = SPI_CLOCK_PHASE_2EDGE;
    spi_init_struct.cs_mode_selection = SPI_CS_SOFTWARE_MODE;
    spi_init(SPI2, &spi_init_struct);
    spi_enable(SPI2, TRUE);
}

} // namespace

extern "C" {

void system_init(void)
{
    /* AT32 固件库的 SystemInit() 已由启动文件调用；
       这里切换到 180MHz PLL 并启动 DWT 周期计数器 */
    system_clock_config();
    enable_cycle_counter();

    /* TMR10 作为 1MHz 微秒时基（16 位，65ms 回绕，与 ms 组合） */
    crm_periph_clock_enable(CRM_TMR10_PERIPH_CLOCK, TRUE);
    tmr_base_init(TMR10, 0xFFFFU, (TIM_APB1_CLOCK_HZ / 1000000U) - 1U);
    tmr_counter_enable(TMR10, TRUE);
}

bool board_init(void)
{
    /* 时钟使能（各外设函数内自行使能） */
    nvic_priority_group_config(NVIC_PRIORITY_GROUP_4);

    /* 运放（电流采样前置放大） */
    opa_init();

    /* 过流比较器 CMP1 → TMR1 Break */
    ocp_cmp_init();

    /* ADC 普通通道（母线电压等） */
    adc_ordinary_config();

    /* ADC 注入通道（相电流） */
    adc_preempt_init();

    /* PWM 定时器 TMR1 */
    tmr_pwm_init();

    /* 编码器定时器 TMR3（增量接口，骨架阶段初始化） */
    encoder_timer_init();

    /* KTH7824 SPI2 */
    mag_encoder_spi_init();

    /* 调试串口 USART1（PB6 TX / PB7 RX） */
    debug_uart_init();

    /* LED */
    gpio_init_type gpio_init_struct;
    crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);
    gpio_default_para_init(&gpio_init_struct);
    gpio_init_struct.gpio_mode = GPIO_MODE_OUTPUT;
    gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_pull = GPIO_PULL_NONE;
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init_struct.gpio_pins = GPIO_PINS_14 | GPIO_PINS_15;
    gpio_init(GPIOC, &gpio_init_struct);
    set_status_led(false);

    /* 中断优先级：
       0  Break（最高）
       1  ADC 注入完成
       2  PWM 周期（采样）
       5  控制环（软件触发；osSignalSet 通知轴线程，
          必须 ≥ configMAX_SYSCALL_INTERRUPT_PRIORITY=5 才能调用 FromISR API）
       15 SysTick（FreeRTOS） */
    nvic_irq_enable(TMR1_BRK_TMR9_IRQn, 0, 0);
    nvic_irq_enable(ADC1_2_IRQn, 1, 0);
    nvic_irq_enable(TMR1_OVF_TMR10_IRQn, 2, 0);
    nvic_irq_enable(TMR1_CH_IRQn, 5, 0);

    if (!clear_hardware_fault()) {
        return false;
    }

    poll_regular_channels();

    return true;
}

void start_timers(void)
{
    CRITICAL_SECTION() {
        /* 注入采样由 TMR1 CH4 边沿触发（在 adc_preempt_init 中已配置触发源） */
        tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_4,
                              adc_trigger_position);

        adc_flag_clear(ADC1, ADC_PCCE_FLAG | ADC_PCCS_FLAG | ADC_OCCE_FLAG);
        adc_flag_clear(ADC2, ADC_PCCE_FLAG | ADC_PCCS_FLAG | ADC_OCCE_FLAG);

        tmr_flag_clear(TMR1, TMR_OVF_FLAG);
        tmr_interrupt_enable(TMR1, TMR_OVF_INT, TRUE);

        /* 启动计数，TMR1 CH4 开始触发 ADC 注入采样 */
        tmr_counter_enable(TMR1, TRUE);
    }
}

void start_adc_pwm(void)
{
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

/* ------------------------------------------------------------------ */
/* 中断服务程序                                                        */
/* ------------------------------------------------------------------ */

void TMR1_BRK_TMR9_IRQHandler(void)
{
    if (tmr_flag_get(TMR1, TMR_BRK_FLAG) != RESET) {
        tmr_flag_clear(TMR1, TMR_BRK_FLAG);
        /* 硬件过流：关闭 PWM，记录故障（阶段 D 接通 ODrive 错误通道） */
        motors[0].disarm_with_error(Motor::ERROR_DRV_FAULT);
        odrive_board_adc_debug.config_mismatch_flags |= 0x80000000U;
    }
}

void ADC1_2_IRQHandler(void)
{
    /* 注入转换完成：电流数据在 TMR1 更新 ISR 中读取，这里仅清标志 */
    adc_flag_clear(ADC1, ADC_PCCE_FLAG | ADC_PCCS_FLAG);
    adc_flag_clear(ADC2, ADC_PCCE_FLAG | ADC_PCCS_FLAG);
    odrive_board_adc_debug.injected_count++;
}

void EXINT3_IRQHandler(void)
{
    /* 编码器 Index（PB3）边沿回调 */
    if (exint_flag_get(EXINT_LINE_3) != RESET) {
        exint_flag_clear(EXINT_LINE_3);
        if (encoder_index_callback) {
            encoder_index_callback(encoder_index_context);
        }
    }
}

void TMR1_OVF_TMR10_IRQHandler(void)
{
    if (tmr_flag_get(TMR1, TMR_OVF_FLAG) == RESET) {
        return;
    }

    tmr_flag_clear(TMR1, TMR_OVF_FLAG);
    odrive_board_adc_debug.timer_update_count++;

    const bool counting_down = (tmr_cnt_dir_get(TMR1) != 0U);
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
#if ODRIVE_AT32_REAL_CURRENT_ON_COUNTING_DOWN
        counting_down;
#else
        !counting_down;
#endif

    if (real_current_sample_half_cycle) {
        TaskTimer::enabled = odrv.task_timers_armed_;
        odrv.sampling_cb();
        /* 软件触发控制环 ISR（TMR1_CH_IRQn，优先级低于采样 ISR） */
        NVIC->STIR = static_cast<uint32_t>(TMR1_CH_IRQn) & 0x1FFUL;
    } else {
        tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_1,
                              TIM_1_8_PERIOD_CLOCKS / 2U);
        tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_2,
                              TIM_1_8_PERIOD_CLOCKS / 2U);
        tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_3,
                              TIM_1_8_PERIOD_CLOCKS / 2U);
        odrive_board_adc_debug.pwm_ccr[0] = TIM_1_8_PERIOD_CLOCKS / 2U;
        odrive_board_adc_debug.pwm_ccr[1] = TIM_1_8_PERIOD_CLOCKS / 2U;
        odrive_board_adc_debug.pwm_ccr[2] = TIM_1_8_PERIOD_CLOCKS / 2U;
        odrive_board_adc_debug.pwm_fallback_count++;
    }
}

/* 控制环 ISR：由 TMR1 溢出 ISR 软件触发，负责电流环与电机控制 */
void TMR1_CH_IRQHandler(void)
{
    const uint32_t timestamp = timestamp_;
    std::optional<Iph_ABC_t> current0;
    std::optional<Iph_ABC_t> current1;

    odrive_board_adc_debug.control_loop_count++;

    if (!fetch_and_reset_adcs(&current0)) {
        motors[0].disarm_with_error(Motor::ERROR_BAD_TIMING);
        odrive_board_adc_debug.adc_bad_timing_count++;
    }

#if !ODRIVE_AT32_USE_SECOND_ADC_SAMPLE_FOR_CURRENT
    if (!motorcontrol_platform::pwm_enabled()) {
        current0 = Iph_ABC_t{0.0f, 0.0f, 0.0f};
    }

    odrv.do_fast_checks();
    motors[0].current_meas_cb(timestamp, current0, odrv.vbus_voltage_);
    odrv.control_loop_cb(timestamp);
#endif

    /* 等待下一轮注入转换完成，用于直流偏置校准。
       带 1ms 超时：若第二次触发未到（时序错误），计数并继续，
       避免固件在采样时序不对时永久挂死（无串口输出）。 */
    MEASURE_TIME(odrv.task_times_.dc_calib_wait) {
        /* TMR10 为 16 位计数器（1MHz，65.5ms 回绕）。经过时间必须用
           uint16_t 强制回绕计算（uint16-uint16 会被整型提升为有符号
           int，回绕变负数后与 1000U 比较会误判超时）。 */
        const uint16_t wait_start = static_cast<uint16_t>(TMR10->cval);
        uint16_t elapsed_ticks = 0U;
        do {
            elapsed_ticks = static_cast<uint16_t>(
                static_cast<uint16_t>(TMR10->cval) - wait_start);
        } while ((adc_flag_get(ADC2, ADC_PCCE_FLAG) == RESET) &&
                 (elapsed_ticks < 1000U));
        if (adc_flag_get(ADC2, ADC_PCCE_FLAG) == RESET) {
            odrive_board_adc_debug.adc_trigger_missed_count++;
            /* 记录失败现场：实际等待时间与 ADC/TMR 状态 */
            odrive_board_adc_debug.adc_miss_elapsed_ticks = elapsed_ticks;
            odrive_board_adc_debug.adc_miss_adc2_sts = ADC2->sts;
            odrive_board_adc_debug.adc_miss_adc1_sts = ADC1->sts;
            odrive_board_adc_debug.adc_miss_tmr1_sts = TMR1->ists;
            odrive_board_adc_debug.adc_miss_pcce_adc1 =
                (adc_flag_get(ADC1, ADC_PCCE_FLAG) != RESET) ? 1U : 0U;
            odrive_board_adc_debug.adc_miss_pcce_adc2 =
                (adc_flag_get(ADC2, ADC_PCCE_FLAG) != RESET) ? 1U : 0U;
        }
    }

    if (!fetch_and_reset_adcs(&current1)) {
        motors[0].disarm_with_error(Motor::ERROR_BAD_TIMING);
        odrive_board_adc_debug.adc_bad_timing_count++;
    }

#if ODRIVE_AT32_USE_SECOND_ADC_SAMPLE_FOR_CURRENT
    if (!motorcontrol_platform::pwm_enabled()) {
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

    /* 控制环截止期检查：仅在"真正落后"（执行期间超过一个采样周期，
       即 ≥2 个 OVF 经过）时报 ERROR_CONTROL_DEADLINE_MISSED。
       执行较快（0 或 1 个 OVF 经过）属正常，不再误报。 */
    if ((timestamp_ - timestamp) > kCurrentSampleTicks) {
        motors[0].disarm_with_error(Motor::ERROR_CONTROL_DEADLINE_MISSED);
    }

    odrv.task_timers_armed_ = odrv.task_timers_armed_ && !TaskTimer::enabled;
    TaskTimer::enabled = false;
}

void at32_debug_printf(const char* format, ...)
{
    char buffer[128];
    va_list args;
    va_start(args, format);
    (void)vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    for (const char* p = buffer; *p != '\0'; ++p) {
        while (usart_flag_get(USART1, USART_TDBE_FLAG) == RESET) {
        }
        usart_data_transmit(USART1, static_cast<uint16_t>(*p));
    }
}

} // extern "C"
