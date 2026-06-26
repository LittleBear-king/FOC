#include <board.h>

#include <algorithm>
#include <cmath>
#include <stdint.h>

#include <adc.h>
#include <cmsis_os.h>
#include <tim.h>
#include <utils.hpp>

#include "odrive_main.h"

const float adc_full_scale = static_cast<float>(1UL << 12UL);
const float adc_ref_voltage = 3.3f;
const uint32_t stack_size_analog_thread = 1024;

float vbus_voltage = 12.0f;
float ibus_ = 0.0f;
bool brake_resistor_armed = false;
bool brake_resistor_saturated = false;
float brake_resistor_current = 0.0f;
uint16_t adc_measurements_[ADC_CHANNEL_COUNT] = {};
osThreadId analog_thread = 0;

void safety_critical_arm_brake_resistor()
{
    CRITICAL_SECTION() {
        for (auto& axis : axes) {
            axis.motor_.I_bus_ = 0.0f;
        }
        brake_resistor_armed = true;
    }
}

void safety_critical_disarm_brake_resistor()
{
    const bool was_armed = brake_resistor_armed;

    CRITICAL_SECTION() {
        brake_resistor_armed = false;
    }

    if (was_armed) {
        for (auto& axis : axes) {
            axis.motor_.disarm();
        }
    }
}

void safety_critical_apply_brake_resistor_timings(uint32_t low_off, uint32_t high_on)
{
    (void)low_off;
    (void)high_on;
}

void start_adc_pwm()
{
    for (auto& axis : axes) {
        axis.motor_.disarm();
    }

    for (Motor& motor : motors) {
        const uint32_t half_period = TIM_1_8_PERIOD_CLOCKS / 2U;
        motor.timer_->Instance->CCR1 = half_period;
        motor.timer_->Instance->CCR2 = half_period;
        motor.timer_->Instance->CCR3 = half_period;

        (void)HAL_TIM_PWM_Start(motor.timer_, TIM_CHANNEL_1);
        (void)HAL_TIM_PWM_Start(motor.timer_, TIM_CHANNEL_2);
        (void)HAL_TIM_PWM_Start(motor.timer_, TIM_CHANNEL_3);
        (void)HAL_TIMEx_PWMN_Start(motor.timer_, TIM_CHANNEL_1);
        (void)HAL_TIMEx_PWMN_Start(motor.timer_, TIM_CHANNEL_2);
        (void)HAL_TIMEx_PWMN_Start(motor.timer_, TIM_CHANNEL_3);
    }

    osDelay(2);
    start_timers();

    if (odrv.config_.enable_brake_resistor) {
        safety_critical_arm_brake_resistor();
    }
}

void start_general_purpose_adc()
{
    for (uint16_t& measurement : adc_measurements_) {
        measurement = 0;
    }
}

uint16_t channel_from_gpio(Stm32Gpio gpio)
{
    if (gpio.port_ == GPIOA) {
        if (gpio.pin_mask_ == GPIO_PIN_0) {
            return 1;
        }
        if ((gpio.pin_mask_ == GPIO_PIN_2) || (gpio.pin_mask_ == GPIO_PIN_6)) {
            return 3;
        }
    } else if (gpio.port_ == GPIOB) {
        if (gpio.pin_mask_ == GPIO_PIN_1) {
            return 12;
        }
        if (gpio.pin_mask_ == GPIO_PIN_12) {
            return 11;
        }
    }

    return UINT16_MAX;
}

float get_adc_relative_voltage_ch(uint16_t channel)
{
    if (channel < ADC_CHANNEL_COUNT) {
        return static_cast<float>(adc_measurements_[channel]) / adc_full_scale;
    }

    return -1.0f;
}

float get_adc_relative_voltage(Stm32Gpio gpio)
{
    return get_adc_relative_voltage_ch(channel_from_gpio(gpio));
}

float get_adc_voltage(Stm32Gpio gpio)
{
    return get_adc_relative_voltage(gpio) * adc_ref_voltage;
}

extern "C" void vbus_sense_adc_cb(uint32_t adc_value)
{
    vbus_voltage = 12.0f; // static_cast<float>(adc_value) * adc_ref_voltage * VBUS_S_DIVIDER_RATIO / adc_full_scale;
    // vbus_voltage = static_cast<float>(adc_value) * adc_ref_voltage *
    //                VBUS_S_DIVIDER_RATIO / adc_full_scale;
}

void update_brake_current()
{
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

        brake_current = std::max(-ibus_sum - odrv.config_.max_regen_current, 0.0f);
    }

    brake_resistor_current = brake_current;
    ibus_ += odrv.ibus_report_filter_k_ * (ibus_sum - ibus_);

    if (ibus_sum > odrv.config_.dc_max_positive_current) {
        odrv.disarm_with_error(ODrive::ERROR_DC_BUS_OVER_CURRENT);
        return;
    }
    if (ibus_sum < odrv.config_.dc_max_negative_current) {
        odrv.disarm_with_error(ODrive::ERROR_DC_BUS_OVER_REGEN_CURRENT);
    }
}

/**
 * @brief 将指定 GPIO 的模拟电压线性映射到目标端点。
 *
 * 映射公式：value = min + (V_adc / V_ref) × (max - min)
 *
 * @param map  PWMMapping_t 结构，包含目标端点引用 + [min, max] 范围
 * @param gpio ODrive 逻辑 GPIO 编号（0-16），对应具体的 ADC 通道
 */
static void update_analog_endpoint(const PWMMapping_t* map, int gpio)
{
    // 软件触发 ADC 转换，读取该 GPIO 的当前电压 [0V, 3.3V]
    const float fraction = get_adc_voltage(get_gpio(gpio)) / adc_ref_voltage;  // 归一化到 [0, 1]
    const float value = map->min + (fraction * (map->max - map->min));          // 线性映射到 [min, max]
    fibre::set_endpoint_from_float(map->endpoint, value);                       // 写入目标变量
}

/**
 * @brief 模拟输入轮询线程 —— 每 10ms 扫描一次模拟输入引脚。
 *
 * ## 角色
 *
 *   这是一个低优先级的 FreeRTOS 后台线程，负责将模拟输入引脚的 ADC 电压
 *   "绑定"到 Fibre 端点（endpoint）。端点可以指向任意系统变量，从而实现
 *   "模拟电压 → 任意参数"的动态映射 —— 例如用电位器控制 KP、KI、速度设定值等。
 *
 * ## 工作流程
 *
 *   for each GPIO pin (0 .. GPIO_COUNT-1):
 *     |
 *     ├── 读取 odrv.config_.analog_mappings[i]
 *     |     这是一个 PWMMapping_t 结构:
 *     |       endpoint  — 目标变量的端点引用 (endpoint_ref_t)
 *     |       min       — 模拟值 0V 时映射到的目标值
 *     |       max       — 模拟值 3.3V 时映射到的目标值
 *     |
 *     ├── 检查 endpoint 是否有效
 *     |     is_endpoint_ref_valid() — 端点被用户配置了才处理
 *     |
 *     └── 有效 → update_analog_endpoint()
 *           1. get_adc_voltage(gpio)  — 软件触发 ADC 读取引脚电压 [0V, 3.3V]
 *           2. fraction = voltage / 3.3V     — 归一化到 [0, 1]
 *           3. value = min + fraction × (max - min)  — 线性映射到 [min, max]
 *           4. set_endpoint_from_float()     — 把值写入目标端点
 *
 *   osDelay(10) — 100Hz 扫描频率
 *
 * ## 为什么单独一个线程
 *
 *   模拟输入轮询不是硬实时的 —— 电位器、温度探头、模拟面板信号的变化速度
 *   远低于 PWM 频率。放在独立的低优先级线程里，不会干扰控制环 ISR 的时序。
 *
 * ## 与 PWM 映射的区别
 *
 *   config_.pwm_mappings[4]    — RC PWM 脉冲输入映射（步进/方向、力矩设定等）
 *   config_.analog_mappings[17] — 模拟电压输入映射（0-3.3V → 任意参数）
 *
 *   两者结构同为 PWMMapping_t，但更新方式不同:
 *     PWM 映射 → pwm_input.cpp 的硬件捕获中断回调
 *     模拟映射 → 本线程 100Hz 软件轮询
 *
 * ## 当前局限
 *
 *   - get_adc_voltage() 直接软件启动 ADC 规则转换，阻塞等待完成。
 *     逐个 GPIO 顺序采样意味着扫描 17 个引脚需要 ~17×ADC_conv_time。
 *   - 100Hz 扫描率对于慢速传感器（温度）足够，但对于需要 kHz 级的信号不够。
 *   - endpoint_ref_t 的有效性依赖 Fibre 协议的端点注册表，
 *     如果通信栈未完全恢复，映射可能无法正常工作。
 */
static void analog_polling_thread(const void*)
{
    for (;;) {
        // 遍历所有 GPIO —— 每个引脚都可能是模拟输入
        for (int i = 0; i < GPIO_COUNT; ++i) {
            // 取该 GPIO 的模拟映射配置
            PWMMapping_t* map = &odrv.config_.analog_mappings[i];

            // 仅当用户配置了该引脚的目标端点时才采样
            // 未被配置的引脚 → is_endpoint_ref_valid() 返回 false → 跳过
            if (fibre::is_endpoint_ref_valid(map->endpoint)) {
                update_analog_endpoint(map, i);
            }
        }

        // 100Hz 扫描频率 = 每 10ms 一轮
        // 对于手动电位器旋钮（带宽<5Hz）来说绰绰有余
        osDelay(10);
    }
}

void start_analog_thread()
{
    osThreadDef(analog_thread_def,
                analog_polling_thread,
                osPriorityLow,
                0,
                stack_size_analog_thread / sizeof(StackType_t));
    analog_thread = osThreadCreate(osThread(analog_thread_def), nullptr);
}
