
#include "motor.hpp"
#include "axis.hpp"
#include "low_level.h"
#include "odrive_main.h"

#include <algorithm>

static constexpr auto CURRENT_ADC_LOWER_BOUND =        (uint32_t)((float)(1 << 12) * CURRENT_SENSE_MIN_VOLT / 3.3f);
static constexpr auto CURRENT_ADC_UPPER_BOUND =        (uint32_t)((float)(1 << 12) * CURRENT_SENSE_MAX_VOLT / 3.3f);

/**
 * @brief 相电阻测量控制律 —— 在 α 轴方向注入可控电压/电流来测量 R = Vα / Iα。
 *
 * ## 测量原理
 *
 *   只使用 α 轴（β 轴刻意保持为 0），相当于在电机的 A 相和 BC 中点之间
 *   施加一个直流电压。电流通过积分控制从 0 逐步增加到目标值，稳态后:
 *
 *       R = Vα_steady / Iα_steady = test_voltage_ / target_current_
 *
 *   这种方法避免了使用欧姆表（需要额外的硬件），也避免了施加阶跃电压
 *   （电流会过冲并可能触发过流保护）。积分增益控制让电压柔性地上升。
 *
 * ## 控制律行为
 *
 *   on_measurement() — 每个控制周期被 ISR 调用：
 *     1. 读取反馈 Iα（actual_current_ = Ialpha_beta.first）
 *     2. 积分式电压调整:
 *          test_voltage_ += kI × dt × (target_current_ - actual_current_)
 *        其中 kI = 1.0 (V/s)/A，dt = current_meas_period ≈ 300µs
 *        这意味着每 ms 电压修正约 0.3V，收敛过程平缓
 *     3. 低通滤波 Iβ（监测三相平衡性用）:
 *          I_beta_ += kIBetaFilt × dt × (Ibeta_measured - I_beta_)
 *        其中 kIBetaFilt = 80 rad/s，截止频率 ≈ 12.7 Hz
 *     4. 电压钳位：|test_voltage_| > max_voltage 则返回 NaN → 超范围错误
 *     5. 转换成调制比: mod = Vα / (2/3 × Vbus)
 *
 *   get_alpha_beta_output() — 每个控制周期被 ISR 调用：
 *     输出 (mod_α, 0) —— 只在 α 轴做功，β 轴为 0
 *
 * ## 使用的成员变量
 *
 *    配置：target_current_ / max_voltage_
 *    状态：test_voltage_ / actual_current_ / I_beta_ / test_mod_
 *    输出：get_resistance()  = test_voltage_ / target_current_
 *          get_Ibeta()       = I_beta_ (低通滤波后的 β 轴残余电流)
 *
 * TODO: 这个控制律本质上就是 FieldOrientedController 设置 α 轴电流环，
 *       也许应该用现有 FOC 电流环来实现，而不是手写一个积分器。
 */
struct ResistanceMeasurementControlLaw : AlphaBetaFrameController {
    void reset() final {
        test_voltage_ = 0.0f;
        test_mod_ = std::nullopt;  // 初始不输出，要求先有测量
    }

    /**
     * @brief 每拍被 ISR 调用 —— 积分式调节 α 轴电压使电流收敛到目标。
     *
     * 核心公式:
     *   test_voltage_ += kI * dt * (target_current - actual_current)
     *
     * 这是一种纯积分控制（增益 = kI = 1.0 V/s/A），无比例项。
     * 目的不是快速响应，而是平稳收敛到稳态，避免电压突变触发过流。
     */
    ODriveIntf::MotorIntf::Error on_measurement(
            std::optional<float> vbus_voltage,
            std::optional<float2D> Ialpha_beta,
            uint32_t input_timestamp) final {

        if (Ialpha_beta.has_value()) {
            // 读取 α 轴电流反馈（Clarke 变换后的分量）
            actual_current_ = Ialpha_beta->first;

            // 积分式电压调节：V += kI * dt * (I_target - I_actual)
            // current_meas_period ≈ 300µs，所以每拍电压修正约 0.0003V —— 非常缓慢的收敛
            test_voltage_ += (kI * current_meas_period) * (target_current_ - actual_current_);

            // 低通滤波 β 轴电流 —— 用于后续相不平衡检测
            // Iβ 不应该大，如果大了说明三相不对称（某相断路/接触不良）
            I_beta_ += (kIBetaFilt * current_meas_period) * (Ialpha_beta->second - I_beta_);
        } else {
            // 电流测量无效（DC 校准未完成时）→ 清零所有状态
            actual_current_ = 0.0f;
            test_voltage_ = 0.0f;
        }

        // 电压钳位：如果积分器输出的电压超过最大允许值 → 返回错误
        // 防止高阻电机或接线不良时电压无限增长
        if (std::abs(test_voltage_) > max_voltage_) {
            test_voltage_ = NAN;  // 强制 get_resistance() 返回 NaN → 触发超范围错误
            return Motor::ERROR_PHASE_RESISTANCE_OUT_OF_RANGE;
        } else if (!vbus_voltage.has_value()) {
            // 母线电压未知则无法将电压转换为调制比
            return Motor::ERROR_UNKNOWN_VBUS_VOLTAGE;
        } else {
            // 将 α 轴电压转换为调制比 [0, 1]
            // mod = Vα / (2/3 × Vbus) —— 这是 FOC 中电压向调制比的转换公式
            float vfactor = 1.0f / ((2.0f / 3.0f) * *vbus_voltage);
            test_mod_ = test_voltage_ * vfactor;
            return Motor::ERROR_NONE;
        }
    }

    /**
     * @brief 每拍被 ISR 调用 —— 输出调制比给 SVPWM。
     *
     * 只在 α 轴注入电压，β 轴保持为 0:
     *   mod_alpha = test_mod_  (等效于在定子 α 方向施加直流电压)
     *   mod_beta  = 0          (不在 β 轴做功)
     */
    ODriveIntf::MotorIntf::Error get_alpha_beta_output(
            uint32_t output_timestamp,
            std::optional<float2D>* mod_alpha_beta,
            std::optional<float>* ibus) final {
        if (!test_mod_.has_value()) {
            // on_measurement 还没产生有效输出 → 告知上层"控制器初始化中"
            return Motor::ERROR_CONTROLLER_INITIALIZING;
        } else {
            *mod_alpha_beta = {*test_mod_, 0.0f};         // 纯 α 轴注入
            *ibus = *test_mod_ * actual_current_;          // 估算母线电流 = mod × Iα
            return Motor::ERROR_NONE;
        }
    }

    /**
     * @brief 返回测量的相电阻 —— 仅在收敛后有效
     *
     * R = Vα_steady / Iα_steady
     *   如果 test_voltage_ 为 NaN（超范围）或未收敛，结果是 NaN
     */
    float get_resistance() {
        return test_voltage_ / target_current_;
    }

    /**
     * @brief 返回低通滤波后的 Iβ —— 用于三相平衡性诊断
     *
     * 正常情况下 Iβ ≈ 0（因为只注入了 α 轴电压）。
     * |Iβ| > 20% × target_current → 判定为相不平衡
     */
    float get_Ibeta() {
        return I_beta_;
    }

    // ── 控制参数 ──────────────────────────────────────────────────────────
    const float kI        = 1.0f;       // 积分器增益 [(V/s)/A] — 每(A*秒)误差产生1V修正
    const float kIBetaFilt = 80.0f;     // Iβ 低通滤波器截止频率 [rad/s] ≈ 12.7 Hz
    float max_voltage_    = 0.0f;       // 最大允许注入电压 [V]（由调用者设置）
    float target_current_ = 0.0f;       // 目标测量电流 [A]（由调用者设置）

    // ── 运行时状态 ────────────────────────────────────────────────────────
    float actual_current_ = 0.0f;       // 当前的 Iα 反馈 [A]
    float test_voltage_   = 0.0f;       // 积分器输出的 α 轴电压 [V]
    float I_beta_         = 0.0f;       // 低通滤波后的 Iβ [A] —— 用于不平衡检测
    std::optional<float> test_mod_ = NAN;  // 当前调制比（无效时为空）
};

/**
 * @brief 相电感测量控制律 —— 注入正负交替的方波电压，通过 di/dt 计算 L = V / (ΔI/Δt)。
 *
 * ## 测量原理
 *
 *     电感的伏安关系: V = L × (di/dt)
 *     重排后:          L = V / (di/dt) = V × dt / dI
 *
 *   控制律在 α 轴方向注入正负交替的方波电压:
 *     - 每个控制周期 get_output() 将 test_voltage_ 反相
 *     - 电压从 +V 跳到 -V，再从 -V 跳到 +V，... 每个循环一次
 *     - on_measurement() 累积电流变化量 deltaI_
 *       deltaI_ Σ = -sign(V) × ΔIα（电压跳变方向的电流变化总和）
 *     - 测量结束后 get_inductance() = V × dt / deltaI_
 *
 * ## 为什么是方波而不是正弦波
 *
 *   方波方法只需要 ±V 两个电平，实现简单。频率由控制周期自然决定
 *   （~1.67 kHz = 3.3kHz 控制频率 / 2）。对于典型电机电感（几十到几百 µH），
 *   这个频率下的电流纹波足够大、可测量。
 *
 * ## 与电阻测量控制律的关键区别
 *
 *    电阻测量: 积分式电流控制 → 稳态 DC 测量 → R = V/I
 *    电感测量: 方波电压激励  → 瞬态 AC 测量  → L = V/(di/dt)
 *
 * ## 使用的成员变量
 *
 *    配置: test_voltage_ (方波幅值 [V])
 *    状态: attached_ / start_timestamp_ / last_Ialpha_ / deltaI_
 *    输出: get_inductance() = |V| × dt / deltaI_  [H]
 *
 * TODO: 这个方法的精度依赖于"测量的电流变化恰好对应了电压跳变引起的电流变化"
 *        这一假设。如果控制频率与电机 RL 时间常数不匹配，会有较大的系统误差。
 *        更严谨的做法应该考虑离散化修正。
 */
struct InductanceMeasurementControlLaw : AlphaBetaFrameController {
    void reset() final {
        attached_ = false;  // 重置附着状态，下次 on_measurement 重新对齐时间戳
    }

    /**
     * @brief 累积电压跳变带来的电流变化量 deltaI_。
     *
     * 核心思想: 每次电压从 +V 跳到 -V（或反之），测量由此产生的电流变化。
     *
     * deltaI_ += -sign(V) × (I_current - I_previous)
     *
     * 当电压从 +V 跳到 -V (sign = -1):
     *   电流应该从正到负下降 → -(-1) × (I_new - I_old) = +(I_old - I_new) > 0
     *   这个正的 deltaI 累积起来
     *
     * 当电压从 -V 跳到 +V (sign = +1):
     *   电流应该从负到正上升 → -(1) × (I_new - I_old) = -(I_new - I_old) < 0
     *   但因为 deltaI_ 符号设计，最终 get_inductance 用绝对值
     *
     * 第一次调用时 (attached_ == false):
     *   记录 start_timestamp_ 作为测量起点
     *   用于最终计算总测量时长 dt
     */
    ODriveIntf::MotorIntf::Error on_measurement(
            std::optional<float> vbus_voltage,
            std::optional<float2D> Ialpha_beta,
            uint32_t input_timestamp) final
    {
        if (!Ialpha_beta.has_value()) {
            return {Motor::ERROR_UNKNOWN_CURRENT_MEASUREMENT};
        }

        float Ialpha = Ialpha_beta->first;  // 只关心 α 轴（注入方向）

        if (attached_) {
            // 电压的符号（+1 或 -1）—— 这一拍施加的电压方向
            float sign = test_voltage_ >= 0.0f ? 1.0f : -1.0f;
            // 累积电流变化量:
            //   -sign * ΔI 使得无论电压从 +→- 还是 -→+，
            //   deltaI_ 都是正向累积（电压跳变导致的电流变化幅度）
            deltaI_ += -sign * (Ialpha - last_Ialpha_);
        } else {
            // 第一次测量：初始化时间戳，而不累积 deltaI_
            // （因为此时还没有上一次电流值，无变化量可算）
            start_timestamp_ = input_timestamp;
            attached_ = true;
        }

        // 保存当前值供下一次比较
        last_Ialpha_ = Ialpha;
        last_input_timestamp_ = input_timestamp;

        return Motor::ERROR_NONE;
    }

    /**
     * @brief 输出正负交替的 α 轴方波电压。
     *
     * test_voltage_ *= -1.0f：每拍反转电压极性
     * → 产生方波: +V, -V, +V, -V, ...
     * → 频率 = 控制频率/2 ≈ 1.67 kHz
     */
    ODriveIntf::MotorIntf::Error get_alpha_beta_output(
            uint32_t output_timestamp, std::optional<float2D>* mod_alpha_beta,
            std::optional<float>* ibus) final
    {
        // 每拍反转极性 → 方波激励
        test_voltage_ *= -1.0f;

        // 转换为调制比（同上，纯 α 轴注入，β 轴为 0）
        float vfactor = 1.0f / ((2.0f / 3.0f) * vbus_voltage);  // 注意: 这里用全局 vbus_voltage 而非参数
        *mod_alpha_beta = {test_voltage_ * vfactor, 0.0f};

        // 电感测量期间不关心母线电流估算
        *ibus = 0.0f;
        return Motor::ERROR_NONE;
    }

    /**
     * @brief 返回测量到的相电感 [H]。
     *
     * L = |V| / (ΔI / Δt) = |test_voltage_| × dt / deltaI_
     *
     * 其中:
     *   dt      = last_input_timestamp - start_timestamp  → 总测量时间 [s]
     *   deltaI_ = Σ(-sign × ΔIα)                          → 累积电流变化 [A]
     *   V       = |test_voltage_|                          → 方波幅值 [V]
     *
     * 注意: 这是在 1.25 秒的测量周期内所有电流变化的累积值。
     *       如果测试电压太小（相对电感太大），deltaI_ 可能非常小，
     *       导致电感值超范围（应该 > 2µH 且 < 4000µH）。
     *
     *       在 216MHz 时钟下，timestamp 差值约 19 秒后溢出。
     *       但测量只需 1.25 秒，所以不是问题。
     */
    float get_inductance() {
        // 理论上应该考虑离散时间步长修正。
        // 但实际上 FOC 电流环的离散化会抵消同样的误差，所以简化公式可用。
        float dt = (float)(last_input_timestamp_ - start_timestamp_) / (float)TIM_1_8_CLOCK_HZ;
        return std::abs(test_voltage_) / (deltaI_ / dt);
    }

    // ── 配置参数 ──────────────────────────────────────────────────────────
    float test_voltage_ = 0.0f;          // 方波电压幅值 [V]

    // ── 运行时标志 ────────────────────────────────────────────────────────
    bool attached_ = false;              // 是否已完成第一次测量（初始化时间戳）
    float sign_ = 0;                     // 未使用（保留字段）

    // ── 测量输出 ──────────────────────────────────────────────────────────
    uint32_t start_timestamp_ = 0;       // 开始测量的 HCLK 时间戳
    float last_Ialpha_ = NAN;           // 上一拍的 Iα [A]
    uint32_t last_input_timestamp_ = 0;  // 最后一拍的 HCLK 时间
    float deltaI_ = 0.0f;               // 累积电流变化量 [A] —— 整个测量周期的 Σ(±ΔI)
};


Motor::Motor(TIM_HandleTypeDef* timer,
             uint8_t current_sensor_mask,
             float shunt_conductance,
             TGateDriver& gate_driver,
             TOpAmp& opamp,
             OnboardThermistorCurrentLimiter& fet_thermistor,
             OffboardThermistorCurrentLimiter& motor_thermistor) :
        timer_(timer),
        current_sensor_mask_(current_sensor_mask),
        shunt_conductance_(shunt_conductance),
        gate_driver_(gate_driver),
        opamp_(opamp),
        fet_thermistor_(fet_thermistor),
        motor_thermistor_(motor_thermistor) {
    apply_config();
    fet_thermistor_.motor_ = this;
    motor_thermistor_.motor_ = this;
}

/**
 * @brief Arms the PWM outputs that belong to this motor.
 *
 * Note that this does not activate the PWM outputs immediately, it just sets
 * a flag so they will be enabled later.
 * 
 * The sequence goes like this:
 *  - Motor::arm() sets the is_armed_ flag.
 *  - On the next timer update event Motor::timer_update_cb() gets called in an
 *    interrupt context
 *  - Motor::timer_update_cb() runs specified control law to determine PWM values
 *  - Motor::timer_update_cb() calls Motor::apply_pwm_timings()
 *  - Motor::apply_pwm_timings() sets the output compare registers and the AOE
 *    (automatic output enable) bit.
 *  - On the next update event the timer latches the configured values into the
 *    active shadow register and enables the outputs at the same time.
 * 
 * The sequence can be aborted at any time by calling Motor::disarm().
 *
 * @param control_law: An control law that is called at the frequency of current
 *        measurements. The function must return as quickly as possible
 *        such that the resulting PWM timings are available before the next
 *        timer update event.
 * @returns: True on success, false otherwise
 */
bool Motor::arm(PhaseControlLaw<3>* control_law) {
    axis_->mechanical_brake_.release();

    CRITICAL_SECTION() {
        control_law_ = control_law;

        // Reset controller states, integrators, setpoints, etc.
        axis_->controller_.reset();
        axis_->acim_estimator_.rotor_flux_ = 0.0f;
        if (control_law_) {
            control_law_->reset();
        }

        if (!odrv.config_.enable_brake_resistor || brake_resistor_armed) {
            armed_state_ = 1;
            is_armed_ = true;
        } else {
            error_ |= Motor::ERROR_BRAKE_RESISTOR_DISARMED;
        }
    }

    return true;
}

/**
 * @brief Updates the phase PWM timings unless the motor is disarmed.
 *
 * If the motor is armed, the PWM timings come into effect at the next update
 * event (and are enabled if they weren't already), unless the motor is disarmed
 * prior to that.
 * 
 * @param tentative: If true, the update is not counted as "refresh".
 */
void Motor::apply_pwm_timings(uint16_t timings[3], bool tentative) {
    CRITICAL_SECTION() {
        if (odrv.config_.enable_brake_resistor && !brake_resistor_armed) {
            disarm_with_error(ERROR_BRAKE_RESISTOR_DISARMED);
        }

        TIM_HandleTypeDef* htim = timer_;
        TIM_TypeDef* tim = htim->Instance;
        tim->CCR1 = timings[0];
        tim->CCR2 = timings[1];
        tim->CCR3 = timings[2];
        
        if (!tentative) {
            if (is_armed_) {
                // Set the Automatic Output Enable so that the Master Output Enable
                // bit will be automatically enabled on the next update event.
                tim->BDTR |= TIM_BDTR_AOE;
            }
        }
        
        // If a timer update event occurred just now while we were updating the
        // timings, we can't be sure what values the shadow registers now contain,
        // so we must disarm the motor.
        // (this also protects against the case where the update interrupt has too
        // low priority, but that should not happen)
        //if (__HAL_TIM_GET_FLAG(htim, TIM_FLAG_UPDATE)) {
        //    disarm_with_error(ERROR_CONTROL_DEADLINE_MISSED);
        //}
    }
}

/**
 * @brief Disarms the motor PWM.
 * 
 * After this function returns, it is guaranteed that all three
 * motor phases are floating and will not be enabled again until
 * arm() is called.
 */
bool Motor::disarm(bool* p_was_armed) {
    bool was_armed = false;
    
    CRITICAL_SECTION() {
        was_armed = is_armed_;
        if (is_armed_) {
            gate_driver_.set_enabled(false);
        }
        is_armed_ = false;
        armed_state_ = 0;
        TIM_HandleTypeDef* timer = timer_;
        timer->Instance->BDTR &= ~TIM_BDTR_AOE; // prevent the PWMs from automatically enabling at the next update
        __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(timer);
        control_law_ = nullptr;
    }

    // Check necessary to prevent infinite recursion
    if (was_armed) {
        update_brake_current();
    }

    if (p_was_armed) {
        *p_was_armed = was_armed;
    }

    return true;
}

// @brief Tune the current controller based on phase resistance and inductance
// This should be invoked whenever one of these values changes.
// TODO: allow update on user-request or update automatically via hooks
void Motor::update_current_controller_gains() {
    // Calculate current control gains
    float p_gain = config_.current_control_bandwidth * config_.phase_inductance;
    float plant_pole = config_.phase_resistance / config_.phase_inductance;
    current_control_.pi_gains_ = {p_gain, plant_pole * p_gain};
}

bool Motor::apply_config() {
    config_.parent = this;
    is_calibrated_ = config_.pre_calibrated;
    update_current_controller_gains();
    return true;
}

// @brief Set up the gate drivers
bool Motor::setup() {
    fet_thermistor_.update();
    motor_thermistor_.update();

    // Solve for exact gain, then snap down to have equal or larger range as requested
    // or largest possible range otherwise
    constexpr float kMargin = 0.90f;
    constexpr float max_output_swing = 1.35f; // [V] out of amplifier
    float max_unity_gain_current = kMargin * max_output_swing * shunt_conductance_; // [A]
    float requested_gain = max_unity_gain_current / config_.requested_current_range; // [V/V]
    
    float actual_gain;
    if (!gate_driver_.config(requested_gain, &actual_gain))
        return false;

    // Values for current controller
    phase_current_rev_gain_ = 1.0f / actual_gain;
    // Clip all current control to actual usable range
    max_allowed_current_ = max_unity_gain_current * phase_current_rev_gain_;

    max_dc_calib_ = 0.1f * max_allowed_current_;

    if (!gate_driver_.init())
        return false;

    return true;
}

void Motor::disarm_with_error(Motor::Error error){
    error_ |= error;
    axis_->error_ |= Axis::ERROR_MOTOR_FAILED;
    last_error_time_ = odrv.n_evt_control_loop_ * current_meas_period;
    disarm();
}

bool Motor::do_checks(uint32_t timestamp) {
    gate_driver_.do_checks();

    if (!gate_driver_.is_ready()) {
        disarm_with_error(ERROR_DRV_FAULT);
        return false;
    }
    if (!motor_thermistor_.do_checks()) {
        disarm_with_error(ERROR_MOTOR_THERMISTOR_OVER_TEMP);
        return false;
    }
    if (!fet_thermistor_.do_checks()) {
        disarm_with_error(ERROR_FET_THERMISTOR_OVER_TEMP);
        return false;
    }
    return true;
}

float Motor::effective_current_lim() {
    // Configured limit
    float current_lim = config_.current_lim;
    // Hardware limit
    if (axis_->motor_.config_.motor_type == Motor::MOTOR_TYPE_GIMBAL) {
        current_lim = std::min(current_lim, 0.98f*one_by_sqrt3*vbus_voltage); //gimbal motor is voltage control
    } else {
        current_lim = std::min(current_lim, axis_->motor_.max_allowed_current_);
    }

    // Apply thermistor current limiters
    current_lim = std::min(current_lim, motor_thermistor_.get_current_limit(config_.current_lim));
    current_lim = std::min(current_lim, fet_thermistor_.get_current_limit(config_.current_lim));
    effective_current_lim_ = current_lim;

    return effective_current_lim_;
}

//return the maximum available torque for the motor.
//Note - for ACIM motors, available torque is allowed to be 0.
float Motor::max_available_torque() {
    if (config_.motor_type == Motor::MOTOR_TYPE_ACIM) {
        float max_torque = effective_current_lim_ * config_.torque_constant * axis_->acim_estimator_.rotor_flux_;
        max_torque = std::clamp(max_torque, 0.0f, config_.torque_lim);
        return max_torque;
    } else {
        float max_torque = effective_current_lim_ * config_.torque_constant;
        max_torque = std::clamp(max_torque, 0.0f, config_.torque_lim);
        return max_torque;
    }
}

std::optional<float> Motor::phase_current_from_adcval(uint32_t ADCValue) {
    // Make sure the measurements don't come too close to the current sensor's hardware limitations
    if (ADCValue < CURRENT_ADC_LOWER_BOUND || ADCValue > CURRENT_ADC_UPPER_BOUND) {
        error_ |= ERROR_CURRENT_SENSE_SATURATION;
        return std::nullopt;
    }

    int adcval_bal = (int)ADCValue - (1 << 11);
    float amp_out_volt = (3.3f / (float)(1 << 12)) * (float)adcval_bal;
    float shunt_volt = amp_out_volt * phase_current_rev_gain_;
    float current = shunt_volt * shunt_conductance_;
    return current;
}

//--------------------------------
// Measurement and calibration
//--------------------------------

// TODO check Ibeta balance to verify good motor connection
/**
 * @brief 测量三相电机的相电阻 (phase resistance)。
 *
 * ## 测量原理
 *
 *   注入一个固定 α 轴电压（相当于只在 A 相和 BC 中点之间施加电压），
 *   由控制律内部做积分式电流调节使 Iα 收敛到目标电流。
 *   稳态时 Vα = Iα × R，因此 R = Vα / Iα。
 *
 *   之所以在 α 轴方向注入而非直接在单相注入，是因为 FOC 控制律天然工作在
 *   α-β 坐标系 —— 不需要额外的坐标变换逻辑。
 *
 * ## 控制律注入策略
 *
 *   ResistanceMeasurementControlLaw 的行为：
 *     - Vα 从 0 开始，以 kI = 1.0 (V/s)/A 的积分增益逐步增大
 *     - 直到 Iα 收敛到 target_current_ 或 Vα 达到 max_voltage_
 *     - Vβ 始终强制为 0（β 轴不做功，只测电阻）
 *     - 测量完成后用 Vα_steady / Iα_steady 计算电阻
 *
 * ## 等待循环 (3000 × 1ms = 3 秒)
 *
 *   每个周期 osDelay(1) 让出 CPU 给控制环 ISR，控制环 ISR 每拍调用
 *   control_law_.on_measurement() 和 get_output()，驱动电流收敛。
 *
 *   提前退出条件：
 *     - requested_state_ 被外部改变（用户取消了校准）
 *     - motor 被 disarm（过流、故障等）
 *
 * ## 验证项
 *
 *   1. 电阻值非 NaN —— 如果控制律没能产生有效的稳态电压/电流比值
 *   2. Iβ 分量检查 —— 如果电机三相接线正确，电流应该只在 α 轴方向流动，
 *      β 轴的残余电流反映三相不对称。|Iβ| / Itest > 20% 则判定为相不平衡，
 *      可能是某相断路、接触不良或三相参数严重不一致。
 *
 * ## 副作用
 *
 *   - 直接写入 config_.phase_resistance
 *   - 如果检测到相不平衡，设置 ERROR_UNBALANCED_PHASES
 *
 * @param test_current  目标测量电流 [A]，默认 10.0A。
 *                      值越大测量信噪比越高，但发热也越大。
 * @param max_voltage   允许的最大注入电压 [V]，默认 2.0V。
 *                      防止高阻电机或接线不良时电压失控。
 * @return true  测量成功，config_.phase_resistance 已更新
 * @return false 测量失败（中途取消/电阻异常/相不平衡）
 */
bool Motor::measure_phase_resistance(float test_current, float max_voltage) {
    // 创建电阻测量专用控制律（实现了 PhaseControlLaw<3> 接口）
    ResistanceMeasurementControlLaw control_law;
    control_law.target_current_ = test_current;
    control_law.max_voltage_ = max_voltage;

    // arm：使能栅极驱动 + 注入 control_law_ 指针
    // 此后每个控制环 ISR 都会调用 control_law_.on_measurement() 和 get_output()
    arm(&control_law);

    // 等待电流收敛：每 1ms 检查一次状态，最多等 3 秒
    // 实际收敛速度取决于控制律的积分增益(1.0 V/s/A)和电机时间常数(L/R)
    for (size_t i = 0; i < 3000; ++i) {
        // 如果用户取消了校准（requested_state_ 被外部设置）或电机被 disarm（故障），
        // 立即退出循环 —— 不要继续注入电压
        if (!((axis_->requested_state_ == Axis::AXIS_STATE_UNDEFINED) && axis_->motor_.is_armed_)) {
            break;
        }
        osDelay(1);  // 1ms 延迟，让出 CPU 给控制环
    }

    // 记录是否正常结束（没有被 disarm 打断）
    bool success = is_armed_;

    //// 以下两行被注释掉：原版计划在 disarm 前先输出零电压让电机"消磁"，
    //// 但当前依赖 disarm() 内部的硬件关断来实现。
    //if (!enqueue_voltage_timings(motor, 0.0f, 0.0f))
    //    return false;

    // 关闭栅极驱动 + 清除 control_law_ 指针
    disarm();

    // 从控制律取测量结果，直接写入配置结构
    // get_resistance() = Vα_steady / Iα_steady
    config_.phase_resistance = control_law.get_resistance();

    // 验证 1：电阻值必须是有效数值
    // 如果电流始终没能收敛到目标值，控制律内部可能产生 NaN
    if (is_nan(config_.phase_resistance)) {
        // TODO：电机已 disarm，这里 disarm_with_error 实际上只设置 error 标记，
        // 因为 disarmed 状态下不会真正执行 disarm 动作。
        // 这属于测量结果的校验，应该独立于电机状态，用返回值表达更合理。
        disarm_with_error(ERROR_PHASE_RESISTANCE_OUT_OF_RANGE);
        success = false;
    }

    // 验证 2：三相平衡性检查
    // 理论上电阻测量在 α 轴方向，β 轴不应有电流。
    // 如果 Iβ 显著不为零，说明三相参数不对称 —— 可能是：
    //   - 某一相绕组断路或接触不良
    //   - 三相绕组匝数不一致（劣质电机）
    //   - 接线端子松动
    float I_beta = control_law.get_Ibeta();
    if (is_nan(I_beta) || (abs(I_beta) / test_current) > 0.2f) {
        // |Iβ| 超过目标电流的 20% → 判定相不平衡
        disarm_with_error(ERROR_UNBALANCED_PHASES);
        success = false;
    }

    return success;
}


bool Motor::measure_phase_inductance(float test_voltage) {
    InductanceMeasurementControlLaw control_law;
    control_law.test_voltage_ = test_voltage;

    arm(&control_law);

    for (size_t i = 0; i < 1250; ++i) {
        if (!((axis_->requested_state_ == Axis::AXIS_STATE_UNDEFINED) && axis_->motor_.is_armed_)) {
            break;
        }
        osDelay(1);
    }

    bool success = is_armed_;

    //// De-energize motor
    //if (!enqueue_voltage_timings(motor, 0.0f, 0.0f))
    //    return false; // error set inside enqueue_voltage_timings

    disarm();

    config_.phase_inductance = control_law.get_inductance();
    
    // TODO arbitrary values set for now
    if (!(config_.phase_inductance >= 2e-6f && config_.phase_inductance <= 4000e-6f)) {
        error_ |= ERROR_PHASE_INDUCTANCE_OUT_OF_RANGE;
        success = false;
    }

    return success;
}


// TODO: motor calibration should only be a utility function that's called from
// the UI on explicit user request. It should take its parameters as input
// arguments and return the measured results without modifying any config values.
/**
 * @brief 电机参数校准主函数 —— 测量相电阻和相电感，并配置电流环 PI 增益。
 *
 * ## 为什么需要校准
 *
 *   FOC 电流环需要知道电机的 R (相电阻) 和 L (相电感) 才能计算正确的 PI 增益。
 *   这两个参数因电机而异，无法硬编码。校准通过注入已知的电压/电流激励来测量它们。
 *
 * ## 校准流程（按电机类型分支）
 *
 *   HIGH_CURRENT (PMSM/BLDC) 和 ACIM (异步感应电机)：
 *     1. measure_phase_resistance(test_current, max_voltage)
 *        注入固定 α 轴电压 → 积分电流控制使 Iα 收敛到目标 → R = Vα/Iα
 *        持续时间：3000 次 × osDelay(1) ≈ 3 秒
 *
 *     2. measure_phase_inductance(max_voltage)
 *        注入方波电压 → 测量 di/dt → L = V / (ΔI/Δt)
 *        持续时间：1250 次 × osDelay(1) ≈ 1.25 秒
 *
 *     3. update_current_controller_gains()
 *        p_gain  = bandwidth × L           （比例增益）
 *        i_gain  = p_gain × (R/L)           （积分增益 = 比例增益 × 极点频率）
 *
 *   GIMBAL (云台电机)：
 *     无需校准 —— 云台电机用电压控制模式，不依赖 R/L 参数。
 *
 * ## 副作用
 *
 *   - 直接写入 config_.phase_resistance 和 config_.phase_inductance
 *     （TODO 指出这不应该修改 config，应该由调用者决定是否保存）
 *   - 设置 is_calibrated_ = true，这是进入闭环控制的必要条件
 *   - 更新 current_control_.pi_gains_，电流环 PI 参数生效
 *
 * ## 安全机制
 *
 *   测量期间如果 requested_state_ 被外部改变（用户取消校准），
 *   或电机被 disarm（过流/故障），测量循环会提前退出并返回 false。
 *
 * @return true  校准成功，电机已可进入闭环
 * @return false 校准失败（电阻/电感超范围、相不平衡、中途被打断等）
 */
bool Motor::run_calibration() {
    // 电阻校准的最大注入电压（默认 2.0V）
    // 电压太低 → 电流达不到目标 → 测量精度差
    // 电压太高 → 可能触发过流保护
    float R_calib_max_voltage = config_.resistance_calib_max_voltage;

    if (config_.motor_type == MOTOR_TYPE_HIGH_CURRENT
        || config_.motor_type == MOTOR_TYPE_ACIM) {
        // ── 大电流电机 / 异步感应电机：需要完整 R+L 校准 ──

        // 第一步：测量相电阻
        // 内部会 arm 电机 → 注入固定电压 → 等待 3 秒 → 计算 R → disarm
        // 还会检查 Iβ 分量，|Iβ|/Itest > 20% 则判定为相不平衡
        if (!measure_phase_resistance(config_.calibration_current, R_calib_max_voltage))
            return false;

        // 第二步：测量相电感
        // 内部会 arm 电机 → 注入方波电压 → 等待 1.25 秒 → 计算 L → disarm
        // 结果需在 [2µH, 4000µH] 范围内，超出则报 ERROR_PHASE_INDUCTANCE_OUT_OF_RANGE
        if (!measure_phase_inductance(R_calib_max_voltage))
            return false;

    } else if (config_.motor_type == MOTOR_TYPE_GIMBAL) {
        // ── 云台电机：电压控制模式，不需要 R/L 参数 ──
        // 云台电机工作在高电阻/低电流状态，直接用电压控速，
        // 不依赖精确的电流环模型，跳过所有测量

    } else {
        // 未知电机类型 → 拒绝校准
        return false;
    }

    // 第三步：用测得的 R 和 L 计算电流环 PI 增益
    //
    // 电流环 PI 的极点-零点对消设计：
    //   p_gain = bandwidth × L                （比例增益，单位 V/A = Ω）
    //   i_gain = p_gain × (R/L) = bandwidth × R  （积分增益，单位 Ω/s）
    //
    // 默认 bandwidth = 1000 rad/s（约 160 Hz）
    // 这样设计的 PI 控制器零点恰好抵消电机的 RL 极点，
    // 闭环传递函数变成一个一阶低通，带宽 = current_control_bandwidth
    update_current_controller_gains();

    // 标记电机已校准 —— 这是进入闭环控制、编码器校准等步骤的前置条件
    is_calibrated_ = true;
    return true;
}

void Motor::update(uint32_t timestamp) {
    // Load torque setpoint, convert to motor direction
    std::optional<float> maybe_torque = torque_setpoint_src_.present();
    if (!maybe_torque.has_value()) {
        error_ |= ERROR_UNKNOWN_TORQUE;
        return;
    }
    float torque = direction_ * *maybe_torque;

    // Load setpoints from previous iteration.
    auto [id, iq] = Idq_setpoint_.previous()
                     .value_or(float2D{0.0f, 0.0f});
    // Load effective current limit
    float ilim = axis_->motor_.effective_current_lim_;

    // Autoflux tracks old Iq (that may be 2-norm clamped last cycle) to make sure we are chasing a feasable current.
    if ((axis_->motor_.config_.motor_type == Motor::MOTOR_TYPE_ACIM) && config_.acim_autoflux_enable) {
        float abs_iq = std::abs(iq);
        float gain = abs_iq > id ? config_.acim_autoflux_attack_gain : config_.acim_autoflux_decay_gain;
        id += gain * (abs_iq - id) * current_meas_period;
        id = std::clamp(id, config_.acim_autoflux_min_Id, 0.9f * ilim); // 10% space reserved for Iq
    } else {
        id = std::clamp(id, -ilim*0.99f, ilim*0.99f); // 1% space reserved for Iq to avoid numerical issues
    }

    // Convert requested torque to current
    if (axis_->motor_.config_.motor_type == Motor::MOTOR_TYPE_ACIM) {
        iq = torque / (axis_->motor_.config_.torque_constant * std::max(axis_->acim_estimator_.rotor_flux_, config_.acim_gain_min_flux));
    } else {
        iq = torque / axis_->motor_.config_.torque_constant;
    }

    // 2-norm clamping where Id takes priority
    float iq_lim_sqr = SQ(ilim) - SQ(id);
    float Iq_lim = (iq_lim_sqr <= 0.0f) ? 0.0f : sqrt(iq_lim_sqr);
    iq = std::clamp(iq, -Iq_lim, Iq_lim);

    if (axis_->motor_.config_.motor_type != Motor::MOTOR_TYPE_GIMBAL) {
        Idq_setpoint_ = {id, iq};
    }

    // This update call is in bit a weird position because it depends on the
    // Id,q setpoint but outputs the phase velocity that we depend on later
    // in this function.
    // A cleaner fix would be to take the feedforward calculation out of here
    // and turn it into a separate component.
    MEASURE_TIME(axis_->task_times_.acim_estimator_update)
        axis_->acim_estimator_.update(timestamp);

    float vd = 0.0f;
    float vq = 0.0f;

    std::optional<float> phase_vel = phase_vel_src_.present();

    if (config_.R_wL_FF_enable) {
        if (!phase_vel.has_value()) {
            error_ |= ERROR_UNKNOWN_PHASE_VEL;
            return;
        }

        vd -= *phase_vel * config_.phase_inductance * iq;
        vq += *phase_vel * config_.phase_inductance * id;
        vd += config_.phase_resistance * id;
        vq += config_.phase_resistance * iq;
    }

    if (config_.bEMF_FF_enable) {
        if (!phase_vel.has_value()) {
            error_ |= ERROR_UNKNOWN_PHASE_VEL;
            return;
        }

        vq += *phase_vel * (2.0f/3.0f) * (config_.torque_constant / config_.pole_pairs);
    }
    
    if (axis_->motor_.config_.motor_type == Motor::MOTOR_TYPE_GIMBAL) {
        // reinterpret current as voltage
        Vdq_setpoint_ = {vd + id, vq + iq};
    } else {
        Vdq_setpoint_ = {vd, vq};
    }
}


/**
 * @brief Called when the underlying hardware timer triggers an update event.
 */
void Motor::current_meas_cb(uint32_t timestamp, std::optional<Iph_ABC_t> current) {
    // TODO: this is platform specific
    //const float current_meas_period = static_cast<float>(2 * TIM_1_8_PERIOD_CLOCKS * (TIM_1_8_RCR + 1)) / TIM_1_8_CLOCK_HZ;
    TaskTimerContext tmr{axis_->task_times_.current_sense};

    n_evt_current_measurement_++;

    bool dc_calib_valid = (dc_calib_running_since_ >= config_.dc_calib_tau * 7.5f)
                       && (abs(DC_calib_.phA) < max_dc_calib_)
                       && (abs(DC_calib_.phB) < max_dc_calib_)
                       && (abs(DC_calib_.phC) < max_dc_calib_);

    if (armed_state_ == 1 || armed_state_ == 2) {
        current_meas_ = {0.0f, 0.0f, 0.0f};
        armed_state_ += 1;
    } else if (current.has_value() && dc_calib_valid) {
        current_meas_ = {
            current->phA - DC_calib_.phA,
            current->phB - DC_calib_.phB,
            current->phC - DC_calib_.phC
        };
        odrive_board_adc_debug.phase_current_calibrated_a[0] = current_meas_->phA;
        odrive_board_adc_debug.phase_current_calibrated_a[1] = current_meas_->phB;
        odrive_board_adc_debug.phase_current_calibrated_a[2] = current_meas_->phC;
        odrive_board_adc_debug.current_sum_a =
            current_meas_->phA + current_meas_->phB + current_meas_->phC;
#if ODRIVE_G4_ENABLE_JSCOPE_DEBUG
        odrv_dbg_current_ia = current_meas_->phA;
        odrv_dbg_current_ib = current_meas_->phB;
        odrv_dbg_current_ic = current_meas_->phC;
        odrv_dbg_current_isum =
            current_meas_->phA + current_meas_->phB + current_meas_->phC;
#endif
    } else {
        current_meas_ = std::nullopt;
    }

    // Run system-level checks (e.g. overvoltage/undervoltage condition)
    // The motor might be disarmed in this function. In this case the
    // handler will continue to run until the end but it won't have an
    // effect on the PWM.
    odrv.do_fast_checks();

    if (current_meas_.has_value()) {
        // Check for violation of current limit
        // If Ia + Ib + Ic == 0 holds then we have:
        // Inorm^2 = Id^2 + Iq^2 = Ialpha^2 + Ibeta^2 = 2/3 * (Ia^2 + Ib^2 + Ic^2)
        float Itrip = effective_current_lim_ + config_.current_lim_margin;
        float Inorm_sq = 2.0f / 3.0f * (SQ(current_meas_->phA)
                                      + SQ(current_meas_->phB)
                                      + SQ(current_meas_->phC));

        // Hack: we disable the current check during motor calibration because
        // it tends to briefly overshoot when the motor moves to align flux with I_alpha
        if (Inorm_sq > SQ(Itrip)) {
            disarm_with_error(ERROR_CURRENT_LIMIT_VIOLATION);
        }
    } else if (is_armed_) {
        // Since we can't check current limits, be safe for now and disarm.
        // Theoretically we could continue to operate if there is no active
        // current limit.
        disarm_with_error(ERROR_UNKNOWN_CURRENT_MEASUREMENT);
    }

    if (control_law_) {
        Error err = control_law_->on_measurement(vbus_voltage,
                            current_meas_.has_value() ?
                                std::make_optional(std::array<float, 3>{current_meas_->phA, current_meas_->phB, current_meas_->phC})
                                : std::nullopt,
                            timestamp);
        if (err != ERROR_NONE) {
            disarm_with_error(err);
        }
    }
}

/**
 * @brief Called when the underlying hardware timer triggers an update event.
 */
void Motor::dc_calib_cb(uint32_t timestamp, std::optional<Iph_ABC_t> current) {
    const float dc_calib_period = static_cast<float>(2 * TIM_1_8_PERIOD_CLOCKS * (TIM_1_8_RCR + 1)) / TIM_1_8_CLOCK_HZ;
    TaskTimerContext tmr{axis_->task_times_.dc_calib};

#if ODRIVE_G4_FREEZE_DC_CALIB_WHILE_ARMED
    if (is_armed_) {
        odrive_board_adc_debug.dc_calib_a[0] = DC_calib_.phA;
        odrive_board_adc_debug.dc_calib_a[1] = DC_calib_.phB;
        odrive_board_adc_debug.dc_calib_a[2] = DC_calib_.phC;
#if ODRIVE_G4_ENABLE_JSCOPE_DEBUG
        odrv_dbg_dc_calib_ia = DC_calib_.phA;
        odrv_dbg_dc_calib_ib = DC_calib_.phB;
        odrv_dbg_dc_calib_ic = DC_calib_.phC;
#endif
        return;
    }
#endif

    if (current.has_value()) {
        const float calib_filter_k = std::min(dc_calib_period / config_.dc_calib_tau, 1.0f);
        DC_calib_.phA += (current->phA - DC_calib_.phA) * calib_filter_k;
        DC_calib_.phB += (current->phB - DC_calib_.phB) * calib_filter_k;
        DC_calib_.phC += (current->phC - DC_calib_.phC) * calib_filter_k;
        dc_calib_running_since_ += dc_calib_period;
        odrive_board_adc_debug.dc_calib_a[0] = DC_calib_.phA;
        odrive_board_adc_debug.dc_calib_a[1] = DC_calib_.phB;
        odrive_board_adc_debug.dc_calib_a[2] = DC_calib_.phC;
#if ODRIVE_G4_ENABLE_JSCOPE_DEBUG
        odrv_dbg_dc_calib_ia = DC_calib_.phA;
        odrv_dbg_dc_calib_ib = DC_calib_.phB;
        odrv_dbg_dc_calib_ic = DC_calib_.phC;
#endif
    } else {
        DC_calib_.phA = 0.0f;
        DC_calib_.phB = 0.0f;
        DC_calib_.phC = 0.0f;
        dc_calib_running_since_ = 0.0f;
        odrive_board_adc_debug.dc_calib_a[0] = 0.0f;
        odrive_board_adc_debug.dc_calib_a[1] = 0.0f;
        odrive_board_adc_debug.dc_calib_a[2] = 0.0f;
#if ODRIVE_G4_ENABLE_JSCOPE_DEBUG
        odrv_dbg_dc_calib_ia = 0.0f;
        odrv_dbg_dc_calib_ib = 0.0f;
        odrv_dbg_dc_calib_ic = 0.0f;
#endif
    }
}


void Motor::pwm_update_cb(uint32_t output_timestamp) {
    TaskTimerContext tmr{axis_->task_times_.pwm_update};
    n_evt_pwm_update_++;
    odrive_board_adc_debug.pwm_update_count++;
    odrive_board_adc_debug.output_timestamp = output_timestamp;
    odrive_board_adc_debug.pwm_is_armed = is_armed_;

    Error control_law_status = ERROR_CONTROLLER_FAILED;
    float pwm_timings[3] = {NAN, NAN, NAN};
    std::optional<float> i_bus;

    if (control_law_) {
        control_law_status = control_law_->get_output(
            output_timestamp, pwm_timings, &i_bus);
    }
    odrive_board_adc_debug.pwm_control_law_status = static_cast<uint32_t>(control_law_status);
    odrive_board_adc_debug.pwm_timings[0] = pwm_timings[0];
    odrive_board_adc_debug.pwm_timings[1] = pwm_timings[1];
    odrive_board_adc_debug.pwm_timings[2] = pwm_timings[2];

    // Apply control law to calculate PWM duty cycles
    if (is_armed_ && control_law_status == ERROR_NONE) {
        uint16_t next_timings[] = {
            (uint16_t)(pwm_timings[0] * (float)TIM_1_8_PERIOD_CLOCKS),
            (uint16_t)(pwm_timings[1] * (float)TIM_1_8_PERIOD_CLOCKS),
            (uint16_t)(pwm_timings[2] * (float)TIM_1_8_PERIOD_CLOCKS)
        };
        odrive_board_adc_debug.pwm_ccr[0] = next_timings[0];
        odrive_board_adc_debug.pwm_ccr[1] = next_timings[1];
        odrive_board_adc_debug.pwm_ccr[2] = next_timings[2];
        odrive_board_adc_debug.pwm_applied_count++;
        apply_pwm_timings(next_timings, false);
    } else if (is_armed_) {
        odrive_board_adc_debug.pwm_error_count++;
        if (!(timer_->Instance->BDTR & TIM_BDTR_MOE) && (control_law_status == ERROR_CONTROLLER_INITIALIZING)) {
            // If the PWM output is armed in software but not yet in
            // hardware we tolerate the "initializing" error.
            i_bus = 0.0f;
        } else {
            disarm_with_error(control_law_status);
        }
    }

    if (!is_armed_) {
        // If something above failed, reset I_bus to 0A.
        i_bus = 0.0f;
    } else if (is_armed_ && !i_bus.has_value()) {
        // If the motor is armed then i_bus must be known
        disarm_with_error(ERROR_UNKNOWN_CURRENT_MEASUREMENT);
        i_bus = 0.0f;
    }

    I_bus_ = *i_bus;

    if (*i_bus < config_.I_bus_hard_min || *i_bus > config_.I_bus_hard_max) {
        disarm_with_error(ERROR_I_BUS_OUT_OF_RANGE);
    }

    update_brake_current();
}
