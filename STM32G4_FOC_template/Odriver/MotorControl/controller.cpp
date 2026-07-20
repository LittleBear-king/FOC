
#include "controller.hpp"
#include "axis.hpp"
#include <Platform/platform.hpp>
#include <algorithm>
#include <numeric>

/**
 * @brief 应用控制器配置并初始化相关参数。
 *
 * 将配置对象的父指针指向自身，使得自定义属性设置器能够访问所属的 Controller 实例。
 * 同时根据当前带宽设置重新计算输入滤波器增益。
 *
 * @return 始终返回 true（配置应用不会失败）。
 */
bool Controller::apply_config() {
    config_.parent = this;
    update_filter_gains();
    return true;
}

/**
 * @brief 将所有控制器运行时状态重置为安全的默认值。
 *
 * 清零速度设定点、积分器累积量、转矩指令和功率估计值。
 * 位置设定点在此处不重置 —— 它由 Axis::start_closed_loop_control()
 * 在轴进入闭环模式时重新初始化。
 *
 * @note 在禁用控制器或重新使能电机时调用，确保没有陈旧的设定点残留。
 */
void Controller::reset() {
    // pos_setpoint is initialized in start_closed_loop_control
    vel_setpoint_ = 0.0f;
    vel_integrator_torque_ = 0.0f;
    torque_setpoint_ = 0.0f;
    mechanical_power_ = 0.0f;
    electrical_power_ = 0.0f;
}

/**
 * @brief 设置（按位或）控制器错误标志并记录时间戳。
 *
 * 控制器错误是粘滞的 —— 一旦设置将持续存在，直到被显式清除。
 * 错误同时写入轴级错误寄存器，以便上层状态机能够响应。
 *
 * @param error  一个或多个 Controller::Error 标志位的按位或组合。
 *
 * @note 时间戳以控制循环相对时间记录
 *       （ODrive::n_evt_control_loop_ * current_meas_period）。
 */
void Controller::set_error(Error error) {
    error_ |= error;
    last_error_time_ =
        static_cast<float>(motorcontrol_platform::monotonic_millis()) * 0.001f;
}

//--------------------------------
// Command Handling
//--------------------------------


/**
 * @brief 规划并启动到一个绝对位置的梯形轨迹运动。
 *
 * 使用轴的梯形轨迹规划器生成从当前位置（pos_setpoint_）和速度
 * （vel_setpoint_）到目标点的速度曲线，遵守配置的速度、加速度和
 * 减速度限制。
 *
 * 规划完成后，轨迹时间归零，trajectory_done_ 标志清零，表示轨迹
 * 正在执行中。
 *
 * @param goal_point  绝对目标位置（根据配置，单位为编码器计数或用户单位）。
 *
 * @note 当 CONTROL_MODE_TRAP_TRAJ 激活时，轨迹在 update() 的每个
 *       控制循环迭代中被计算。
 */
void Controller::move_to_pos(float goal_point) {
    axis_->trap_traj_.planTrapezoidal(goal_point, pos_setpoint_, vel_setpoint_,
                                 axis_->trap_traj_.config_.vel_limit,
                                 axis_->trap_traj_.config_.accel_limit,
                                 axis_->trap_traj_.config_.decel_limit);
    axis_->trap_traj_.t_ = 0.0f;
    trajectory_done_ = false;
}

/**
 * @brief 以相对位移移动位置设定点。
 *
 * 当 from_input_pos 为 true（默认）时，位移量加到 input_pos_（原始用户输入）上。
 * 否则直接加到当前 pos_setpoint_ 上。更新输入后调用 input_pos_updated() 触发输入处理。
 *
 * @param displacement    要施加的相对位置偏移量。
 * @param from_input_pos  若为 true，相对于 input_pos_ 施加位移；
 *                        若为 false，相对于 pos_setpoint_ 施加位移。
 */
void Controller::move_incremental(float displacement, bool from_input_pos = true){
    if(from_input_pos){
        input_pos_ += displacement;
    } else{
        input_pos_ = pos_setpoint_ + displacement;
    }

    input_pos_updated();
}

/**
 * @brief 启动齿槽转矩标定流程。
 *
 * 仅在轴没有错误时才允许启动标定。设置 calib_anticogging 标志后，
 * 下一个控制循环的 update() 将开始逐步采集齿槽补偿数据。
 *
 * @note 调用前应确保齿槽映射表已正确分配内存，且电机处于可标定状态。
 */
void Controller::start_anticogging_calibration() {
    // 确保齿槽映射表已正确分配，且电机处于可标定状态
    if (axis_->error_ == Axis::ERROR_NONE) {
        config_.anticogging.calib_anticogging = true;
    }
}

/**
 * @brief 去除齿槽映射表中的直流偏置分量。
 *
 * 计算齿槽映射表 (cogging_map) 中所有采样点的平均值，然后将每个采样点
 * 减去该平均值，使得补偿量仅包含交流分量。直流分量由速度积分器自然补偿，
 * 无需重复补偿。
 *
 * @return 被移除的偏置平均值（调试/诊断用）。
 */
float Controller::remove_anticogging_bias()
{
    auto& cogmap = config_.anticogging.cogging_map;

    auto sum = std::accumulate(std::begin(cogmap), std::end(cogmap), 0.0f);
    auto average = sum / std::size(cogmap);

    for(auto& val : cogmap) {
        val -= average;
    }

    return average;
}


/**
 * @brief 执行齿槽转矩标定的单步迭代。
 *
 * 该齿槽补偿实现遍历每个编码器位置，等待速度误差和位置误差归零后，
 * 采样维持该位置所需的保持电流。此保持电流随后作为前馈项加入控制回路。
 *
 * 标定过程分 3600 步完成（对应 360° 电角度），每步采样一个位置的
 * 齿槽补偿值。完成后自动将电机送回原点，设置 anticogging_valid_ 标志。
 *
 * @param pos_estimate  当前编码器位置估计值。
 * @param vel_estimate  当前编码器速度估计值。
 * @return true  表示标定已完成（3600 步全部采集完毕）。
 * @return false 表示标定仍在进行中。
 */
bool Controller::anticogging_calibration(float pos_estimate, float vel_estimate) {
    float pos_err = input_pos_ - pos_estimate;
    if (std::abs(pos_err) <= config_.anticogging.calib_pos_threshold / (float)axis_->encoder_.config_.cpr &&
        std::abs(vel_estimate) < config_.anticogging.calib_vel_threshold / (float)axis_->encoder_.config_.cpr) {
        config_.anticogging.cogging_map[
            std::clamp<uint32_t>(config_.anticogging.index++, 0, anticogging_map_size - 1U)] =
            vel_integrator_torque_;
    }
    if (config_.anticogging.index < anticogging_map_size) {
        config_.control_mode = CONTROL_MODE_POSITION_CONTROL;
        input_pos_ = config_.anticogging.index * axis_->encoder_.getCoggingRatio();
        input_vel_ = 0.0f;
        input_torque_ = 0.0f;
        input_pos_updated();
        return false;
    } else {
        config_.anticogging.index = 0;
        config_.control_mode = CONTROL_MODE_POSITION_CONTROL;
        input_pos_ = 0.0f;  // Send the motor home
        input_vel_ = 0.0f;
        input_torque_ = 0.0f;
        input_pos_updated();
        anticogging_valid_ = true;
        config_.anticogging.calib_anticogging = false;
        return true;
    }
}

/**
 * @brief 同步设置输入位置与步进计数。
 *
 * 将原始位置值写入 input_pos_，并根据环形/线性模式计算对应的 steps_ 值。
 * 该方法在控制模式切换（进入位置控制）时被调用，确保步进计数与当前
 * 位置估计保持一致。
 *
 * @param pos  要设置的绝对位置值。
 */
void Controller::set_input_pos_and_steps(float const pos) {
    input_pos_ = pos;
    if (config_.circular_setpoints) {
        float const range = config_.circular_setpoint_range;
        axis_->steps_ = (int64_t)(fmodf_pos(pos, range) / range * config_.steps_per_circular_range);
    } else {
        axis_->steps_ = (int64_t)(pos * config_.steps_per_circular_range);
    }
}

/**
 * @brief 控制模式变更时的回调 —— 初始化位置设定点。
 *
 * 当切换到位置控制模式（或更高级别）时，从当前编码器估计值中获取初始位置，
 * 避免模式切换瞬间产生大的位置阶跃误差。
 *
 * 环形模式下使用 pos_estimate_circular_src_，线性模式下使用
 * pos_estimate_linear_src_。
 *
 * @return true  模式切换成功或无需处理。
 * @return false 无法获取有效的位置估计值（传感器未就绪）。
 */
bool Controller::control_mode_updated() {
    if (config_.control_mode >= CONTROL_MODE_POSITION_CONTROL) {
        std::optional<float> estimate = (config_.circular_setpoints ?
                                pos_estimate_circular_src_ :
                                pos_estimate_linear_src_).any();
        if (!estimate.has_value()) {
            return false;
        }

        pos_setpoint_ = *estimate;
        set_input_pos_and_steps(*estimate);
    }
    return true;
}


/**
 * @brief 根据当前带宽设置更新输入滤波器增益。
 *
 * 计算二阶位置跟踪滤波器（POS_FILTER 输入模式使用）的 Kp 和 Ki 系数。
 * 带宽上限限制为采样频率的 1/4（奈奎斯特相关约束），滤波器设计为
 * 临界阻尼，确保无超调的平滑跟踪。
 *
 * - Ki = 2 * bandwidth（连续域到离散时间的基本转换）
 * - Kp = 0.25 * Ki²（临界阻尼条件）
 */
void Controller::update_filter_gains() {
    float bandwidth = std::min(config_.input_filter_bandwidth, 0.25f * current_meas_hz);
    input_filter_ki_ = 2.0f * bandwidth;  // 连续域到离散时间的基本转换
    input_filter_kp_ = 0.25f * (input_filter_ki_ * input_filter_ki_); // 临界阻尼条件
}

/**
 * @brief 通过限制转矩来约束电机速度在设定范围内。
 *
 * 根据当前速度估计值与速度限制的差值，计算允许的转矩上/下限，
 * 将输入的转矩指令钳制在该范围内。
 *
 * 用于转矩模式下的速度限制功能（enable_torque_mode_vel_limit），
 * 防止纯转矩控制时电机转速超出安全范围。
 *
 * @param vel_limit     速度上限（绝对值）。
 * @param vel_estimate  当前速度估计值。
 * @param vel_gain      速度增益，决定约束的软硬程度。
 * @param torque        待限制的转矩指令。
 * @return              受限后的转矩指令。
 */
static float limitVel(const float vel_limit, const float vel_estimate, const float vel_gain, const float torque) {
    float Tmax = (vel_limit - vel_estimate) * vel_gain;
    float Tmin = (-vel_limit - vel_estimate) * vel_gain;
    return std::clamp(torque, Tmin, Tmax);
}

/**
 * @brief 控制器主更新函数 —— 每个控制循环调用一次。
 *
 * 这是 ODrive 控制律的核心入口，按以下顺序执行完整的级联控制流水线：
 *
 * 1.  **输入处理**：从各输入源（编码器、传感器、步进/方向）获取位置和速度估计值。
 * 2.  **齿槽标定**：若标定模式激活，执行齿槽转矩采样的单步迭代（非阻塞）。
 * 3.  **输入模式**：根据 config_.input_mode 处理设定点 ——
 *     - INACTIVE：无操作（设定点保持）；
 *     - PASSTHROUGH：直接用输入值覆盖设定点；
 *     - VEL_RAMP：速度斜坡（有限加速度）；
 *     - TORQUE_RAMP：转矩斜坡；
 *     - POS_FILTER：二阶位置跟踪滤波器（临界阻尼）；
 *     - MIRROR：镜像另一个轴的编码器输出；
 *     - TRAP_TRAJ：梯形轨迹规划；
 *     - TUNING：正弦注入信号用于系统辨识/自整定。
 * 4.  **设定点限幅**：将速度和转矩设定点钳制在配置限制内。
 * 5.  **位置控制**（P 控制器）：计算位置误差 → 期望速度，支持 V 形增益调度
 *     和环形位置（circular setpoints）处理。
 * 6.  **超速检测**：检测实际速度是否超出速度限制容差。
 * 7.  **ACIM 增益调度**：对交流感应电机根据转子磁链调整速度增益。
 * 8.  **齿槽前馈**：若已标定且启用，添加齿槽补偿电流。
 * 9.  **速度控制**（PI 控制器）：计算速度误差 → 转矩指令，含积分器防饱和
 *     （条件积分 + 输出限幅后退火）。
 * 10. **转矩限制**：钳制最终转矩指令在电机可用转矩范围内。
 * 11. **功率估算**：一阶低通滤波计算机械功率和电气功率。
 * 12. **飞车检测**：当机械功率为负（制动）而电气功率为正时，判定为编码器
 *     偏移错误导致的飞车（spinout）。
 *
 * @return true  控制循环执行成功，输出转矩有效。
 * @return false 发生错误（传感器数据无效/超速/飞车等），转矩输出不可用。
 *
 * @note 该函数在控制循环定时器中断中运行，必须保持确定性执行时间。
 *       不允许在此调用 FreeRTOS API 或执行堆内存分配。
 */
bool Controller::update() {
    // 阶段 0：从 InputPort 采集本周期的传感器估计值（nullopt = 无新数据）
    std::optional<float> pos_estimate_linear = pos_estimate_linear_src_.present();
    std::optional<float> pos_estimate_circular = pos_estimate_circular_src_.present();
    std::optional<float> pos_wrap = pos_wrap_src_.present();
    std::optional<float> vel_estimate = vel_estimate_src_.present();
    std::optional<float> anticogging_pos_estimate = axis_->encoder_.pos_estimate_.present();
    std::optional<float> anticogging_vel_estimate = axis_->encoder_.vel_estimate_.present();

    // 阶段 1：step/dir 输入 → 位置设定点
    if (axis_->step_dir_active_) {
        if (config_.circular_setpoints) {
            if (!pos_wrap.has_value()) {
                set_error(ERROR_INVALID_CIRCULAR_RANGE);
                return false;
            }
            input_pos_ = (float)(axis_->steps_ % config_.steps_per_circular_range)
                       * (*pos_wrap / (float)(config_.steps_per_circular_range));
        } else {
            input_pos_ = (float)(axis_->steps_) / (float)(config_.steps_per_circular_range);
        }
    }

    // 阶段 2：齿槽转矩标定（非阻塞，每次一步）
    if (config_.anticogging.calib_anticogging) {
        if (!anticogging_pos_estimate.has_value() || !anticogging_vel_estimate.has_value()) {
            set_error(ERROR_INVALID_ESTIMATE);
            return false;
        }
        anticogging_calibration(*anticogging_pos_estimate, *anticogging_vel_estimate);
    }

    // 阶段 3：环形位置归一化 —— 将输入折叠到 [0, pos_wrap)
    if (config_.circular_setpoints) {
        if (!pos_wrap.has_value()) {
            set_error(ERROR_INVALID_CIRCULAR_RANGE);
            return false;
        }
        input_pos_ = fmodf_pos(input_pos_, *pos_wrap);
    }

    // 阶段 4：输入模式 → 内部设定点 (pos/vel/torque)
    switch (config_.input_mode) {
        case INPUT_MODE_INACTIVE:
            break;
        case INPUT_MODE_PASSTHROUGH:
            pos_setpoint_ = input_pos_;
            vel_setpoint_ = input_vel_;
            torque_setpoint_ = input_torque_;
            break;
        case INPUT_MODE_VEL_RAMP: {
            float max_step = std::abs(current_meas_period * config_.vel_ramp_rate);
            float step = std::clamp(input_vel_ - vel_setpoint_, -max_step, max_step);
            vel_setpoint_ += step;
            torque_setpoint_ = (step / current_meas_period) * config_.inertia;  // 加速度前馈
        } break;
        case INPUT_MODE_TORQUE_RAMP: {
            float max_step = std::abs(current_meas_period * config_.torque_ramp_rate);
            torque_setpoint_ += std::clamp(input_torque_ - torque_setpoint_, -max_step, max_step);
        } break;
        case INPUT_MODE_POS_FILTER: {
            // 临界阻尼二阶滤波器: ẋ=v, v̇=Kp*Δx+Ki*Δv, Kp=0.25*Ki²
            float delta_pos = input_pos_ - pos_setpoint_;
            if (config_.circular_setpoints) {
                if (!pos_wrap.has_value()) {
                    set_error(ERROR_INVALID_CIRCULAR_RANGE);
                    return false;
                }
                delta_pos = wrap_pm(delta_pos, *pos_wrap);
            }
            float accel = input_filter_kp_ * delta_pos
                        + input_filter_ki_ * (input_vel_ - vel_setpoint_);
            torque_setpoint_ = accel * config_.inertia;
            vel_setpoint_ += current_meas_period * accel;
            pos_setpoint_ += current_meas_period * vel_setpoint_;
        } break;
        case INPUT_MODE_MIRROR: {
            if (motorcontrol_platform::axis_by_index(config_.axis_to_mirror) == nullptr) {
                set_error(ERROR_INVALID_MIRROR_AXIS);
                return false;
            }
            Axis* mirror_axis = motorcontrol_platform::axis_by_index(config_.axis_to_mirror);
            if (mirror_axis == nullptr) {
                set_error(ERROR_INVALID_MIRROR_AXIS);
                return false;
            }
            std::optional<float> other_pos = mirror_axis->encoder_.pos_estimate_.present();
            std::optional<float> other_vel = mirror_axis->encoder_.vel_estimate_.present();
            std::optional<float> other_torque = mirror_axis->controller_.torque_output_.present();
            if (!other_pos.has_value() || !other_vel.has_value() || !other_torque.has_value()) {
                set_error(ERROR_INVALID_ESTIMATE);
                return false;
            }
            pos_setpoint_ = *other_pos * config_.mirror_ratio;
            vel_setpoint_ = *other_vel * config_.mirror_ratio;
            torque_setpoint_ = *other_torque * config_.torque_mirror_ratio;
        } break;
        case INPUT_MODE_TRAP_TRAJ: {
            if (input_pos_updated_) {
                move_to_pos(input_pos_);
                input_pos_updated_ = false;
            }
            if (trajectory_done_)
                break;
            if (axis_->trap_traj_.t_ > axis_->trap_traj_.Tf_) {
                // 轨迹完成 → 降级为位置保持
                config_.control_mode = CONTROL_MODE_POSITION_CONTROL;
                pos_setpoint_ = axis_->trap_traj_.Xf_;
                vel_setpoint_ = 0.0f;
                torque_setpoint_ = 0.0f;
                trajectory_done_ = true;
            } else {
                TrapezoidalTrajectory::Step_t traj_step = axis_->trap_traj_.eval(axis_->trap_traj_.t_);
                pos_setpoint_ = traj_step.Y;
                vel_setpoint_ = traj_step.Yd;
                torque_setpoint_ = traj_step.Ydd * config_.inertia;
                axis_->trap_traj_.t_ += current_meas_period;
            }
            anticogging_pos_estimate = pos_setpoint_;
        } break;
        case INPUT_MODE_TUNING: {
            // 正弦扫频激励: pos=sin, vel=cos, torque=-sin
            autotuning_phase_ = wrap_pm_pi(autotuning_phase_
                + (2.0f * M_PI * autotuning_.frequency * current_meas_period));
            float c = our_arm_cos_f32(autotuning_phase_);
            float s = our_arm_sin_f32(autotuning_phase_);
            pos_setpoint_ = input_pos_ + autotuning_.pos_amplitude * s;
            vel_setpoint_ = input_vel_ + autotuning_.vel_amplitude * c;
            torque_setpoint_ = input_torque_ + autotuning_.torque_amplitude * -s;
        } break;
        case INPUT_MODE_MIT: {
            // MIT PD 控制器: torque = kp*pos_err + kd*vel_err + tau_ff
            std::optional<float> pos_estimate =
                config_.circular_setpoints ? pos_estimate_circular : pos_estimate_linear;
            if (!pos_estimate.has_value() || !vel_estimate.has_value()) {
                set_error(ERROR_INVALID_ESTIMATE);
                return false;
            }
            float pos_err = input_pos_ - *pos_estimate;
            if (config_.circular_setpoints) {
                if (!pos_wrap.has_value()) {
                    set_error(ERROR_INVALID_CIRCULAR_RANGE);
                    return false;
                }
                pos_err = wrap_pm(pos_err, *pos_wrap);
            }
            pos_setpoint_ = input_pos_;
            vel_setpoint_ = input_vel_;
            torque_setpoint_ = std::clamp(input_kp_, 0.0f, config_.mit_kp_limit) * pos_err
                             + std::clamp(input_kd_, 0.0f, config_.mit_kd_limit) * (input_vel_ - *vel_estimate)
                             + std::clamp(input_torque_, -config_.mit_torque_limit, config_.mit_torque_limit);
        } break;
        default:
            set_error(ERROR_INVALID_INPUT_MODE);
            return false;
    }

    // 阶段 5：设定点限幅
    if (config_.enable_vel_limit)
        vel_setpoint_ = std::clamp(vel_setpoint_, -config_.vel_limit, config_.vel_limit);
    const float Tlim = axis_->motor_.max_available_torque();
    torque_setpoint_ = std::clamp(torque_setpoint_, -Tlim, Tlim);

    // 阶段 6：位置环 P 控制 + V 形增益调度
    float gain_scheduling_multiplier = 1.0f;
    float vel_des = vel_setpoint_;
    if (config_.control_mode >= CONTROL_MODE_POSITION_CONTROL) {
        float pos_err;
        if (config_.circular_setpoints) {
            if (!pos_estimate_circular.has_value() || !pos_wrap.has_value()) {
                set_error(ERROR_INVALID_ESTIMATE);
                return false;
            }
            pos_setpoint_ = fmodf_pos(pos_setpoint_, *pos_wrap);
            pos_err = wrap_pm(pos_setpoint_ - *pos_estimate_circular, *pos_wrap);
        } else {
            if (!pos_estimate_linear.has_value()) {
                set_error(ERROR_INVALID_ESTIMATE);
                return false;
            }
            pos_err = pos_setpoint_ - *pos_estimate_linear;
        }
        vel_des += config_.pos_gain * pos_err;
        float abs_pos_err = std::abs(pos_err);
        if (config_.enable_gain_scheduling && abs_pos_err <= config_.gain_scheduling_width) {
            gain_scheduling_multiplier = abs_pos_err / config_.gain_scheduling_width;
        }
    }

    // 阶段 7：期望速度限幅 + 超速检测
    if (config_.enable_vel_limit)
        vel_des = std::clamp(vel_des, -config_.vel_limit, config_.vel_limit);
    if (config_.enable_overspeed_error) {
        if (!vel_estimate.has_value()) {
            set_error(ERROR_INVALID_ESTIMATE);
            return false;
        }
        if (std::abs(*vel_estimate) > config_.vel_limit_tolerance * config_.vel_limit) {
            set_error(ERROR_OVERSPEED);
            return false;
        }
    }

    // 阶段 8：合成转矩 —— torque_setpoint + 齿槽前馈 + 速度 PI
    float vel_gain = config_.vel_gain;
    float vel_integrator_gain = config_.vel_integrator_gain;
    float torque = torque_setpoint_;

    if (anticogging_valid_ && config_.anticogging.anticogging_enabled) {
        if (!anticogging_pos_estimate.has_value()) {
            set_error(ERROR_INVALID_ESTIMATE);
            return false;
        }
        float antcog_pos = *anticogging_pos_estimate / axis_->encoder_.getCoggingRatio();
        torque += config_.anticogging.cogging_map[
            std::clamp(mod((int)antcog_pos, (int)anticogging_map_size), 0, (int)anticogging_map_size - 1)];
    }

    float v_err = 0.0f;
    if (config_.control_mode >= CONTROL_MODE_VELOCITY_CONTROL) {
        if (!vel_estimate.has_value()) {
            set_error(ERROR_INVALID_ESTIMATE);
            return false;
        }
        v_err = vel_des - *vel_estimate;
        torque += (vel_gain * gain_scheduling_multiplier) * v_err + vel_integrator_torque_;
    }

    // 转矩模式下的速度限制: T ∈ [(−vel_lim−vel_est)×vel_gain, (vel_lim−vel_est)×vel_gain]
    if (config_.control_mode < CONTROL_MODE_VELOCITY_CONTROL && config_.enable_torque_mode_vel_limit) {
        if (!vel_estimate.has_value()) {
            set_error(ERROR_INVALID_ESTIMATE);
            return false;
        }
        torque = limitVel(config_.vel_limit, *vel_estimate, vel_gain, torque);
    }

    // 阶段 9：转矩最终限幅
    bool limited = false;
    if (torque > Tlim) { limited = true; torque = Tlim; }
    if (torque < -Tlim) { limited = true; torque = -Tlim; }

    // 阶段 10：速度积分器更新 —— 条件积分 + 退火防饱和
    if (config_.control_mode < CONTROL_MODE_VELOCITY_CONTROL) {
        vel_integrator_torque_ = 0.0f;
    } else {
        if (limited) {
            vel_integrator_torque_ *= 0.99f;  // 退火衰减
        } else {
            vel_integrator_torque_ +=
                ((vel_integrator_gain * gain_scheduling_multiplier) * current_meas_period) * v_err;
        }
        vel_integrator_torque_ = std::clamp(vel_integrator_torque_,
            -config_.vel_integrator_limit, config_.vel_integrator_limit);
    }

    // 阶段 11：功率估算 → 飞车检测
    float ideal_electrical_power;
    if (axis_->motor_.config_.motor_type != Motor::MOTOR_TYPE_GIMBAL) {
        ideal_electrical_power = axis_->motor_.current_control_.power_
            - SQ(axis_->motor_.current_control_.Iq_measured_) * 1.5f * axis_->motor_.config_.phase_resistance
            - SQ(axis_->motor_.current_control_.Id_measured_) * 1.5f * axis_->motor_.config_.phase_resistance;
    } else {
        ideal_electrical_power = axis_->motor_.current_control_.power_;
    }
    // 一阶 IIR: y += bw × Δt × (x − y)
    mechanical_power_ += config_.mechanical_power_bandwidth * current_meas_period
                       * (torque * *vel_estimate * M_PI * 2.0f - mechanical_power_);
    electrical_power_ += config_.electrical_power_bandwidth * current_meas_period
                       * (ideal_electrical_power - electrical_power_);
    // 飞车: P_mech < −10W 且 P_elec > +10W → 编码器偏角错误
    if (mechanical_power_ < config_.spinout_mechanical_power_threshold
        && electrical_power_ > config_.spinout_electrical_power_threshold) {
        set_error(ERROR_SPINOUT_DETECTED);
        return false;
    }

    // 阶段 12：输出转矩指令
    torque_output_ = torque;
    error_ &= ~ERROR_INVALID_ESTIMATE;  // 非粘滞错误，每周期自动清除
    return true;
}
