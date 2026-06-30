
#include "odrive_main.h"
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
    last_error_time_ = odrv.n_evt_control_loop_ * current_meas_period;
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
    // ========================================================================
    // 阶段 0：采集所有传感器数据（从 InputPort 获取本周期的估计值）
    // ========================================================================
    // 每个 .present() 调用返回 std::optional<float>：
    //   - 有值：本控制周期该端口已被写入新数据
    //   - std::nullopt：本周期尚无数据（传感器未就绪/未更新）
    // 这种机制防止了上一周期的陈旧数据被误用。

    // ---- 通用控制信号源 ----
    std::optional<float> pos_estimate_linear = pos_estimate_linear_src_.present();     // 线性位置估计（编码器/PLL）
    std::optional<float> pos_estimate_circular = pos_estimate_circular_src_.present(); // 环形位置估计（如多圈旋转）
    std::optional<float> pos_wrap = pos_wrap_src_.present();                           // 环形位置的模数范围值
    std::optional<float> vel_estimate = vel_estimate_src_.present();                   // 速度估计值

    // ---- 齿槽标定专用信号源（直接从编码器，而非通过 InputPort 接线） ----
    std::optional<float> anticogging_pos_estimate = axis_->encoder_.pos_estimate_.present();
    std::optional<float> anticogging_vel_estimate = axis_->encoder_.vel_estimate_.present();

    // ========================================================================
    // 阶段 1：步进/方向 输入处理
    // ========================================================================
    // 当使用 step/dir 接口（类似步进电机控制方式）时，input_pos_ 由 steps_ 计数器
    // 反算得到，而非外部直接设置。
    if (axis_->step_dir_active_) {
        if (config_.circular_setpoints) {
            // 环形模式：steps_ 对每圈步数取模，乘以每个 step 对应的位置增量
            if (!pos_wrap.has_value()) {
                set_error(ERROR_INVALID_CIRCULAR_RANGE);
                return false;
            }
            input_pos_ = (float)(axis_->steps_ % config_.steps_per_circular_range)
                       * (*pos_wrap / (float)(config_.steps_per_circular_range));
        } else {
            // 线性模式：直接用 steps_ 除以每单位位置的步数得到位置
            input_pos_ = (float)(axis_->steps_) / (float)(config_.steps_per_circular_range);
        }
    }

    // ========================================================================
    // 阶段 2：齿槽转矩标定（若激活）
    // ========================================================================
    // 标定过程是非阻塞的 —— 每次调用只执行一步（3600 步遍历 360° 电角度）。
    // 整个标定持续约数秒，期间控制循环正常运转。
    if (config_.anticogging.calib_anticogging) {
        if (!anticogging_pos_estimate.has_value() || !anticogging_vel_estimate.has_value()) {
            set_error(ERROR_INVALID_ESTIMATE);
            return false;
        }
        // 非阻塞单步迭代：当位置/速度误差均在阈值内时，采样当前保持转矩
        anticogging_calibration(*anticogging_pos_estimate, *anticogging_vel_estimate);
    }

    // ========================================================================
    // 阶段 3：环形位置归一化
    // ========================================================================
    // 将 input_pos_ 折叠到 [0, pos_wrap) 范围内，确保设定点在环形空间中合法。
    // TODO: 二阶滤波器等模式也应支持环形位置差分量
    if (config_.circular_setpoints) {
        if (!pos_wrap.has_value()) {
            set_error(ERROR_INVALID_CIRCULAR_RANGE);
            return false;
        }
        // fmodf_pos 是 ODrive 自定义的正数取模（对负数也能正确映射到正数范围）
        input_pos_ = fmodf_pos(input_pos_, *pos_wrap);
    }

    // ========================================================================
    // 阶段 3：输入模式处理 —— 将用户输入转换为内部设定点
    // ========================================================================
    // 根据 config_.input_mode 选择不同的设定点处理策略。
    // 输出：pos_setpoint_ / vel_setpoint_ / torque_setpoint_（三者在级联控制
    // 中分别作为下一级的目标值）。
    switch (config_.input_mode) {
        // --------------------------------------------------------------------
        // INPUT_MODE_INACTIVE：不处理任何输入，设定点保持上一次的值不变。
        // 通常用于需要"冻结"当前位置/速度/转矩的场景。
        // --------------------------------------------------------------------
        case INPUT_MODE_INACTIVE: {
            // 无操作 —— 设定点保持原值
        } break;

        // --------------------------------------------------------------------
        // INPUT_MODE_PASSTHROUGH：直通模式。
        // 直接将外部输入（如 odrivetool 设置的 input_pos/input_vel/input_torque）
        // 复制到内部设定点，无任何滤波或平滑。
        // --------------------------------------------------------------------
        case INPUT_MODE_PASSTHROUGH: {
            pos_setpoint_ = input_pos_;
            vel_setpoint_ = input_vel_;
            torque_setpoint_ = input_torque_;   // 直接映射
        } break;

        // --------------------------------------------------------------------
        // INPUT_MODE_VEL_RAMP：速度斜坡模式。
        // 速度设定点以固定速率（vel_ramp_rate）向目标值递增，避免速度突变。
        // 对应的加速度前馈通过 inertia 参数转换为转矩前馈。
        // --------------------------------------------------------------------
        case INPUT_MODE_VEL_RAMP: {
            // 每个控制周期的最大速度增量（由斜坡率决定）
            float max_step_size = std::abs(current_meas_period * config_.vel_ramp_rate);
            // 到达目标所需的总变化量
            float full_step = input_vel_ - vel_setpoint_;
            // 将步长钳制在 [-max_step_size, max_step_size] 内 → 平滑斜坡
            float step = std::clamp(full_step, -max_step_size, max_step_size);

            vel_setpoint_ += step;
            // 加速度前馈：a = Δv / Δt，转矩 = a * 惯量
            torque_setpoint_ = (step / current_meas_period) * config_.inertia;
        } break;

        // --------------------------------------------------------------------
        // INPUT_MODE_TORQUE_RAMP：转矩斜坡模式。
        // 与速度斜坡类似，转矩设定点以固定速率变化，防止转矩冲击。
        // --------------------------------------------------------------------
        case INPUT_MODE_TORQUE_RAMP: {
            // 每个控制周期的最大转矩增量（由斜坡率决定）
            float max_step_size = std::abs(current_meas_period * config_.torque_ramp_rate);
            float full_step = input_torque_ - torque_setpoint_;
            float step = std::clamp(full_step, -max_step_size, max_step_size);

            torque_setpoint_ += step;
        } break;

        // --------------------------------------------------------------------
        // INPUT_MODE_POS_FILTER：二阶位置跟踪滤波器。
        // 设计为临界阻尼的二阶系统，使实际位置平滑地跟踪 input_pos_。
        //
        // 状态方程（连续域）：
        //   ẋ = v
        //   v̇ = Kp*(x_des - x) + Ki*(v_des - v)    ← 临界阻尼条件：Kp = 0.25*Ki²
        //
        // 离散化采用欧拉积分：
        //   a = Kp*Δx + Ki*Δv                        ← 期望加速度
        //   v += a * Δt                               ← 速度积分
        //   x += v * Δt                               ← 位置积分
        // --------------------------------------------------------------------
        case INPUT_MODE_POS_FILTER: {
            float delta_pos = input_pos_ - pos_setpoint_;         // 位置误差 Δx
            if (config_.circular_setpoints) {
                // 环形模式：取最短路径的误差（经 wrap_pm 处理后在 ±half_range 内）
                if (!pos_wrap.has_value()) {
                    set_error(ERROR_INVALID_CIRCULAR_RANGE);
                    return false;
                }
                delta_pos = wrap_pm(delta_pos, *pos_wrap);
            }
            float delta_vel = input_vel_ - vel_setpoint_;         // 速度误差 Δv
            // 临界阻尼 PD 反馈 → 期望加速度
            float accel = input_filter_kp_ * delta_pos            // 位置比例项
                        + input_filter_ki_ * delta_vel;           // 速度阻尼项
            torque_setpoint_ = accel * config_.inertia;           // 加速度 → 转矩前馈
            vel_setpoint_ += current_meas_period * accel;         // 速度欧拉积分
            pos_setpoint_ += current_meas_period * vel_setpoint_; // 位置欧拉积分
        } break;

        // --------------------------------------------------------------------
        // INPUT_MODE_MIRROR：轴镜像模式。
        // 从另一个轴复制位置/速度/转矩估计值，支持缩放比。
        // 典型用途：双轴同步运动（如 CNC 龙门架的两个电机）。
        // --------------------------------------------------------------------
        case INPUT_MODE_MIRROR: {
            if (config_.axis_to_mirror < AXIS_COUNT) {
                // 从被镜像轴的编码器获取本周期的估计值
                std::optional<float> other_pos = axes[config_.axis_to_mirror].encoder_.pos_estimate_.present();
                std::optional<float> other_vel = axes[config_.axis_to_mirror].encoder_.vel_estimate_.present();
                std::optional<float> other_torque = axes[config_.axis_to_mirror].controller_.torque_output_.present();

                // 安全和完备性检查：所有镜像源必须有效
                if (!other_pos.has_value() || !other_vel.has_value() || !other_torque.has_value()) {
                    set_error(ERROR_INVALID_ESTIMATE);
                    return false;
                }

                pos_setpoint_ = *other_pos * config_.mirror_ratio;          // 位置 × 镜像比例
                vel_setpoint_ = *other_vel * config_.mirror_ratio;          // 速度 × 镜像比例
                torque_setpoint_ = *other_torque * config_.torque_mirror_ratio; // 转矩 × 转矩比例
            } else {
                set_error(ERROR_INVALID_MIRROR_AXIS);
                return false;
            }
        } break;

        // --------------------------------------------------------------------
        // INPUT_MODE_TRAP_TRAJ：梯形轨迹模式。
        // 当 input_pos_ 更新时，规划一条从当前状态到目标位置的梯形速度曲线，
        // 然后在每个控制周期计算轨迹上的期望 pos/vel/acc。
        //
        // 轨迹完成时自动降级为位置控制模式（CONTROL_MODE_POSITION_CONTROL），
        // 避免梯形轨迹规划器的内部计数器溢出。
        // --------------------------------------------------------------------
        // case INPUT_MODE_MIX_CHANNELS: {
        //     // 尚未实现 —— 预留用于混合多通道输入
        // } break;
        case INPUT_MODE_TRAP_TRAJ: {
            // 检测输入位置是否发生了更新，若是则重新规划轨迹
            if (input_pos_updated_) {
                move_to_pos(input_pos_);
                input_pos_updated_ = false;
            }
            // 轨迹已结束则跳过评估（设定点保持最终位置）
            if (trajectory_done_)
                break;

            if (axis_->trap_traj_.t_ > axis_->trap_traj_.Tf_) {
                // ----- 轨迹已完成 -----
                // 切入位置控制模式，避免梯形规划器的 t_ 无限增长导致浮点精度问题
                config_.control_mode = CONTROL_MODE_POSITION_CONTROL;
                pos_setpoint_ = axis_->trap_traj_.Xf_;    // 目标终点位置
                vel_setpoint_ = 0.0f;                      // 停止
                torque_setpoint_ = 0.0f;                   // 清空转矩
                trajectory_done_ = true;
            } else {
                // ----- 轨迹执行中 -----
                // 从梯形规划器获取当前时间步的期望值（包含 pos、vel、acc）
                TrapezoidalTrajectory::Step_t traj_step = axis_->trap_traj_.eval(axis_->trap_traj_.t_);
                pos_setpoint_ = traj_step.Y;                                   // 期望位置
                vel_setpoint_ = traj_step.Yd;                                  // 期望速度
                torque_setpoint_ = traj_step.Ydd * config_.inertia;            // 期望加速度 × 惯量 = 前馈转矩
                axis_->trap_traj_.t_ += current_meas_period;                   // 推进轨迹时间
            }
            // 齿槽前馈改用位置设定点（而非位置估计值），在轨迹运动中更平滑
            anticogging_pos_estimate = pos_setpoint_;
        } break;

        // --------------------------------------------------------------------
        // INPUT_MODE_TUNING：系统辨识 / 自整定模式。
        // 在设定点上叠加固定频率的正弦激励信号，用于频域分析。
        //
        // 位置用 sin，速度用 cos，转矩用 -sin（相位对齐：sin 的加速度是 cos，
        // cos 的加速度是 -sin）。
        // --------------------------------------------------------------------
        case INPUT_MODE_TUNING: {
            // 更新正弦激励的相位角（按设定频率累积）
            // wrap_pm_pi 将相位包裹在 [-π, π] 范围内，防止浮点精度漂移
            autotuning_phase_ = wrap_pm_pi(autotuning_phase_
                + (2.0f * M_PI * autotuning_.frequency * current_meas_period));
            float c = our_arm_cos_f32(autotuning_phase_);  // cos(θ)
            float s = our_arm_sin_f32(autotuning_phase_);  // sin(θ)
            pos_setpoint_ = input_pos_ + autotuning_.pos_amplitude * s;       // 位置 = 基值 + A*sin(θ)
            vel_setpoint_ = input_vel_ + autotuning_.vel_amplitude * c;       // 速度 = 基值 + A*cos(θ)
            torque_setpoint_ = input_torque_ + autotuning_.torque_amplitude * -s; // 转矩 = 基值 + A*(-sin(θ))
        } break;


        case INPUT_MODE_MIT: {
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

            float vel_err = input_vel_ - *vel_estimate;

            float kp = std::clamp(input_kp_, 0.0f, config_.mit_kp_limit);
            float kd = std::clamp(input_kd_, 0.0f, config_.mit_kd_limit);
            float tau_ff = std::clamp(input_torque_, -config_.mit_torque_limit, config_.mit_torque_limit);

            pos_setpoint_ = input_pos_;
            vel_setpoint_ = input_vel_;
            torque_setpoint_ = kp * pos_err + kd * vel_err + tau_ff;
        } break;
        // --------------------------------------------------------------------
        // 未知输入模式 → 报错
        // --------------------------------------------------------------------
        default: {
            set_error(ERROR_INVALID_INPUT_MODE);
            return false;
        }

    }

    // ========================================================================
    // 阶段 4：设定点安全限幅（永远不让设定点超出机械/电气限制）
    // ========================================================================
    // 速度设定点限幅
    if (config_.enable_vel_limit) {
        vel_setpoint_ = std::clamp(vel_setpoint_, -config_.vel_limit, config_.vel_limit);
    }
    // 转矩设定点限幅 —— 使用电机当前能提供的最大转矩（考虑母线电压降额）
    const float Tlim = axis_->motor_.max_available_torque();
    torque_setpoint_ = std::clamp(torque_setpoint_, -Tlim, Tlim);

    // ========================================================================
    // 阶段 5：位置控制 —— P 控制器 + V 形增益调度
    // ========================================================================
    // 位置环输出叠加到速度期望值上（级联结构）：
    //   vel_des = vel_setpoint_ + pos_gain * pos_err
    //
    // V 形增益调度：当位置误差很小时（< gain_scheduling_width），
    // 速度环增益按比例缩小，使系统在小误差下更加"柔软"，减少极限环振荡。
    //
    // TODO: 决定此处使用编码器位置还是 PLL 位置估计
    float gain_scheduling_multiplier = 1.0f;   // 默认：无增益衰减
    float vel_des = vel_setpoint_;              // 速度环的期望输入（由速度设定点 + 位置环输出组成）

    if (config_.control_mode >= CONTROL_MODE_POSITION_CONTROL) {
        float pos_err;  // 位置误差

        if (config_.circular_setpoints) {
            // ---- 环形位置模式（如无限制旋转轴） ----
            if (!pos_estimate_circular.has_value() || !pos_wrap.has_value()) {
                set_error(ERROR_INVALID_ESTIMATE);
                return false;
            }
            // 防止位置设定点漂移出环形范围
            pos_setpoint_ = fmodf_pos(pos_setpoint_, *pos_wrap);
            // 计算环形最短路径误差（取 ±half_range 内的差值）
            pos_err = pos_setpoint_ - *pos_estimate_circular;
            pos_err = wrap_pm(pos_err, *pos_wrap);
        } else {
            // ---- 线性位置模式 ----
            if (!pos_estimate_linear.has_value()) {
                set_error(ERROR_INVALID_ESTIMATE);
                return false;
            }
            pos_err = pos_setpoint_ - *pos_estimate_linear;
        }

        // 位置环 P 控制：位置误差 → 期望速度增量
        vel_des += config_.pos_gain * pos_err;

        // V 形增益调度：误差在调度宽度内时，按比例缩小速度环增益
        // 增益从 0（误差=0）线性上升到 1（误差 ≥ width）
        float abs_pos_err = std::abs(pos_err);
        if (config_.enable_gain_scheduling && abs_pos_err <= config_.gain_scheduling_width) {
            gain_scheduling_multiplier = abs_pos_err / config_.gain_scheduling_width;
        }
    }

    // ========================================================================
    // 阶段 6：期望速度限幅
    // ========================================================================
    // 注意 vel_des 已经包含了位置环的输出项，需要对合成后的结果限幅
    float vel_lim = config_.vel_limit;
    if (config_.enable_vel_limit) {
        vel_des = std::clamp(vel_des, -vel_lim, vel_lim);
    }

    // ========================================================================
    // 阶段 7：超速故障检测
    // ========================================================================
    // 检测放在控制器层（而非编码器层）是为了与 vel_limit 在同一个模块中，
    // 保持代码的内聚性（与 vel_lim 的配合更直观）。
    if (config_.enable_overspeed_error) {  // 设为 0.0f 可禁用此检测
        if (!vel_estimate.has_value()) {
            set_error(ERROR_INVALID_ESTIMATE);
            return false;
        }
        // 实际速度超过限制的 tolerance 倍 → 触发超速错误
        if (std::abs(*vel_estimate) > config_.vel_limit_tolerance * vel_lim) {
            set_error(ERROR_OVERSPEED);
            return false;
        }
    }

    // ========================================================================
    // 阶段 8：ACIM（交流感应电机）增益调度
    // ========================================================================
    // 感应电机的转矩-电流增益随转子磁链变化，因此速度环增益需要除以
    // 有效磁链来实现"每单位转矩"的控制。最小磁链钳制防止弱磁区增益爆炸。
    //
    // TODO: 改为在转矩单位下工作，则无需此调度。（同时也要对积分值做单位缩放）
    float vel_gain = config_.vel_gain;                       // 速度比例增益
    float vel_integrator_gain = config_.vel_integrator_gain; // 速度积分增益
    if (axis_->motor_.config_.motor_type == Motor::MOTOR_TYPE_ACIM) {
        float effective_flux = axis_->acim_estimator_.rotor_flux_;      // 当前转子磁链估计
        float minflux = axis_->motor_.config_.acim_gain_min_flux;       // 最小磁链阈值
        // 防止磁链过小导致增益爆炸（保持符号，用 copysignf）
        if (std::abs(effective_flux) < minflux)
            effective_flux = std::copysignf(minflux, effective_flux);
        vel_gain /= effective_flux;              // 比例增益 ÷ 磁链 → 单位转矩增益
        vel_integrator_gain /= effective_flux;   // 积分增益同步缩放
    }

    // ========================================================================
    // 阶段 9：齿槽转矩前馈补偿
    // ========================================================================
    // 标定完成后，查表获取当前电角度位置的齿槽补偿值，直接加到转矩指令上。
    // mod(..., 3600) 将负角度正确映射为 0~3599 的查表索引。
    float torque = torque_setpoint_;  // 累积转矩指令（后续各环逐层叠加）

    if (anticogging_valid_ && config_.anticogging.anticogging_enabled) {
        if (!anticogging_pos_estimate.has_value()) {
            set_error(ERROR_INVALID_ESTIMATE);
            return false;
        }
        // 将物理位置缩放为齿槽查表角度（除以齿槽比）
        float anticogging_pos = *anticogging_pos_estimate / axis_->encoder_.getCoggingRatio();
        // 查表并累加齿槽补偿转矩
        torque += config_.anticogging.cogging_map[
            std::clamp(mod((int)anticogging_pos, (int)anticogging_map_size),
                       0,
                       (int)anticogging_map_size - 1)];
    }

    // ========================================================================
    // 阶段 10：速度控制 —— PI 控制器
    // ========================================================================
    // 速度环是内环，输出叠加到转矩指令上。
    // 公式：torque += vel_gain * v_err + vel_integrator_torque_
    //
    // v_err 在 if 外声明，以便后续积分器使用。
    float v_err = 0.0f;

    if (config_.control_mode >= CONTROL_MODE_VELOCITY_CONTROL) {
        if (!vel_estimate.has_value()) {
            set_error(ERROR_INVALID_ESTIMATE);
            return false;
        }

        // 速度误差 = 期望速度（含位置环输出） - 实际速度估计
        v_err = vel_des - *vel_estimate;
        // 比例项（含增益调度系数）
        torque += (vel_gain * gain_scheduling_multiplier) * v_err;
        // 积分项（在限幅之前累加，限幅后会退火/清零）
        torque += vel_integrator_torque_;
    }

    // --------------------------------------------------------------------
    // 转矩模式下的速度限制（可选）
    // --------------------------------------------------------------------
    // 当工作于纯转矩模式（无速度环）但希望限制最高速度时使用。
    // limitVel 将转矩钳制在 [Tmin, Tmax] 内，其中：
    //   Tmax = (vel_limit - vel_estimate) * vel_gain
    //   Tmin = (-vel_limit - vel_estimate) * vel_gain
    if (config_.control_mode < CONTROL_MODE_VELOCITY_CONTROL && config_.enable_torque_mode_vel_limit) {
        if (!vel_estimate.has_value()) {
            set_error(ERROR_INVALID_ESTIMATE);
            return false;
        }
        torque = limitVel(config_.vel_limit, *vel_estimate, vel_gain, torque);
    }

    // ========================================================================
    // 阶段 11：转矩最终限幅
    // ========================================================================
    // 对合成后的转矩（设定点 + 位置环 + 速度环 + 齿槽前馈）做最终钳制。
    // limited 标志影响后续积分器的行为（积分退火）。
    bool limited = false;
    if (torque > Tlim) {
        limited = true;
        torque = Tlim;
    }
    if (torque < -Tlim) {
        limited = true;
        torque = -Tlim;
    }

    // ========================================================================
    // 阶段 12：速度积分器更新 —— 条件积分 + 退火 + 防饱和
    // ========================================================================
    // 积分器的行为取决于当前控制模式和限幅状态：
    //
    //   - 非速度模式：积分清零（积分器不工作）
    //   - 速度模式 + 未限幅：正常积分  I += Ki * v_err * Δt
    //   - 速度模式 + 已限幅：退火  I *= 0.99（逐步减弱积分，防止饱和）
    //
    // 最后积分值钳制在 [-vel_integrator_limit, vel_integrator_limit]。
    if (config_.control_mode < CONTROL_MODE_VELOCITY_CONTROL) {
        // 不在速度模式 → 积分器归零
        vel_integrator_torque_ = 0.0f;
    } else {
        if (limited) {
            // 转矩已达极限 → 积分退火衰减（TODO: 衰减因子应可配置）
            vel_integrator_torque_ *= 0.99f;
        } else {
            // 正常积分：I += Ki * v_err * Δt（含增益调度系数）
            vel_integrator_torque_ +=
                ((vel_integrator_gain * gain_scheduling_multiplier) * current_meas_period) * v_err;
        }
        // 积分值钳制 —— 经典的条件积分防饱和策略
        vel_integrator_torque_ = std::clamp(vel_integrator_torque_,
            -config_.vel_integrator_limit, config_.vel_integrator_limit);
    }

    // ========================================================================
    // 阶段 13：功率估算 —— 一阶低通滤波
    // ========================================================================
    // 机械功率：P_mech = torque × vel （一阶 IIR 滤波）
    // 电气功率：P_elec = P_input - I²R 损耗（扣除铜损后的理想电功率）
    //
    // 滤波带宽由 mechanical_power_bandwidth / electrical_power_bandwidth 配置。
    float ideal_electrical_power = 0.0f;
    if (axis_->motor_.config_.motor_type != Motor::MOTOR_TYPE_GIMBAL) {
        // 非云台电机：从测量的电功率中扣除铜损（I²R）
        // P_elec = P_measured - 1.5 * (Iq² + Id²) * phase_resistance
        ideal_electrical_power = axis_->motor_.current_control_.power_
            - SQ(axis_->motor_.current_control_.Iq_measured_) * 1.5f * axis_->motor_.config_.phase_resistance
            - SQ(axis_->motor_.current_control_.Id_measured_) * 1.5f * axis_->motor_.config_.phase_resistance;
    } else {
        // 云台电机（通常小功率）：直接用测得的电功率
        ideal_electrical_power = axis_->motor_.current_control_.power_;
    }
    // 一阶低通滤波：y[k] = y[k-1] + bw * Δt * (x[k] - y[k-1])
    mechanical_power_ += config_.mechanical_power_bandwidth * current_meas_period
                       * (torque * *vel_estimate * M_PI * 2.0f - mechanical_power_);  // 2π 转每秒弧度转换
    electrical_power_ += config_.electrical_power_bandwidth * current_meas_period
                       * (ideal_electrical_power - electrical_power_);

    // ========================================================================
    // 阶段 14：飞车（Spinout）检测
    // ========================================================================
    // 飞车判定：机械功率为负（制动）但电气功率为正（消耗功率）。
    // 物理上不一致 → 说明控制器试图制动但转矩方向错误。
    // 最常见原因：编码器偏移角标定错误（差 180° 电角度）。
    //
    // 机械功率 < spinout_mechanical_power_threshold（如 -10W）
    // 电气功率 > spinout_electrical_power_threshold（如 +50W）
    // 两者同时满足 → 触发飞车保护
    if (mechanical_power_ < config_.spinout_mechanical_power_threshold
        && electrical_power_ > config_.spinout_electrical_power_threshold) {
        set_error(ERROR_SPINOUT_DETECTED);
        return false;
    }

    // ========================================================================
    // 阶段 15：输出最终转矩指令
    // ========================================================================
    torque_output_ = torque;  // 写入 OutputPort，供 FOC 电流控制使用

    // --------------------------------------------------------------------
    // 清除 INVALID_ESTIMATE 错误标志（非粘滞）
    // --------------------------------------------------------------------
    // TODO: 这与其他粘滞错误不一致。但若将 INVALID_ESTIMATE 设为粘滞，
    // 则正常的 电机标定 + 编码器标定 序列会在控制器中留下错误状态，
    // 对用户造成困扰。因此每周期自动清除。
    error_ &= ~ERROR_INVALID_ESTIMATE;
    return true;
}
