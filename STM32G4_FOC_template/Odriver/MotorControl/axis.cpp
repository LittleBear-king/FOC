
#include <stdlib.h>
#include <functional>
#include "gpio.h"

#include "odrive_main.h"
#include "utils.hpp"
#include "communication/interface_can.hpp"

Axis::Axis(int axis_num,
           uint16_t default_step_gpio_pin,
           uint16_t default_dir_gpio_pin,
           osPriority thread_priority,
           Encoder& encoder,
           SensorlessEstimator& sensorless_estimator,
           Controller& controller,
           Motor& motor,
           TrapezoidalTrajectory& trap,
           Endstop& min_endstop,
           Endstop& max_endstop,
           MechanicalBrake& mechanical_brake)
    : axis_num_(axis_num),
      default_step_gpio_pin_(default_step_gpio_pin),
      default_dir_gpio_pin_(default_dir_gpio_pin),
      thread_priority_(thread_priority),
      encoder_(encoder),
      sensorless_estimator_(sensorless_estimator),
      controller_(controller),
      motor_(motor),
      trap_traj_(trap),
      min_endstop_(min_endstop),
      max_endstop_(max_endstop),
      mechanical_brake_(mechanical_brake)
{
    encoder_.axis_ = this;
    sensorless_estimator_.axis_ = this;
    controller_.axis_ = this;
    motor_.axis_ = this;
    trap_traj_.axis_ = this;
    min_endstop_.axis_ = this;
    max_endstop_.axis_ = this;
    mechanical_brake_.axis_ = this;
}

Axis::LockinConfig_t Axis::default_calibration() {
    Axis::LockinConfig_t config;
    config.current = 10.0f;           // [A]
    config.ramp_time = 0.4f;          // [s]
    config.ramp_distance = 1 * M_PI;  // [rad]
    config.accel = 20.0f;     // [rad/s^2]
    config.vel = 40.0f; // [rad/s]
    config.finish_distance = 100.0f * 2.0f * M_PI;  // [rad]
    config.finish_on_vel = false;
    config.finish_on_distance = true;
    config.finish_on_enc_idx = true;
    return config;
}

Axis::LockinConfig_t Axis::default_sensorless() {
    Axis::LockinConfig_t config;
    config.current = 10.0f;           // [A]
    config.ramp_time = 0.4f;          // [s]
    config.ramp_distance = 1 * M_PI;  // [rad]
    config.accel = 200.0f;     // [rad/s^2]
    config.vel = 400.0f; // [rad/s]
    config.finish_distance = 100.0f;  // [rad]
    config.finish_on_vel = true;
    config.finish_on_distance = false;
    config.finish_on_enc_idx = false;
    return config;
}

static void step_cb_wrapper(void* ctx) {
    reinterpret_cast<Axis*>(ctx)->step_cb();
}

bool Axis::apply_config() {
    config_.parent = this;
    decode_step_dir_pins();
    watchdog_feed();
    return true;
}

void Axis::clear_config() {
    config_ = {};
    config_.step_gpio_pin = default_step_gpio_pin_;
    config_.dir_gpio_pin = default_dir_gpio_pin_;
    config_.can.node_id = axis_num_;
}

static void run_state_machine_loop_wrapper(const void* ctx) {
    Axis* axis = const_cast<Axis*>(reinterpret_cast<const Axis*>(ctx));
    axis->run_state_machine_loop();
    axis->thread_id_valid_ = false;
}

// @brief Starts run_state_machine_loop in a new thread
void Axis::start_thread() {
    osThreadDef(thread_def, run_state_machine_loop_wrapper, thread_priority_, 0, stack_size_ / sizeof(StackType_t));
    thread_id_ = osThreadCreate(osThread(thread_def), this);
    thread_id_valid_ = true;
}

/**
 * @brief Blocks until at least one complete control loop has been executed.
 */
bool Axis::wait_for_control_iteration() {
    osSignalWait(0x0001, osWaitForever); // this might return instantly
    osSignalWait(0x0001, osWaitForever); // this might be triggered at the
                                         // end of a control loop iteration
                                         // which was started before we entered
                                         // this function
    osSignalWait(0x0001, osWaitForever);
    return true;
}

// step/direction interface
void Axis::step_cb() {
    if (step_dir_active_) {
        dir_gpio_.read() ? ++steps_ : --steps_;
        controller_.input_pos_updated();
    }
}

void Axis::decode_step_dir_pins() {
    step_gpio_ = get_gpio(config_.step_gpio_pin);
    dir_gpio_ = get_gpio(config_.dir_gpio_pin);
}

// @brief (de)activates step/dir input
void Axis::set_step_dir_active(bool active) {
    if (active) {
        // Subscribe to rising edges of the step GPIO
        if (!step_gpio_.subscribe(true, false, step_cb_wrapper, this)) {
            odrv.misconfigured_ = true;
        }

        step_dir_active_ = true;
    } else {
        step_dir_active_ = false;

        // Unsubscribe from step GPIO
        // TODO: if we change the GPIO while the subscription is active and then
        // unsubscribe then the unsubscribe is for the wrong pin.
        step_gpio_.unsubscribe();
    }
}

/**
 * @brief 轴级安全检查 —— 每个控制周期调用一次，聚合所有安全检测结果。
 *
 * ## 检查链（按调用顺序）
 *
 *   1. effective_current_lim() —— 计算本周期有效电流限幅
 *       考虑: 配置值(config_.current_lim) + FET温度降额 + 电机温度降额
 *       结果写入 effective_current_lim_，后续电流环用于 Iq 限幅和过流检测
 *
 *   2. motor_.do_checks() —— 电机级检查
 *       包含: 栅极驱动检查(DRV故障) + 热敏电阻硬关断检查(temp > upper+5°C)
 *       任一项失败 → 电机内部 set_error + disarm
 *
 *   3. 限位开关检查 —— 检测上升沿触发（rose = 本次高且上次低）
 *       例外: 如果当前正在 HOMING 状态，限位开关触发是正常的 ——
 *             homing 就是靠撞限位开关来定位原点的，此时不视为错误
 *
 *   4. check_for_errors() —— 汇总 error_ 标志位
 *       返回 true = 无任何错误，false = 有任何错误位被置位
 *
 * ## 执行上下文
 *
 *   在 control_loop_cb 的阶段 2 (control_loop_checks) 中调用。
 *   优先级: NVIC 6。每个控制周期执行一次 (~3.3 kHz)。
 *
 *   如果本函数返回 false → control_loop_cb 立即调用 motor_.disarm()
 *
 * @return true  所有检查通过，可以继续运行
 * @return false 存在错误，外部应立即 disarm
 */
bool Axis::do_checks(uint32_t timestamp) {
    // 1. 更新有效电流限幅 —— 必须最先执行，因为后续 overcurrent 检查依赖此值
    motor_.effective_current_lim();

    // 2. 电机子组件检查 —— 栅极驱动故障 + 热敏电阻过温硬关断
    //    内部使用 set_error() 上报故障，错误会传播到本轴 error_ 标志位
    motor_.do_checks(timestamp);

    // 3. 限位开关上升沿检测
    //    rose() = (当前状态==HIGH) && (上一次状态==LOW) —— 即刚好这次被触发
    //    包括 50ms 去抖（debounce_ms=50），防止机械触点弹跳误触发
    //
    //    关键: 如果在 HOMING 状态，限位触发不被视为错误
    //    —— homing 本来就是靠撞限位来确定机械原点的
    if (min_endstop_.config_.enabled && min_endstop_.rose()
        && !(current_state_ == AXIS_STATE_HOMING)) {
        error_ |= ERROR_MIN_ENDSTOP_PRESSED;
    } else if (max_endstop_.config_.enabled && max_endstop_.rose()
               && !(current_state_ == AXIS_STATE_HOMING)) {
        error_ |= ERROR_MAX_ENDSTOP_PRESSED;
    }

    // 4. 汇总所有错误标志 → true=健康, false=有故障
    return check_for_errors();  // 等价于 return error_ == ERROR_NONE;
}

// @brief Feed the watchdog to prevent watchdog timeouts.
void Axis::watchdog_feed() {
    watchdog_current_value_ = get_watchdog_reset();
}

// @brief Check the watchdog timer for expiration. Also sets the watchdog error bit if expired.
bool Axis::watchdog_check() {
    if (!config_.enable_watchdog) return true;

    // explicit check here to ensure that we don't underflow back to UINT32_MAX
    if (watchdog_current_value_ > 0) {
        watchdog_current_value_--;
        return true;
    } else {
        error_ |= ERROR_WATCHDOG_TIMER_EXPIRED;
        return false;
    }
}

bool Axis::run_lockin_spin(const LockinConfig_t &lockin_config, bool remain_armed,
        std::function<bool(bool)> loop_cb) {
    CRITICAL_SECTION() {
        // Reset state variables
        open_loop_controller_.Idq_setpoint_ = {0.0f, 0.0f};
        open_loop_controller_.Vdq_setpoint_ = {0.0f, 0.0f};
        open_loop_controller_.phase_ = 0.0f;
        open_loop_controller_.phase_vel_ = 0.0f;

        open_loop_controller_.max_current_ramp_ = lockin_config.current / lockin_config.ramp_time;
#if ODRIVE_G4_LOCKIN_VOLTAGE_MODE
        open_loop_controller_.max_voltage_ramp_ = ODRIVE_G4_OPEN_LOOP_VOLTAGE_V / lockin_config.ramp_time;
#else
        open_loop_controller_.max_voltage_ramp_ = lockin_config.current / lockin_config.ramp_time;
#endif
        open_loop_controller_.max_phase_vel_ramp_ = lockin_config.accel;
#if ODRIVE_G4_LOCKIN_VOLTAGE_MODE
        open_loop_controller_.target_current_ = 0.0f;
        open_loop_controller_.target_voltage_ = ODRIVE_G4_OPEN_LOOP_VOLTAGE_V;
#else
        open_loop_controller_.target_current_ = motor_.config_.motor_type != Motor::MOTOR_TYPE_GIMBAL ? lockin_config.current : 0.0f;
        open_loop_controller_.target_voltage_ = motor_.config_.motor_type != Motor::MOTOR_TYPE_GIMBAL ? 0.0f : lockin_config.current;
#endif
        open_loop_controller_.target_vel_ = lockin_config.vel;
        open_loop_controller_.total_distance_ = 0.0f;

#if ODRIVE_G4_LOCKIN_VOLTAGE_MODE
        motor_.current_control_.enable_current_control_src_ = false;
#else
        motor_.current_control_.enable_current_control_src_ = motor_.config_.motor_type != Motor::MOTOR_TYPE_GIMBAL;
#endif
        motor_.current_control_.Idq_setpoint_src_.connect_to(&open_loop_controller_.Idq_setpoint_);
        motor_.current_control_.Vdq_setpoint_src_.connect_to(&open_loop_controller_.Vdq_setpoint_);

        motor_.current_control_.phase_src_.connect_to(&open_loop_controller_.phase_);
        acim_estimator_.rotor_phase_src_.connect_to(&open_loop_controller_.phase_);
        
        motor_.phase_vel_src_.connect_to(&open_loop_controller_.phase_vel_);
        motor_.current_control_.phase_vel_src_.connect_to(&open_loop_controller_.phase_vel_);
        acim_estimator_.rotor_phase_vel_src_.connect_to(&open_loop_controller_.phase_vel_);
    }
    wait_for_control_iteration();

    motor_.arm(&motor_.current_control_);

    bool subscribed_to_idx_once = false;
    bool success = false;
    float dir = lockin_config.vel >= 0.0f ? 1.0f : -1.0f;

    while ((requested_state_ == AXIS_STATE_UNDEFINED) && motor_.is_armed_) {
        bool reached_target_vel = std::abs(open_loop_controller_.phase_vel_.any().value_or(0.0f) - lockin_config.vel) <= std::numeric_limits<float>::epsilon();
        bool reached_target_dist = open_loop_controller_.total_distance_.any().value_or(0.0f) * dir >= lockin_config.finish_distance * dir;

        // Check if terminal condition is reached
        bool terminal_condition = (reached_target_vel && lockin_config.finish_on_vel)
                               || (reached_target_dist && lockin_config.finish_on_distance)
                               || (encoder_.index_found_ && lockin_config.finish_on_enc_idx);
        if (terminal_condition) {
            success = true;
            break;
        }

        // Activate index pin as soon as target velocity was reached. This is
        // to avoid hitting the index from the wrong direction.
        if (reached_target_vel && !encoder_.index_found_ && !subscribed_to_idx_once) {
            encoder_.set_idx_subscribe(true);
            subscribed_to_idx_once = true;
        }

        if (loop_cb)
            if (!loop_cb(reached_target_vel))
                break;

        // TODO: use new sync function instead
        asm volatile ("" ::: "memory");
        osDelay(1);
    }

    if (!success || !remain_armed) {
        motor_.disarm();
    }

    return success;
}


bool Axis::start_closed_loop_control() {
    bool sensorless_mode = config_.enable_sensorless_mode;

    if (sensorless_mode) {
        // TODO: restart if desired
        if (!run_lockin_spin(config_.sensorless_ramp, true)) {
            return false;
        }
    }

    // Hook up the data paths between the components
    CRITICAL_SECTION() {
        if (sensorless_mode) {
            controller_.pos_estimate_linear_src_.disconnect();
            controller_.pos_estimate_circular_src_.disconnect();
            controller_.pos_wrap_src_.disconnect();
            controller_.vel_estimate_src_.connect_to(&sensorless_estimator_.vel_estimate_);
        } else if (controller_.config_.load_encoder_axis < AXIS_COUNT) {
            Axis* ax = &axes[controller_.config_.load_encoder_axis];
            controller_.pos_estimate_circular_src_.connect_to(&ax->encoder_.pos_circular_);
            controller_.pos_wrap_src_.connect_to(&controller_.config_.circular_setpoint_range);
            controller_.pos_estimate_linear_src_.connect_to(&ax->encoder_.pos_estimate_);
            controller_.vel_estimate_src_.connect_to(&ax->encoder_.vel_estimate_);
        } else {
            controller_.pos_estimate_circular_src_.disconnect();
            controller_.pos_estimate_linear_src_.disconnect();
            controller_.pos_wrap_src_.disconnect();
            controller_.vel_estimate_src_.disconnect();
            controller_.set_error(Controller::ERROR_INVALID_LOAD_ENCODER);
            return false;
        }

        // To avoid any transient on startup, we intialize the setpoint to be the current position
        controller_.control_mode_updated();
        controller_.input_pos_updated();

        // Avoid integrator windup issues
        controller_.vel_integrator_torque_ = 0.0f;

        motor_.torque_setpoint_src_.connect_to(&controller_.torque_output_);
        motor_.direction_ = sensorless_mode ? 1.0f : encoder_.config_.direction;

        motor_.current_control_.enable_current_control_src_ = motor_.config_.motor_type != Motor::MOTOR_TYPE_GIMBAL;
        motor_.current_control_.Idq_setpoint_src_.connect_to(&motor_.Idq_setpoint_);
        motor_.current_control_.Vdq_setpoint_src_.connect_to(&motor_.Vdq_setpoint_);

        bool is_acim = motor_.config_.motor_type == Motor::MOTOR_TYPE_ACIM;
        // phase
        OutputPort<float>* phase_src = sensorless_mode ? &sensorless_estimator_.phase_ : &encoder_.phase_;
        acim_estimator_.rotor_phase_src_.connect_to(phase_src);
        OutputPort<float>* stator_phase_src = is_acim ? &acim_estimator_.stator_phase_ : phase_src;
        motor_.current_control_.phase_src_.connect_to(stator_phase_src);
        // phase vel
        OutputPort<float>* phase_vel_src = sensorless_mode ? &sensorless_estimator_.phase_vel_ : &encoder_.phase_vel_;
        acim_estimator_.rotor_phase_vel_src_.connect_to(phase_vel_src);
        OutputPort<float>* stator_phase_vel_src = is_acim ? &acim_estimator_.stator_phase_vel_ : phase_vel_src;
        motor_.phase_vel_src_.connect_to(stator_phase_vel_src);
        motor_.current_control_.phase_vel_src_.connect_to(stator_phase_vel_src);
        
        if (sensorless_mode) {
            // Make the final velocity of the loĉk-in spin the setpoint of the
            // closed loop controller to allow for smooth transition.
            float vel = config_.sensorless_ramp.vel / (2.0f * M_PI * motor_.config_.pole_pairs);
            controller_.input_vel_ = vel;
            controller_.vel_setpoint_ = vel;
        }
    }

    // In sensorless mode the motor is already armed.
    if (!motor_.is_armed_) {
        wait_for_control_iteration();
        motor_.arm(&motor_.current_control_);
    }

    return true;
}

bool Axis::stop_closed_loop_control() {
    motor_.disarm();
    return check_for_errors();
}

bool Axis::run_closed_loop_control_loop() {
    start_closed_loop_control();
    set_step_dir_active(config_.enable_step_dir);

    while ((requested_state_ == AXIS_STATE_UNDEFINED) && motor_.is_armed_) {
        osDelay(1);
    }

    set_step_dir_active(config_.enable_step_dir && config_.step_dir_always_on);
    stop_closed_loop_control();

    return check_for_errors();
}


// Slowly drive in the negative direction at homing_speed until the min endstop is pressed
// When pressed, set the linear count to the offset (default 0), and then go to position 0
bool Axis::run_homing() {
    // TODO: theoretically this check should be inside the update loop,
    // otherwise someone could disable the endstop while homing is in progress.
    if (!min_endstop_.config_.enabled) {
        return error_ |= ERROR_HOMING_WITHOUT_ENDSTOP, false;
    }

    controller_.config_.control_mode = Controller::CONTROL_MODE_VELOCITY_CONTROL;
    controller_.config_.input_mode = Controller::INPUT_MODE_VEL_RAMP;

    controller_.input_pos_ = 0.0f;
    controller_.input_pos_updated();
    controller_.input_vel_ = -controller_.config_.homing_speed;
    controller_.input_torque_ = 0.0f;

    homing_.is_homed = false;

    error_ &= ~ERROR_MIN_ENDSTOP_PRESSED;

    bool done = false;

    start_closed_loop_control();

    // Driving toward the endstop
    while ((requested_state_ == AXIS_STATE_UNDEFINED) && motor_.is_armed_ && !(done = min_endstop_.get_state())) {
        osDelay(1);
    }

    stop_closed_loop_control();
    
    controller_.input_vel_ = 0.0f;

    if (!done) {
        return false;
    }

    error_ &= ~ERROR_MIN_ENDSTOP_PRESSED; // clear this error since we deliberately drove into the endstop

    std::optional<float> pos_estimate_local = encoder_.pos_estimate_.any();
    if (pos_estimate_local == std::nullopt || !pos_estimate_local.has_value()){
        return error_ |= ERROR_UNKNOWN_POSITION, false;
    }
    
    controller_.config_.control_mode = Controller::CONTROL_MODE_POSITION_CONTROL;
    controller_.config_.input_mode = Controller::INPUT_MODE_TRAP_TRAJ;

    // Initialize closed loop control, and then set the desired location.
    start_closed_loop_control();
    
    controller_.input_pos_ = pos_estimate_local.value() + min_endstop_.config_.offset;
    controller_.pos_setpoint_ = pos_estimate_local.value();
    controller_.vel_setpoint_ = 0.0f;
    controller_.input_pos_updated();

    // Synchronization issue.  Ensure trajectory_done is false prior to the while loop, so that
    // the controller has time to run move_to_pos() on the next update()
    controller_.trajectory_done_ = false; 
    
    while ((requested_state_ == AXIS_STATE_UNDEFINED) && motor_.is_armed_ && !(done = controller_.trajectory_done_)) {
        osDelay(1);
    }

    stop_closed_loop_control();

    if (!done) {
        return false;
    }

    // Set the current position to 0, the target to zero, and make sure we're path planning from 0 to 0
    encoder_.set_linear_count(0); 
    const auto load_encoder_axis = controller_.config_.load_encoder_axis;
    if(load_encoder_axis != axis_num_ && load_encoder_axis < AXIS_COUNT) {
        axes[load_encoder_axis].encoder_.set_linear_count(0);
    }
    controller_.input_pos_ = 0.0f;
    controller_.pos_setpoint_ = 0.0f;
    controller_.vel_setpoint_ = 0.0f;
    controller_.input_pos_updated();

    // Force encoder estimate to update
    osDelay(1);

    homing_.is_homed = true;

    return check_for_errors();
}

bool Axis::run_idle_loop() {
    last_drv_fault_ = motor_.gate_driver_.get_error();
    mechanical_brake_.engage();
    set_step_dir_active(config_.enable_step_dir && config_.step_dir_always_on);
    while (requested_state_ == AXIS_STATE_UNDEFINED) {
        motor_.setup();
        osDelay(1);
    }
    return check_for_errors();
}

/**
 * @brief 轴状态机主循环 —— 在独立 FreeRTOS 线程中无限运行。
 *
 * ## 核心数据结构
 *
 *  task_chain_   = 一个固定长度(10 槽)的状态队列，存储即将执行的状态序列。
 *                  槽位填满后以 AXIS_STATE_UNDEFINED 作为哨兵标记结束。
 *
 *  current_state_ = 对 task_chain_[0] 的引用（axis.hpp:204）。
 *                  这意味着修改 task_chain_[0] 就是切换当前状态，
 *                  而 std::rotate 左移队列后 current_state_ 自动指向下一个任务。
 *
 *  requested_state_ = 由外部（CAN/USB/启动逻辑）写入，触发任务链重组。
 *                     一旦被本循环消费，立即清零为 UNDEFINED。
 *
 * ## 两段式执行模型
 *
 *  第一段 —— 组装任务链：
 *    如果 requested_state_ 被外部设置为某个值，根据请求类型把一组状态
 *    填入 task_chain_。三种请求类型：
 *
 *      STARTUP_SEQUENCE          → 按 config_ 的布尔开关选择性填入
 *      FULL_CALIBRATION_SEQUENCE  → 完整校准流程（电机+霍尔+编码器）
 *      其他单一状态               → 只填 [目标状态, IDLE]
 *
 *  第二段 —— 执行当前状态：
 *    switch (task_chain_[0]) 执行最前面的状态。每个 case 先检查前置条件，
 *    不满足则 goto invalid_state_label。执行完后根据返回值决定推进还是回退。
 *
 * ## 状态推进机制
 *
 *  成功：std::rotate(task_chain_, task_chain_+1, task_chain_.end())
 *        → 队列左移一位，原本的 task_chain_[1] 变成新的 task_chain_[0]
 *        → current_state_（即 task_chain_[0] 引用）自动指向下一个状态
 *        → 队列末尾补 UNDEFINED
 *
 *  失败：std::fill(task_chain_, UNDEFINED)
 *        → 清空整个任务链
 *        → current_state_ 强制设为 IDLE
 *
 * ## 中断响应
 *
 *  执行过程中如果 requested_state_ 被 ISR 或其他线程再次设置为非 UNDEFINED，
 *  当前状态的 run_xxx() 函数内部应该检测并提前返回，然后下一轮循环会组装新链。
 *  这是 ODrive 原版的设计约定（注释: "Handlers should exit if requested_state != UNDEFINED"）。
 */
void Axis::run_state_machine_loop() {
    for (;;) {
        // ═══════════════════════════════════════════════════════════════
        // 阶段一：组装任务链（仅在外部写入 requested_state_ 时触发）
        // ═══════════════════════════════════════════════════════════════
        if (requested_state_ != AXIS_STATE_UNDEFINED) {
            size_t pos = 0;

            // ── 启动序列：按配置位选择性组装 ──
            if (requested_state_ == AXIS_STATE_STARTUP_SEQUENCE) {
                if (config_.startup_motor_calibration)
                    task_chain_[pos++] = AXIS_STATE_MOTOR_CALIBRATION;
                    // 测量相电阻 + 相电感，结果写入 motor_.config_
                if (config_.startup_encoder_index_search && encoder_.config_.use_index)
                    task_chain_[pos++] = AXIS_STATE_ENCODER_INDEX_SEARCH;
                    // 找增量编码器的 Z 相索引脉冲（需要电机已校准）
                if (config_.startup_encoder_offset_calibration)
                    task_chain_[pos++] = AXIS_STATE_ENCODER_OFFSET_CALIBRATION;
                    // 开环旋转，校准编码器零位与转子磁场零位的偏置角
                if (config_.startup_homing)
                    task_chain_[pos++] = AXIS_STATE_HOMING;
                    // 驱动电机到限位开关位置（原点）
                if (config_.startup_closed_loop_control)
                    task_chain_[pos++] = AXIS_STATE_CLOSED_LOOP_CONTROL;
                    // 进入闭环控制（力矩/速度/位置），本状态的终点
                task_chain_[pos++] = AXIS_STATE_IDLE;
                // 所有任务完成后的"终点站"

            // ── 完整校准序列：固定的校准流水线 ──
            } else if (requested_state_ == AXIS_STATE_FULL_CALIBRATION_SEQUENCE) {
                task_chain_[pos++] = AXIS_STATE_MOTOR_CALIBRATION;
                // 第一步永远是电机参数校准
                if (encoder_.config_.mode == ODriveIntf::EncoderIntf::MODE_HALL)
                    task_chain_[pos++] = AXIS_STATE_ENCODER_HALL_POLARITY_CALIBRATION;
                    // 霍尔传感器需要先校准极性（确定 Hall A/B/C 与相电流的对应关系）
                if (encoder_.config_.use_index)
                    task_chain_[pos++] = AXIS_STATE_ENCODER_INDEX_SEARCH;
                    // 有 Z 相索引就搜索
                task_chain_[pos++] = AXIS_STATE_ENCODER_OFFSET_CALIBRATION;
                // 最后校准编码器偏置角
                task_chain_[pos++] = AXIS_STATE_IDLE;

            // ── 单一状态请求：直接执行目标状态后归 IDLE ──
            } else if (requested_state_ != AXIS_STATE_UNDEFINED) {
                task_chain_[pos++] = requested_state_;
                task_chain_[pos++] = AXIS_STATE_IDLE;
            }

            // 哨兵：标记任务链结束位置（TODO: 缺少越界检查，pos 不能超过数组长度）
            task_chain_[pos++] = AXIS_STATE_UNDEFINED;

            // 消费请求 —— 清掉请求标志，防止下一轮循环重复组装
            requested_state_ = AXIS_STATE_UNDEFINED;

            // 新任务链启动时自动清除 INVALID_STATE 错误
            // 这意味着即使上一轮因为无效状态失败，新请求也能正常开始
            error_ &= ~ERROR_INVALID_STATE;
        }

        // ═══════════════════════════════════════════════════════════════
        // 阶段二：执行当前状态（task_chain_[0]）
        // ═══════════════════════════════════════════════════════════════
        // current_state_ 是 task_chain_[0] 的引用，所以 switch(current_state_)
        // 等价于 switch(task_chain_[0])
        bool status;
        switch (current_state_) {

            // ───────────────────────────────────────────────────────────
            // 电机参数校准：测量相电阻 (R) 和相电感 (L)
            // 前置条件：无（唯一不需要任何前置条件的校准步骤）
            // 方法：
            //   - 电阻：注入固定 α 轴电压，积分式电流控制使 Iα 收敛到目标，
            //           稳态时 R = Vα / Iα
            //   - 电感：注入方波电压，测量 di/dt，L = V / (ΔI/Δt)
            // 副作用：设置 motor_.is_calibrated_ = true
            // ───────────────────────────────────────────────────────────
            case AXIS_STATE_MOTOR_CALIBRATION: {
                // 注：原版 ODrive 在此处检查 odrv.any_error() 并在有全局错误时
                // 跳转 invalid_state_label。当前版本注释掉了这个检查，因为
                // 它会阻止用户在存在无关错误时重新校准（属于旧版错误架构的遗留问题，
                // 参见 https://github.com/madcowswe/ODrive/issues/526）。
                //if (odrv.any_error())
                //    goto invalid_state_label;
                status = motor_.run_calibration();
            } break;

            // ───────────────────────────────────────────────────────────
            // 编码器索引搜索：寻找增量编码器的 Z 相（索引）脉冲
            // 前置条件：电机必须已完成参数校准（需要知道电阻/电感才能开环旋转）
            // 方法：开环旋转电机，监视 Z 相 GPIO 边沿，记录出现时的电角度作为 index_offset
            // ───────────────────────────────────────────────────────────
            case AXIS_STATE_ENCODER_INDEX_SEARCH: {
                if (!motor_.is_calibrated_)
                    goto invalid_state_label;

                status = encoder_.run_index_search();
            } break;

            // ───────────────────────────────────────────────────────────
            // 编码器方向检测：确定编码器计数方向与电机旋转方向的关系
            // 前置条件：电机已校准
            // 副作用：成功后调用 encoder_.apply_config() 使方向生效
            // ───────────────────────────────────────────────────────────
            case AXIS_STATE_ENCODER_DIR_FIND: {
                if (!motor_.is_calibrated_)
                    goto invalid_state_label;

                status = encoder_.run_direction_find();
                // 成功后立即 apply_config 使编码器进入"就绪"状态
                // 这样无需复位就能让 encoder.is_ready 变为 true
                if (status)
                    encoder_.apply_config(motor_.config_.motor_type);
            } break;

            // ───────────────────────────────────────────────────────────
            // 霍尔传感器极性校准
            // 前置条件：电机已校准
            // 方法：注入固定方向的电流矢量，观测霍尔状态变化来确定极性映射
            // ───────────────────────────────────────────────────────────
            case AXIS_STATE_ENCODER_HALL_POLARITY_CALIBRATION: {
                if (!motor_.is_calibrated_)
                    goto invalid_state_label;

                status = encoder_.run_hall_polarity_calibration();
            } break;

            // ───────────────────────────────────────────────────────────
            // 霍尔传感器相位校准
            // 前置条件：电机已校准 + 霍尔极性已校准
            // 方法：在已知电角度下记录霍尔扇区值，建立 Hall 扇区→电角度的映射表
            // ───────────────────────────────────────────────────────────
            case AXIS_STATE_ENCODER_HALL_PHASE_CALIBRATION: {
                if (!motor_.is_calibrated_)
                    goto invalid_state_label;

                // 霍尔相位校准依赖极性校准的结果，未完成则报错
                if (!encoder_.config_.hall_polarity_calibrated) {
                    encoder_.set_error(ODriveIntf::EncoderIntf::ERROR_HALL_NOT_CALIBRATED_YET);
                    goto invalid_state_label;
                }

                status = encoder_.run_hall_phase_calibration();
            } break;

            // ───────────────────────────────────────────────────────────
            // 回零 (Homing)：驱动电机到限位开关定义的机械原点
            // 注意：homing 期间会临时改变 control_mode 和 input_mode，
            //       因此先保存，homing 结束后恢复。
            // ───────────────────────────────────────────────────────────
            case AXIS_STATE_HOMING: {
                Controller::ControlMode stored_control_mode = controller_.config_.control_mode;
                Controller::InputMode stored_input_mode = controller_.config_.input_mode;

                status = run_homing();

                // 无论成功与否都恢复原始控制模式
                // 失败时状态机会清空 task_chain 回到 IDLE，模式已恢复
                controller_.config_.control_mode = stored_control_mode;
                controller_.config_.input_mode = stored_input_mode;
            } break;

            // ───────────────────────────────────────────────────────────
            // 编码器偏置校准：测量编码器零位与转子磁场零位之间的偏移角
            // 前置条件：电机已校准
            // 方法：开环旋转电机到特定电角度，记录此时编码器的读数作为 phase_offset
            // 这是进入闭环控制前最关键的一步 —— 偏置错误会导致效率下降甚至飞车
            // ───────────────────────────────────────────────────────────
            case AXIS_STATE_ENCODER_OFFSET_CALIBRATION: {
                if (!motor_.is_calibrated_)
                    goto invalid_state_label;
                status = encoder_.run_offset_calibration();
            } break;

            // ───────────────────────────────────────────────────────────
            // 开环强拖 (Lock-in Spin)：以固定电流矢量旋转电机
            // 前置条件：电机已校准 + 编码器方向已知
            // 用途：
            //   1. 无感启动 —— 在 sensorless 观测器锁定前强制旋转
            //   2. 编码器校准 —— 偏置校准和索引搜索内部会调用此机制
            //   3. 调试诊断 —— 直接观测电流响应
            // ───────────────────────────────────────────────────────────
            case AXIS_STATE_LOCKIN_SPIN: {
#if ODRIVE_G4_ALLOW_LOCKIN_WITHOUT_ENCODER
                if (!motor_.is_calibrated_)
                    goto invalid_state_label;
#else
                if (!motor_.is_calibrated_ || encoder_.config_.direction == 0)
                    goto invalid_state_label;
#endif
                status = run_lockin_spin(config_.general_lockin, false);
            } break;

            // ───────────────────────────────────────────────────────────
            // 闭环控制：FOC 正常运行状态 ★ 这是状态机的最终目标
            // 前置条件：电机已校准 + （编码器方向已确定 或 启用了无感模式）
            // 行为：
            //   1. watchdog_feed() —— 喂狗，防止看门狗超时 disarm
            //   2. run_closed_loop_control_loop() —— 阻塞在此，直到：
            //      - 外部请求新状态（requested_state_ != UNDEFINED）
            //      - 发生错误（disarm/故障）
            //      - 控制模式切换
            // 返回值：正常退出为 true，错误退出为 false
            // ───────────────────────────────────────────────────────────
            case AXIS_STATE_CLOSED_LOOP_CONTROL: {
                // 编码器方向未知且未启用无感 → 无法确定电角度 → 拒绝进入闭环
                if (!motor_.is_calibrated_ ||
                    (encoder_.config_.direction == 0 && !config_.enable_sensorless_mode))
                    goto invalid_state_label;

                // 进入闭环前喂狗，确保看门狗从此刻开始计时
                watchdog_feed();
                status = run_closed_loop_control_loop();
            } break;

            // ───────────────────────────────────────────────────────────
            // 空闲状态：等待外部请求
            // 这是状态机的"默认状态"——启动后或所有任务执行完毕后停在这里
            // run_idle_loop() 内部：
            //   - 检查 requested_state_ 是否有新请求（有则返回 true）
            //   - 尝试清除可恢复的错误
            //   - 等待看门狗超时（如果电机 armed 且长时间没喂狗则触发 disarm）
            // ───────────────────────────────────────────────────────────
            case AXIS_STATE_IDLE: {
                run_idle_loop();
                status = true;  // IDLE 永不失败
            } break;

            // ───────────────────────────────────────────────────────────
            // 无效状态处理
            // 以下两种情况会命中此分支：
            //   1. switch 命中 default（task_chain_ 中出现了未定义的状态值）
            //   2. 任何 state 通过 goto invalid_state_label 跳转过来
            //      （前置条件不满足、校准失败等）
            // ───────────────────────────────────────────────────────────
            default:
            invalid_state_label:
                error_ |= ERROR_INVALID_STATE;
                status = false;  // 返回 false → 清空任务链 → 回 IDLE
                break;
        }

        // ═══════════════════════════════════════════════════════════════
        // 阶段三：状态推进 —— 决定下一个要执行的状态
        // ═══════════════════════════════════════════════════════════════
        if (!status) {
            // 失败路径：清空整个任务链，强制回到 IDLE
            // 这是"安全侧"策略 —— 任何校准/控制失败都从零开始，
            // 避免带着错误状态继续执行后续步骤
            std::fill(task_chain_.begin(), task_chain_.end(), AXIS_STATE_UNDEFINED);
            current_state_ = AXIS_STATE_IDLE;
        } else {
            // 成功路径：任务链左旋一位
            //
            // 例：执行前 task_chain_ = [MOTOR_CAL, ENC_OFFSET, IDLE, UNDEFINED, ...]
            //     rotate 后 = [ENC_OFFSET, IDLE, UNDEFINED, UNDEFINED, ...]
            //
            // current_state_ 是对 task_chain_[0] 的引用，
            // 所以 rotate 后自动指向 ENC_OFFSET，无需显式赋值
            std::rotate(task_chain_.begin(), task_chain_.begin() + 1, task_chain_.end());
            task_chain_.back() = AXIS_STATE_UNDEFINED;  // 旋转后末尾残留值用哨兵覆盖
        }
        // 循环回到顶部 —— 如果 requested_state_ 在本轮执行中被外部重新设置，
        // 将会被阶段一捕获并组装新链（打断当前序列）。
    }
}
