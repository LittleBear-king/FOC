/*
 * AT32M412 骨架主程序（阶段 A-C 硬件 Bring-up）。
 *
 * 目标：验证时钟、GPIO、PWM(TMR1+Break)、ADC 注入电流采样、KTH7824(SPI2)
 *      与调试串口，在示波器上观察六路互补 PWM，串口打印采样状态。
 *
 * 与 STM32 的 application.cpp 不同：暂不含 NVM 配置加载与 CANopen
 * （阶段 G），装配从简。阶段 D 起接入完整 ODrive 控制环回调。
 */

#include <Platform/at32m412.hpp>
#include <Platform/application.hpp>
#include <Platform/platform.hpp>
#include <task_timer.hpp>

#include <algorithm>
#include <cstdint>
#include <cstdio>

#include <cmsis_os.h>

/* AT32 系列 UID 地址（需按 AT32M412 数据手册核对；AT32 系列惯例 0x1FFFF7E8） */
#ifndef AT32_UID_BASE
#define AT32_UID_BASE (0x1FFFF7E8UL)
#endif

/* ========================================================================== */
/* 全局对象（与 application.cpp 的装配同构，供平台层引用）                    */
/* ========================================================================== */

namespace {

constexpr float fet_thermistor_poly_coeffs[] = {
    363.93910201f,
    -462.15369634f,
    307.55129571f,
    -27.72569531f,
};

} // namespace

OnboardThermistorCurrentLimiter fet_thermistors[AXIS_COUNT] = {{
    11,
    fet_thermistor_poly_coeffs,
    sizeof(fet_thermistor_poly_coeffs) / sizeof(fet_thermistor_poly_coeffs[0]),
}};

OffboardThermistorCurrentLimiter motor_thermistors[AXIS_COUNT];

Motor motors[AXIS_COUNT] = {{
    0b111,
    1.0f / SHUNT_RESISTANCE,
    fet_thermistors[0],
    motor_thermistors[0],
}};

Encoder encoders[AXIS_COUNT] = {};
Endstop endstops[2 * AXIS_COUNT];
MechanicalBrake mechanical_brakes[AXIS_COUNT];
SensorlessEstimator sensorless_estimators[AXIS_COUNT];
Controller controllers[AXIS_COUNT];
TrapezoidalTrajectory trap[AXIS_COUNT];

std::array<Axis, AXIS_COUNT> axes{{{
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
}}};

ODrive odrv{};

namespace motorcontrol_platform {

Axis* axis_by_index(int32_t index)
{
    return (index >= 0 && index < AXIS_COUNT) ? &axes[index] : nullptr;
}

} // namespace motorcontrol_platform

/* ========================================================================== */
/* ODrive 方法（平台无关部分；NVM/CANopen 相关留待阶段 G）                    */
/* ========================================================================== */

ODrive::ODrive()
    : otp_valid_(*(reinterpret_cast<const uint8_t*>(AT32_UID_BASE)) != 0xffU)
{
}

void ODrive::reboot()
{
    NVIC_SystemReset();
}

void ODrive::do_fast_checks() {
    if (!(vbus_voltage_ >= config_.dc_bus_undervoltage_trip_level))
        disarm_with_error(ERROR_DC_BUS_UNDER_VOLTAGE);
    if (!(vbus_voltage_ <= config_.dc_bus_overvoltage_trip_level))
        disarm_with_error(ERROR_DC_BUS_OVER_VOLTAGE);
}

void ODrive::disarm_with_error(Error error) {
    CRITICAL_SECTION() {
        for (auto& axis: axes) {
            axis.motor_.disarm_with_error(Motor::ERROR_SYSTEM_LEVEL);
        }
        safety_critical_disarm_brake_resistor();
        error_ |= error;
    }
}

void ODrive::sampling_cb() {
    n_evt_sampling_++;
    MEASURE_TIME(task_times_.sampling) {
        for (auto& axis: axes) {
            axis.encoder_.sample_now();
        }
    }
}

void ODrive::control_loop_cb(uint32_t timestamp) {
    last_update_timestamp_ = timestamp;
    n_evt_control_loop_++;

    MEASURE_TIME(task_times_.control_loop_misc) {
        for (auto& axis: axes) {
            axis.controller_.torque_output_.reset();
            axis.encoder_.phase_.reset();
            axis.encoder_.phase_vel_.reset();
            axis.encoder_.pos_estimate_.reset();
            axis.encoder_.vel_estimate_.reset();
            axis.encoder_.pos_circular_.reset();
            axis.motor_.Vdq_setpoint_.reset();
            axis.motor_.Idq_setpoint_.reset();
            axis.open_loop_controller_.Idq_setpoint_.reset();
            axis.open_loop_controller_.Vdq_setpoint_.reset();
            axis.open_loop_controller_.phase_.reset();
            axis.open_loop_controller_.phase_vel_.reset();
            axis.open_loop_controller_.total_distance_.reset();
            axis.sensorless_estimator_.phase_.reset();
            axis.sensorless_estimator_.phase_vel_.reset();
            axis.sensorless_estimator_.vel_estimate_.reset();
        }
    }

    MEASURE_TIME(task_times_.control_loop_checks) {
        for (auto& axis: axes) {
            bool checks_ok = axis.do_checks(timestamp);
            bool watchdog_ok = axis.watchdog_check();
            if (!checks_ok || !watchdog_ok) {
                axis.motor_.disarm();
            }
        }
    }

    for (auto& axis: axes) {
        MEASURE_TIME(axis.task_times_.encoder_update) {
            axis.encoder_.update();
        }
    }

    for (auto& axis: axes) {
        MEASURE_TIME(axis.task_times_.sensorless_estimator_update)
            axis.sensorless_estimator_.update();

        MEASURE_TIME(axis.task_times_.controller_update) {
            if (!axis.controller_.update()) {
                axis.error_ |= Axis::ERROR_CONTROLLER_FAILED;
            }
        }

        MEASURE_TIME(axis.task_times_.open_loop_controller_update)
            axis.open_loop_controller_.update(timestamp);

        MEASURE_TIME(axis.task_times_.motor_update)
            axis.motor_.update(timestamp);

        MEASURE_TIME(axis.task_times_.current_controller_update)
            axis.motor_.current_control_.update(timestamp);
    }

    for (auto& axis: axes) {
        if (axis.thread_id_) {
            osSignalSet(static_cast<osThreadId>(axis.thread_id_), 0x0001);
        }
    }
}

bool ODrive::any_error() {
    return error_ != ERROR_NONE;
}

void ODrive::clear_errors() {
    for (auto& axis: axes) {
        axis.motor_.error_ = Motor::ERROR_NONE;
        axis.controller_.error_ = Controller::ERROR_NONE;
        axis.sensorless_estimator_.error_ = SensorlessEstimator::ERROR_NONE;
        axis.encoder_.error_ = Encoder::ERROR_NONE;
        axis.encoder_.spi_error_rate_ = 0.0f;
        axis.error_ = Axis::ERROR_NONE;
    }
    error_ = ERROR_NONE;
    if (odrv.config_.enable_brake_resistor) {
        safety_critical_arm_brake_resistor();
    }
}

uint64_t ODrive::get_drv_fault() {
    return 0U;
}

/* 阶段 G：NVM 存储与 CANopen 接入后再实现 */
bool ODrive::save_configuration() { return false; }
void ODrive::erase_configuration() {}
void ODrive::enter_dfu_mode() {}

/* ========================================================================== */
/* 配置默认值（无 NVM；与 application.cpp 的 config_clear_all 对应）          */
/* ========================================================================== */

namespace {

void config_apply_defaults() {
    odrv.config_ = {};
    odrv.config_.enable_uart_a = true;
    odrv.config_.enable_brake_resistor = false;

    for (size_t i = 0; i < AXIS_COUNT; ++i) {
        encoders[i].config_ = {};
#if ODRIVE_AT32_USE_KTH7824_ENCODER
        encoders[i].config_.mode = Encoder::MODE_SPI_ABS_KTH7824;
        encoders[i].config_.cpr = ODRIVE_AT32_KTH7824_ENCODER_CPR;
        encoders[i].config_.calib_range = ODRIVE_AT32_KTH7824_CALIB_RANGE;
        encoders[i].config_.bandwidth = ODRIVE_AT32_KTH7824_ENCODER_BANDWIDTH_RAD_S;
        encoders[i].config_.use_index = false;
        encoders[i].config_.pre_calibrated = false;
        encoders[i].config_.direction = 0;
        /* AT32 EV 板接线约定：闭环需电角度 180° 反相修正（KTH7824 零位
           与磁场方向反相，否则正力矩反向加速跑飞） */
        encoders[i].config_.phase_offset_flip_180 = true;
        encoders[i].config_.enable_phase_interpolation = true;
#endif
        axes[i].sensorless_estimator_.config_ = {};
        axes[i].controller_.config_ = {};
        axes[i].controller_.config_.load_encoder_axis = static_cast<int32_t>(i);
        axes[i].trap_traj_.config_ = {};
        axes[i].min_endstop_.config_ = {};
        axes[i].max_endstop_.config_ = {};
        axes[i].mechanical_brake_.config_ = {};

        motors[i].config_ = {};
#if ODRIVE_AT32_USE_PRECALIBRATED_CONFIG
        motors[i].config_.pre_calibrated = true;
        motors[i].config_.pole_pairs = ODRIVE_AT32_MOTOR_POLE_PAIRS;
        motors[i].config_.phase_resistance = ODRIVE_AT32_MOTOR_PHASE_RESISTANCE_OHM;
        motors[i].config_.phase_inductance = ODRIVE_AT32_MOTOR_PHASE_INDUCTANCE_H;
        motors[i].config_.torque_constant = ODRIVE_AT32_MOTOR_TORQUE_CONSTANT_NM_PER_A;
        motors[i].config_.calibration_current = ODRIVE_AT32_MOTOR_CALIBRATION_CURRENT_A;
        motors[i].config_.current_lim = ODRIVE_AT32_MOTOR_CURRENT_LIMIT_A;
        motors[i].config_.requested_current_range = ODRIVE_AT32_MOTOR_REQUESTED_CURRENT_RANGE_A;
        motors[i].config_.current_control_bandwidth = ODRIVE_AT32_CURRENT_CONTROL_BANDWIDTH_RAD_S;
#endif
        motors[i].fet_thermistor_.config_ = {};
        motors[i].motor_thermistor_.config_ = {};
        axes[i].clear_config();

#if ODRIVE_AT32_USE_PRODUCT_LOCKIN_CONFIG
#if ODRIVE_AT32_USE_KTH7824_ENCODER
        axes[i].config_.calibration_lockin.current = ODRIVE_AT32_KTH7824_CALIBRATION_CURRENT_A;
        axes[i].config_.calibration_lockin.ramp_time = 0.5f;
        axes[i].config_.calibration_lockin.ramp_distance = 3.14159265359f;
        axes[i].config_.calibration_lockin.accel = ODRIVE_AT32_KTH7824_CALIBRATION_ACCEL_RAD_S2;
        axes[i].config_.calibration_lockin.vel = ODRIVE_AT32_KTH7824_CALIBRATION_VEL_RAD_S;
        axes[i].config_.calibration_lockin.finish_on_vel = false;
        axes[i].config_.calibration_lockin.finish_on_distance = false;
        axes[i].config_.calibration_lockin.finish_on_enc_idx = false;
#endif
        axes[i].config_.general_lockin.current = ODRIVE_AT32_OPEN_LOOP_CURRENT_A;
        axes[i].config_.general_lockin.ramp_time = 0.5f;
        axes[i].config_.general_lockin.ramp_distance = 3.14159265359f;
        axes[i].config_.general_lockin.accel = ODRIVE_AT32_OPEN_LOOP_ACCEL_RAD_S2;
        axes[i].config_.general_lockin.vel = ODRIVE_AT32_OPEN_LOOP_VEL_RAD_S;
        axes[i].config_.general_lockin.finish_distance = 62.8318530718f;
        axes[i].config_.general_lockin.finish_on_vel = false;
        axes[i].config_.general_lockin.finish_on_distance = false;
        axes[i].config_.general_lockin.finish_on_enc_idx = false;
#endif
    }
}

/* 应用配置到各组件（必须在 config_apply_defaults 之后调用）。
   对应 STM32 流程的 config_apply_all()：
   - 编码器 apply_config → update_pll_gains()：初始化 PLL 增益
     （pll_kp_/pll_ki_）。此前 AT32 流程从未调用它，导致
     vel_estimate_ 恒为 0、速度环失效、电机失控快转。 */
static bool config_apply_all() {
    bool success = true;
    for (size_t i = 0; (i < AXIS_COUNT) && success; ++i) {
        motors[i].fet_thermistor_.config_.enabled = false;
        motors[i].motor_thermistor_.config_.enabled = false;
        success = encoders[i].apply_config(motors[i].config_.motor_type)
               && axes[i].controller_.apply_config()
               && axes[i].min_endstop_.apply_config()
               && axes[i].max_endstop_.apply_config()
               && motors[i].apply_config()
               && motors[i].motor_thermistor_.apply_config()
               && axes[i].apply_config();
    }
    return success;
}

} // namespace

/* ========================================================================== */
/* 任务                                                                       */
/* ========================================================================== */

/*
 * 启动自检：上电后打印各子系统状态，用于无示波器的上板调试。
 * 在控制环运行后调用一次，逐项核对时钟/PWM/过流/ADC/编码器。
 */
/* ------------------------------------------------------------------ */
/* 调试串口命令（USART1 RX）                                           */
/*   c/C = 电机参数标定（相电阻+相电感）                               */
/*   f/F = 完整标定（电机标定 + 编码器偏置）                           */
/*   v/V = 闭环速度控制（带载测试，目标 ODRIVE_AT32_CLOSED_LOOP_TEST_VEL_TURN_S）*/
/*   d/D = 停止（IDLE/disarm）                                         */
/*   i/I = 清除错误                                                    */
/* ------------------------------------------------------------------ */
static void process_uart_command(uint8_t cmd) {
    switch (cmd) {
        case 'c':
        case 'C':
            odrv.clear_errors();
            axes[0].requested_state_ = Axis::AXIS_STATE_MOTOR_CALIBRATION;
            at32_debug_printf("[cmd] motor calibration (R+L)\r\n");
            break;
        case 'f':
        case 'F':
            odrv.clear_errors();
            axes[0].requested_state_ = Axis::AXIS_STATE_FULL_CALIBRATION_SEQUENCE;
            at32_debug_printf("[cmd] full calibration\r\n");
            break;
        case 'v':
        case 'V':
            odrv.clear_errors();
            axes[0].controller_.config_.control_mode =
                Controller::CONTROL_MODE_VELOCITY_CONTROL;
            axes[0].controller_.config_.input_mode =
                Controller::INPUT_MODE_VEL_RAMP;
            axes[0].controller_.input_vel_ =
                ODRIVE_AT32_CLOSED_LOOP_TEST_VEL_TURN_S;
            axes[0].requested_state_ = Axis::AXIS_STATE_CLOSED_LOOP_CONTROL;
            at32_debug_printf(
                "[cmd] closed-loop velocity %.1f turn/s\r\n",
                static_cast<double>(ODRIVE_AT32_CLOSED_LOOP_TEST_VEL_TURN_S));
            break;
        case 's':
        case 'S': {
            /* 非侵入式状态查询：后台循环读取闭环遥测，不 halt、不影响控制环 */
            const bool armed = motors[0].is_armed_;
            const bool calib = motors[0].is_calibrated_;
            const unsigned long merr =
                static_cast<unsigned long>(motors[0].error_);
            const bool eready = encoders[0].is_ready_;
            const int32_t edir = encoders[0].config_.direction;
            const int32_t eoff = encoders[0].config_.phase_offset;
            const float epos = static_cast<float>(encoders[0].pos_abs_);
            const float ephase = encoders[0].phase_.any().value_or(0.0f);
            const float evel = encoders[0].vel_estimate_.any().value_or(0.0f);
            const float iq = motors[0].current_control_.Iq_measured_;
            const float id = motors[0].current_control_.Id_measured_;
            const float vsp = controllers[0].vel_setpoint_;
            const float vint = controllers[0].vel_integrator_torque_;
            const float tq =
                controllers[0].torque_output_.any().value_or(0.0f);
            const float pha = axes[0].motor_.current_meas_.has_value()
                                  ? axes[0].motor_.current_meas_->phA
                                  : 0.0f;
            at32_debug_printf(
                "[st] arm=%d cal=%d merr=%lu enc=%d dir=%d off=%d\r\n",
                armed ? 1 : 0, calib ? 1 : 0, merr, eready ? 1 : 0, edir,
                eoff);
            at32_debug_printf(
                "[st] pos=%.0f phase=%.3f vel=%.3f\r\n",
                static_cast<double>(epos), static_cast<double>(ephase),
                static_cast<double>(evel));
            at32_debug_printf(
                "[st] Iq=%.2f Id=%.2f vel_sp=%.2f intg=%.2f tq=%.3f "
                "phA=%.2f\r\n",
                static_cast<double>(iq), static_cast<double>(id),
                static_cast<double>(vsp), static_cast<double>(vint),
                static_cast<double>(tq), static_cast<double>(pha));
        } break;
        case 'd':
        case 'D':
            axes[0].requested_state_ = Axis::AXIS_STATE_IDLE;
            at32_debug_printf("[cmd] idle (disarm)\r\n");
            break;
        case 'i':
        case 'I':
            odrv.clear_errors();
            at32_debug_printf("[cmd] errors cleared\r\n");
            break;
        default:
            at32_debug_printf(
                "[cmd] c=motor calib  f=full calib  v=closed-loop vel  "
                "s=status  d=idle  i=clear errors\r\n");
            break;
    }
}

static void at32_diagnostics() {
    at32_debug_printf("=== AT32M412 diagnostics ===\r\n");

    /* 时钟 */
    at32_debug_printf("[clk] system_core_clock = %lu Hz\r\n",
        static_cast<unsigned long>(system_core_clock));

    /* TMR1 PWM */
    const bool tmr_running = tmr_flag_get(TMR1, TMR_OVF_FLAG) != RESET ||
                             (TMR1->cval != 0U);
    at32_debug_printf(
        "[pwm] ARR=%lu RCR=%lu OEN=%u AOE=%u running=%u\r\n",
        static_cast<unsigned long>(TMR1->pr),
        static_cast<unsigned long>(TMR1->rpr),
        static_cast<unsigned>(TMR1->brk_bit.oen),
        static_cast<unsigned>(TMR1->brk_bit.aoen),
        static_cast<unsigned>(tmr_running));

    /* 过流：CMP1 输出与 Break 标志 */
    at32_debug_printf("[ocp] cmp1_out=%u brk_flag=%u\r\n",
        static_cast<unsigned>(cmp_output_value_get(CMP1_SELECTION)),
        static_cast<unsigned>(tmr_flag_get(TMR1, TMR_BRK_FLAG)));

    /* ADC 注入原始值与母线电压 */
    at32_debug_printf(
        "[adc] rawA=%u rawB=%u vbus_raw=%u vbus=%.2fV\r\n",
        odrive_board_adc_debug.phase_raw[0],
        odrive_board_adc_debug.phase_raw[1],
        odrive_board_adc_debug.vbus_raw,
        static_cast<double>(odrv.vbus_voltage_));

    /* 编码器 KTH7824 */
    uint16_t angle = 0U;
    const bool enc_ok = motorcontrol_platform::encoder_kth7824_read(&angle);
    at32_debug_printf("[enc] kth7824=%s angle=%u\r\n",
        enc_ok ? "OK" : "FAIL", static_cast<unsigned>(angle));

    /* 控制环计数（bad/miss 应恒为 0） */
    at32_debug_printf(
        "[ctl] upd=%lu ctl=%lu bad=%lu miss=%lu trig_miss=%lu\r\n",
        static_cast<unsigned long>(odrive_board_adc_debug.timer_update_count),
        static_cast<unsigned long>(odrive_board_adc_debug.control_loop_count),
        static_cast<unsigned long>(odrive_board_adc_debug.adc_bad_timing_count),
        static_cast<unsigned long>(odrive_board_adc_debug.timer_update_missed_count),
        static_cast<unsigned long>(odrive_board_adc_debug.adc_trigger_missed_count));

    at32_debug_printf("=== diagnostics end ===\r\n");
}

static void rtos_main(void const*) {
    /* 电机与编码器装配 */
    for (auto& axis : axes) {
        axis.motor_.setup();
    }
    for (auto& axis : axes) {
        axis.encoder_.setup();
    }

    /* 应用配置：初始化编码器 PLL 增益等运行时参数（对应 STM32 config_apply_all） */
    (void)config_apply_all();

    /* 阶段 B/C：启动 PWM（50% 占空）与 ADC 注入采样 */
    start_adc_pwm();

    /* 尽早采样母线电压（普通 ADC 会被注入采样抢占，需重试），
       避免控制环首拍 do_fast_checks 因 vbus=0 误判欠压 */
    for (int i = 0; i < 20 && odrv.vbus_voltage_ <= 0.0f; ++i) {
        poll_regular_channels();
        osDelay(1);
    }

    at32_debug_printf("AT32M412 FOC boot, vbus=%.2fV\r\n",
                      static_cast<double>(odrv.vbus_voltage_));
    at32_debug_printf("[help] c=motor calib  f=full calib  v=closed-loop vel  s=status  d=idle  i=clear errors\r\n");

    /* 等待电流采样有效（给传感器零偏标定收敛时间，最多 2s） */
    for (size_t i = 0; i < 2000; ++i) {
        bool motors_ready = std::all_of(axes.begin(), axes.end(),
            [](auto& axis) { return axis.motor_.current_meas_.has_value(); });
        if (motors_ready) {
            break;
        }
        osDelay(1);
    }
    at32_debug_printf("current meas ready: %s\r\n",
        axes[0].motor_.current_meas_.has_value() ? "yes" : "no");

    /* 等待 1 秒让控制环/编码器稳定，然后打印自检信息 */
    osDelay(1000);
    at32_diagnostics();

    for (auto& axis : axes) {
        axis.sensorless_estimator_.error_ &=
            ~SensorlessEstimator::ERROR_UNKNOWN_CURRENT_MEASUREMENT;
    }

    /* 启动轴状态机线程（阶段 D/F：校准与闭环） */
    for (size_t i = 0; i < AXIS_COUNT; ++i) {
        axes[i].start_thread();
    }
    odrv.system_stats_.fully_booted = true;

    /* 后台调试任务：LED 闪烁 + 串口周期报告 */
    uint32_t last_blink = 0U;
    uint32_t last_report = 0U;
    bool led_on = false;

    for (;;) {
        /* 调试串口命令轮询 */
        if (usart_flag_get(USART1, USART_RDBF_FLAG) != RESET) {
            process_uart_command(
                static_cast<uint8_t>(usart_data_receive(USART1)));
        }

        /* 周期轮询普通 ADC 通道（母线电压等），与 G4 的 1ms 后台任务对应 */
        poll_regular_channels();

        const uint32_t now = motorcontrol_platform::monotonic_millis();

        if (now - last_blink >= 500U) {
            last_blink = now;
            led_on = !led_on;
            gpio_bits_write(GPIOC, GPIO_PINS_14, led_on ? TRUE : FALSE);
        }

        if (now - last_report >= 1000U) {
            last_report = now;
            at32_debug_printf(
                "upd=%lu ctl=%lu bad=%lu miss=%lu trg=%lu rawA=%u rawB=%u vbus=%.2fV cur=%.2fA\r\n",
                static_cast<unsigned long>(odrive_board_adc_debug.timer_update_count),
                static_cast<unsigned long>(odrive_board_adc_debug.control_loop_count),
                static_cast<unsigned long>(odrive_board_adc_debug.adc_bad_timing_count),
                static_cast<unsigned long>(odrive_board_adc_debug.timer_update_missed_count),
                static_cast<unsigned long>(odrive_board_adc_debug.adc_trigger_missed_count),
                odrive_board_adc_debug.phase_raw[0],
                odrive_board_adc_debug.phase_raw[1],
                static_cast<double>(odrv.vbus_voltage_),
                static_cast<double>(
                    axes[0].motor_.current_meas_.has_value()
                        ? axes[0].motor_.current_meas_->phA : 0.0f));
        }

        osDelay(10);
    }
}

osThreadId defaultTaskHandle = nullptr;

extern "C" int main(void) {
    /* 序列号：读 AT32 UID */
    uint32_t uuid0 = *(uint32_t *)(AT32_UID_BASE + 0);
    uint32_t uuid1 = *(uint32_t *)(AT32_UID_BASE + 4);
    uint32_t uuid2 = *(uint32_t *)(AT32_UID_BASE + 8);
    uint32_t uuid_mixed_part = uuid0 + uuid2;
    odrv.serial_number_ =
        (static_cast<uint64_t>(uuid_mixed_part) << 16) |
        static_cast<uint64_t>(uuid1 >> 16);

    /* 时钟与周期计数器 */
    system_init();

    /* 默认配置（无 NVM，阶段 G 接入存储后改为加载） */
    config_apply_defaults();

    /* 板级外设初始化（GPIO/PWM/ADC/CMP/OPA/SPI/UART） */
    if (!board_init()) {
        for (;;) {
            /* 硬件故障（如 Break 保持有效），红灯指示 */
            gpio_bits_write(GPIOC, GPIO_PINS_14, TRUE);
        }
    }

    /* 创建主任务并启动调度器 */
    const osThreadDef_t default_task_definition = {
        const_cast<char*>("defaultTask"), rtos_main, osPriorityNormal, 0,
        1024U / sizeof(StackType_t)};
    defaultTaskHandle = osThreadCreate(&default_task_definition, nullptr);

    osKernelStart();

    for (;;);
}
