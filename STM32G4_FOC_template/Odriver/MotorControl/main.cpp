
#ifndef ODRIVE_USE_FULL_MAIN
#define ODRIVE_USE_FULL_MAIN 1
#endif

#if !ODRIVE_USE_FULL_MAIN

#include "board.h"
#include "cmsis_os.h"
#include "usart.h"

extern "C" void MX_FREERTOS_Init(void);

extern "C" int main(void) {
    system_init();

    if (!board_init()) {
        for (;;) {
        }
    }

    start_timers();

    osKernelInitialize();
    MX_FREERTOS_Init();
    osKernelStart();

    for (;;) {
    }
}

#else

/*
 * ODrive original main flow.
 *
 * Keep this branch in the file as the migration target. It is not enabled yet
 * because it needs the full ODrive object graph, config manager, communication
 * stack, RTOS task definitions, and board support symbols to be ported first.
 */

#define __MAIN_CPP__
#include "odrive_main.h"
#include "nvm_config.hpp"

#include "usart.h"
#include "freertos_vars.h"
#include "usb_device.h"
#include <communication/interface_usb.h>
#include <communication/interface_uart.h>
#include <communication/interface_i2c.h>
#include <communication/interface_can.hpp>
#include <canopen_node_g4.hpp>

osSemaphoreId sem_usb_irq;
osMessageQId uart_event_queue;
osMessageQId usb_event_queue;
osSemaphoreId sem_can;

#if defined(STM32F405xx)
// Place FreeRTOS heap in core coupled memory for better performance
__attribute__((section(".ccmram")))
#endif
uint8_t ucHeap[configTOTAL_HEAP_SIZE];

uint32_t _reboot_cookie __attribute__ ((section (".noinit")));
extern char _estack; // provided by the linker script


ODrive odrv{};


ConfigManager config_manager;

class StatusLedController {
public:
    void update();
};

StatusLedController status_led_controller;

#if ODRIVE_G4_ENABLE_DEBUG_NVM_COMMANDS
extern "C" {
volatile uint32_t odrv_dbg_nvm_save_request __attribute__((used)) = 0U;
volatile uint32_t odrv_dbg_nvm_erase_request __attribute__((used)) = 0U;
volatile uint32_t odrv_dbg_nvm_busy __attribute__((used)) = 0U;
volatile uint32_t odrv_dbg_nvm_last_command __attribute__((used)) = 0U;
volatile uint32_t odrv_dbg_nvm_last_result __attribute__((used)) = 0U;
}

static constexpr uint32_t stack_size_debug_nvm_thread = 512;
static osThreadId debug_nvm_thread_id = 0;

enum {
    ODRV_DBG_NVM_RESULT_NONE = 0,
    ODRV_DBG_NVM_RESULT_SAVE_RESETTING = 1,
    ODRV_DBG_NVM_RESULT_REJECTED_ARMED = 2,
    ODRV_DBG_NVM_RESULT_SAVE_FAILED = 3,
    ODRV_DBG_NVM_RESULT_ERASE_RESETTING = 4,
};

static bool debug_nvm_any_axis_armed() {
    return std::any_of(axes.begin(), axes.end(),
        [](auto& axis) { return axis.motor_.is_armed_; });
}

static void process_debug_nvm_commands() {
    if (odrv_dbg_nvm_busy != 0U) {
        return;
    }

    if (odrv_dbg_nvm_save_request != 0U) {
        odrv_dbg_nvm_save_request = 0U;
        odrv_dbg_nvm_last_command = 1U;

        if (debug_nvm_any_axis_armed()) {
            odrv_dbg_nvm_last_result = ODRV_DBG_NVM_RESULT_REJECTED_ARMED;
            return;
        }

        odrv_dbg_nvm_busy = 1U;
        odrv_dbg_nvm_last_result = ODRV_DBG_NVM_RESULT_SAVE_RESETTING;
        if (!odrv.save_configuration()) {
            odrv_dbg_nvm_last_result = ODRV_DBG_NVM_RESULT_SAVE_FAILED;
            odrv_dbg_nvm_busy = 0U;
        }
        return;
    }

    if (odrv_dbg_nvm_erase_request != 0U) {
        odrv_dbg_nvm_erase_request = 0U;
        odrv_dbg_nvm_last_command = 2U;

        if (debug_nvm_any_axis_armed()) {
            odrv_dbg_nvm_last_result = ODRV_DBG_NVM_RESULT_REJECTED_ARMED;
            return;
        }

        odrv_dbg_nvm_busy = 1U;
        odrv_dbg_nvm_last_result = ODRV_DBG_NVM_RESULT_ERASE_RESETTING;
        odrv.erase_configuration();
    }
}

static void debug_nvm_thread(void const*) {
    for (;;) {
        if (odrv.system_stats_.fully_booted) {
            process_debug_nvm_commands();
        }
        osDelay(20);
    }
}

static void start_debug_nvm_thread() {
    osThreadDef(debug_nvm_thread_def,
                debug_nvm_thread,
                osPriorityLow,
                0,
                stack_size_debug_nvm_thread / sizeof(StackType_t));
    debug_nvm_thread_id = osThreadCreate(osThread(debug_nvm_thread_def), nullptr);
}
#endif

void StatusLedController::update() {
#if HW_VERSION_MAJOR == 4
    uint32_t t = HAL_GetTick();

    bool is_booting = std::any_of(axes.begin(), axes.end(), [](Axis& axis){
        return axis.current_state_ == Axis::AXIS_STATE_UNDEFINED;
    });

    if (is_booting) {
        return;
    }

    bool is_armed = std::any_of(axes.begin(), axes.end(), [](Axis& axis){
        return axis.motor_.is_armed_;
    });
    bool any_error = odrv.any_error();

    if (is_armed) {
        // Fast green pulsating
        const uint32_t period_ms = 256;
        const uint8_t min_brightness = 0;
        const uint8_t max_brightness = 255;
        uint32_t brightness = std::abs((int32_t)(t % period_ms) - (int32_t)(period_ms / 2)) * (max_brightness - min_brightness) / (period_ms / 2) + min_brightness;
        brightness = (brightness * brightness) >> 8; // eye response very roughly sqrt
        status_led.set_color(rgb_t{(uint8_t)(any_error ? brightness / 2 : 0), (uint8_t)brightness, 0});
    } else if (any_error) {
        // Red pulsating
        const uint32_t period_ms = 1024;
        const uint8_t min_brightness = 0;
        const uint8_t max_brightness = 255;
        uint32_t brightness = std::abs((int32_t)(t % period_ms) - (int32_t)(period_ms / 2)) * (max_brightness - min_brightness) / (period_ms / 2) + min_brightness;
        brightness = (brightness * brightness) >> 8; // eye response very roughly sqrt
        status_led.set_color(rgb_t{(uint8_t)brightness, 0, 0});
    } else {
        // Slow blue pulsating
        const uint32_t period_ms = 4096;
        const uint8_t min_brightness = 50;
        const uint8_t max_brightness = 160;
        uint32_t brightness = std::abs((int32_t)(t % period_ms) - (int32_t)(period_ms / 2)) * (max_brightness - min_brightness) / (period_ms / 2) + min_brightness;
        brightness = (brightness * brightness) >> 8; // eye response very roughly sqrt
        status_led.set_color(rgb_t{0, 0, (uint8_t)brightness});
    }
#endif
}

static bool config_read_all() {
    bool success = board_read_config() &&
           config_manager.read(&odrv.config_) &&
           config_manager.read(&odrv.can_.config_);
    for (size_t i = 0; (i < AXIS_COUNT) && success; ++i) {
        success = config_manager.read(&encoders[i].config_) &&
                  config_manager.read(&axes[i].sensorless_estimator_.config_) &&
                  config_manager.read(&axes[i].controller_.config_) &&
                  config_manager.read(&axes[i].trap_traj_.config_) &&
                  config_manager.read(&axes[i].min_endstop_.config_) &&
                  config_manager.read(&axes[i].max_endstop_.config_) &&
                  config_manager.read(&axes[i].mechanical_brake_.config_) &&
                  config_manager.read(&motors[i].config_) &&
                  config_manager.read(&motors[i].fet_thermistor_.config_) &&
                  config_manager.read(&motors[i].motor_thermistor_.config_) &&
                  config_manager.read(&axes[i].config_);
    }
    return success;
}

static bool config_write_all() {
    bool success = board_write_config() &&
           config_manager.write(&odrv.config_) &&
           config_manager.write(&odrv.can_.config_);
    for (size_t i = 0; (i < AXIS_COUNT) && success; ++i) {
        success = config_manager.write(&encoders[i].config_) &&
                  config_manager.write(&axes[i].sensorless_estimator_.config_) &&
                  config_manager.write(&axes[i].controller_.config_) &&
                  config_manager.write(&axes[i].trap_traj_.config_) &&
                  config_manager.write(&axes[i].min_endstop_.config_) &&
                  config_manager.write(&axes[i].max_endstop_.config_) &&
                  config_manager.write(&axes[i].mechanical_brake_.config_) &&
                  config_manager.write(&motors[i].config_) &&
                  config_manager.write(&motors[i].fet_thermistor_.config_) &&
                  config_manager.write(&motors[i].motor_thermistor_.config_) &&
                  config_manager.write(&axes[i].config_);
    }
    return success;
}

static void config_clear_all() {
    odrv.config_ = {};
    odrv.can_.config_ = {};
    for (size_t i = 0; i < AXIS_COUNT; ++i) {
        encoders[i].config_ = {};
#if ODRIVE_G4_USE_KTH7824_ENCODER
        encoders[i].config_.mode = Encoder::MODE_SPI_ABS_KTH7824;
        encoders[i].config_.cpr = ODRIVE_G4_KTH7824_ENCODER_CPR;
        encoders[i].config_.calib_range = ODRIVE_G4_KTH7824_CALIB_RANGE;
        encoders[i].config_.bandwidth = ODRIVE_G4_KTH7824_ENCODER_BANDWIDTH_RAD_S;
        encoders[i].config_.use_index = false;
        encoders[i].config_.pre_calibrated = false;
        encoders[i].config_.direction = 0;
        encoders[i].config_.enable_phase_interpolation = true;
#elif ODRIVE_G4_USE_HALL_ENCODER
        encoders[i].config_.mode = Encoder::MODE_HALL;
        encoders[i].config_.cpr = ODRIVE_G4_HALL_ENCODER_CPR;
        encoders[i].config_.calib_range = ODRIVE_G4_HALL_CALIB_RANGE;
        encoders[i].config_.use_index = false;
        encoders[i].config_.pre_calibrated = false;
        encoders[i].config_.hall_polarity_calibrated = false;
        encoders[i].config_.direction = 0;
#endif
        axes[i].sensorless_estimator_.config_ = {};
        axes[i].controller_.config_ = {};
        axes[i].controller_.config_.load_encoder_axis = i;
#if ODRIVE_G4_USE_HALL_ENCODER
        axes[i].controller_.config_.pos_gain = ODRIVE_G4_HALL_BRINGUP_POS_GAIN;
        axes[i].controller_.config_.vel_gain = ODRIVE_G4_HALL_BRINGUP_VEL_GAIN;
        axes[i].controller_.config_.vel_integrator_gain = ODRIVE_G4_HALL_BRINGUP_VEL_INTEGRATOR_GAIN;
        axes[i].controller_.config_.vel_limit = ODRIVE_G4_HALL_BRINGUP_VEL_LIMIT_TURNS_PER_SEC;
        axes[i].controller_.config_.enable_overspeed_error =
            !ODRIVE_G4_HALL_BRINGUP_DISABLE_OVERSPEED_ERROR;
        axes[i].controller_.config_.enable_torque_mode_vel_limit = false;
#endif
        axes[i].trap_traj_.config_ = {};
        axes[i].min_endstop_.config_ = {};
        axes[i].max_endstop_.config_ = {};
        axes[i].mechanical_brake_.config_ = {};
        motors[i].config_ = {};
#if ODRIVE_G4_USE_PRECALIBRATED_CONFIG
        motors[i].config_.pre_calibrated = true;
        motors[i].config_.pole_pairs = ODRIVE_G4_MOTOR_POLE_PAIRS;
        motors[i].config_.phase_resistance = ODRIVE_G4_MOTOR_PHASE_RESISTANCE_OHM;
        motors[i].config_.phase_inductance = ODRIVE_G4_MOTOR_PHASE_INDUCTANCE_H;
        motors[i].config_.torque_constant = ODRIVE_G4_MOTOR_TORQUE_CONSTANT_NM_PER_A;
        motors[i].config_.calibration_current = ODRIVE_G4_MOTOR_CALIBRATION_CURRENT_A;
        motors[i].config_.current_lim = ODRIVE_G4_MOTOR_CURRENT_LIMIT_A;
        motors[i].config_.requested_current_range = ODRIVE_G4_MOTOR_REQUESTED_CURRENT_RANGE_A;
        motors[i].config_.current_control_bandwidth = ODRIVE_G4_CURRENT_CONTROL_BANDWIDTH_RAD_S;
#endif
        motors[i].fet_thermistor_.config_ = {};
        motors[i].motor_thermistor_.config_ = {};
        axes[i].clear_config();
#if ODRIVE_G4_USE_BRINGUP_LOCKIN_CONFIG
#if ODRIVE_G4_USE_KTH7824_ENCODER
        axes[i].config_.calibration_lockin.current = ODRIVE_G4_KTH7824_CALIBRATION_CURRENT_A;
        axes[i].config_.calibration_lockin.ramp_time = 0.5f;
        axes[i].config_.calibration_lockin.ramp_distance = 3.14159265359f;
        axes[i].config_.calibration_lockin.accel = ODRIVE_G4_KTH7824_CALIBRATION_ACCEL_RAD_S2;
        axes[i].config_.calibration_lockin.vel = ODRIVE_G4_KTH7824_CALIBRATION_VEL_RAD_S;
        axes[i].config_.calibration_lockin.finish_on_vel = false;
        axes[i].config_.calibration_lockin.finish_on_distance = false;
        axes[i].config_.calibration_lockin.finish_on_enc_idx = false;
#else
        axes[i].config_.calibration_lockin.current = ODRIVE_G4_HALL_CALIBRATION_CURRENT_A;
        axes[i].config_.calibration_lockin.ramp_time = 0.5f;
        axes[i].config_.calibration_lockin.ramp_distance = 3.14159265359f;
        axes[i].config_.calibration_lockin.accel = ODRIVE_G4_HALL_CALIBRATION_ACCEL_RAD_S2;
        axes[i].config_.calibration_lockin.vel = ODRIVE_G4_HALL_CALIBRATION_VEL_RAD_S;
        axes[i].config_.calibration_lockin.finish_on_vel = false;
        axes[i].config_.calibration_lockin.finish_on_distance = false;
        axes[i].config_.calibration_lockin.finish_on_enc_idx = false;
#endif

        axes[i].config_.general_lockin.current = ODRIVE_G4_OPEN_LOOP_CURRENT_A;
        axes[i].config_.general_lockin.ramp_time = 0.5f;
        axes[i].config_.general_lockin.ramp_distance = 3.14159265359f;
        axes[i].config_.general_lockin.accel = ODRIVE_G4_OPEN_LOOP_ACCEL_RAD_S2;
        axes[i].config_.general_lockin.vel = ODRIVE_G4_OPEN_LOOP_VEL_RAD_S;
        axes[i].config_.general_lockin.finish_distance = 62.8318530718f;
        axes[i].config_.general_lockin.finish_on_vel = false;
        axes[i].config_.general_lockin.finish_on_distance = false;
        axes[i].config_.general_lockin.finish_on_enc_idx = false;
#endif
    }
}

static void apply_g4_bringup_overrides() {
#if ODRIVE_G4_RELAX_BUS_LIMITS_FOR_BRINGUP
    odrv.config_.dc_bus_undervoltage_trip_level = 0.0f;
    odrv.config_.dc_bus_overvoltage_trip_level = 100.0f;
    odrv.config_.dc_max_positive_current = 1000.0f;
    odrv.config_.dc_max_negative_current = -1000.0f;
    odrv.config_.max_regen_current = 1000.0f;
#endif
}

static bool config_apply_all() {
    apply_g4_bringup_overrides();

    bool success = odrv.can_.apply_config();
    for (size_t i = 0; (i < AXIS_COUNT) && success; ++i) {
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

bool ODrive::save_configuration(void) {
    bool success;

    CRITICAL_SECTION() {
        bool any_armed = std::any_of(axes.begin(), axes.end(),
            [](auto& axis){ return axis.motor_.is_armed_; });
        if (any_armed) {
            return false;
        }

        size_t config_size = 0;
        success = config_manager.prepare_store()
               && config_write_all()
               && config_manager.start_store(&config_size)
               && config_write_all()
               && config_manager.finish_store();

        // FIXME: during save_configuration we might miss some interrupts
        // because the CPU gets halted during a flash erase. Missing events
        // (encoder updates, step/dir steps) is not good so to be sure we just
        // reboot.
        NVIC_SystemReset();
    }

    return success;
}

void ODrive::erase_configuration(void) {
    NVM_erase();

    // FIXME: this reboot is a workaround because we don't want the next save_configuration
    // to write back the old configuration from RAM to NVM. The proper action would
    // be to reset the values in RAM to default. However right now that's not
    // practical because several startup actions depend on the config. The
    // other problem is that the stack overflows if we reset to default here.
    NVIC_SystemReset();
}

void ODrive::enter_dfu_mode() {
    if ((hw_version_major_ == 3) && (hw_version_minor_ >= 5)) {
        __asm volatile ("CPSID I\n\t":::"memory"); // disable interrupts
        _reboot_cookie = 0xDEADBEEF;
        NVIC_SystemReset();
    } else {
        /*
        * DFU mode is only allowed on board version >= 3.5 because it can burn
        * the brake resistor FETs on older boards.
        * If you really want to use it on an older board, add 3.3k pull-down resistors
        * to the AUX_L and AUX_H signals and _only then_ uncomment these lines.
        */
        //__asm volatile ("CPSID I\n\t":::"memory"); // disable interrupts
        //_reboot_cookie = 0xDEADFE75;
        //NVIC_SystemReset();
    }
}

bool ODrive::any_error() {
    return error_ != ODrive::ERROR_NONE
        || std::any_of(axes.begin(), axes.end(), [](Axis& axis){
            return axis.error_ != Axis::ERROR_NONE
                || axis.motor_.error_ != Motor::ERROR_NONE
                || axis.sensorless_estimator_.error_ != SensorlessEstimator::ERROR_NONE
                || axis.encoder_.error_ != Encoder::ERROR_NONE
                || axis.controller_.error_ != Controller::ERROR_NONE;
        });
}

uint64_t ODrive::get_drv_fault() {
#if AXIS_COUNT == 1
    return motors[0].gate_driver_.get_error();
#elif AXIS_COUNT == 2
    return (uint64_t)motors[0].gate_driver_.get_error() | ((uint64_t)motors[1].gate_driver_.get_error() << 32ULL);
#else
    #error "not supported"
#endif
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

extern "C" {

void vApplicationStackOverflowHook(xTaskHandle *pxTask, signed portCHAR *pcTaskName) {
    for(auto& axis: axes){
        axis.motor_.disarm();
    }
    safety_critical_disarm_brake_resistor();
    for (;;); // TODO: safe action
}

void vApplicationIdleHook(void) {
    if (odrv.system_stats_.fully_booted) {
        odrv.system_stats_.uptime = xTaskGetTickCount();
        odrv.system_stats_.min_heap_space = xPortGetMinimumEverFreeHeapSize();

        uint32_t min_stack_space[AXIS_COUNT];
        std::transform(axes.begin(), axes.end(), std::begin(min_stack_space), [](auto& axis) { return uxTaskGetStackHighWaterMark((TaskHandle_t)axis.thread_id_) * sizeof(StackType_t); });
        odrv.system_stats_.max_stack_usage_axis = axes[0].stack_size_ - *std::min_element(std::begin(min_stack_space), std::end(min_stack_space));
        odrv.system_stats_.max_stack_usage_usb = stack_size_usb_thread - uxTaskGetStackHighWaterMark((TaskHandle_t)usb_thread) * sizeof(StackType_t);
        odrv.system_stats_.max_stack_usage_uart = stack_size_uart_thread - uxTaskGetStackHighWaterMark((TaskHandle_t)uart_thread) * sizeof(StackType_t);
        odrv.system_stats_.max_stack_usage_startup = stack_size_default_task - uxTaskGetStackHighWaterMark((TaskHandle_t)defaultTaskHandle) * sizeof(StackType_t);
        odrv.system_stats_.max_stack_usage_can = odrv.can_.stack_size_ - uxTaskGetStackHighWaterMark((TaskHandle_t)odrv.can_.thread_id_) * sizeof(StackType_t);
        odrv.system_stats_.max_stack_usage_analog =  stack_size_analog_thread - uxTaskGetStackHighWaterMark((TaskHandle_t)analog_thread) * sizeof(StackType_t);

        odrv.system_stats_.stack_size_axis = axes[0].stack_size_;
        odrv.system_stats_.stack_size_usb = stack_size_usb_thread;
        odrv.system_stats_.stack_size_uart = stack_size_uart_thread;
        odrv.system_stats_.stack_size_startup = stack_size_default_task;
        odrv.system_stats_.stack_size_can = odrv.can_.stack_size_;
        odrv.system_stats_.stack_size_analog = stack_size_analog_thread;

        odrv.system_stats_.prio_axis = osThreadGetPriority(axes[0].thread_id_);
        odrv.system_stats_.prio_usb = osThreadGetPriority(usb_thread);
        odrv.system_stats_.prio_uart = osThreadGetPriority(uart_thread);
        odrv.system_stats_.prio_startup = osThreadGetPriority(defaultTaskHandle);
        odrv.system_stats_.prio_can = osThreadGetPriority(odrv.can_.thread_id_);
        odrv.system_stats_.prio_analog = osThreadGetPriority(analog_thread);

        status_led_controller.update();
    }
}
}

/**
 * @brief Runs system-level checks that need to be as real-time as possible.
 * 
 * This function is called after every current measurement of every motor.
 * It should finish as quickly as possible.
 */
void ODrive::do_fast_checks() {
    if (!(vbus_voltage >= config_.dc_bus_undervoltage_trip_level))
        disarm_with_error(ERROR_DC_BUS_UNDER_VOLTAGE);
    if (!(vbus_voltage <= config_.dc_bus_overvoltage_trip_level))
        disarm_with_error(ERROR_DC_BUS_OVER_VOLTAGE);
}

/**
 * @brief Floats all power phases on the system (all motors and brake resistors).
 *
 * This should be called if a system level exception ocurred that makes it
 * unsafe to run power through the system in general.
 */
void ODrive::disarm_with_error(Error error) {
    CRITICAL_SECTION() {
        for (auto& axis: axes) {
            axis.motor_.disarm_with_error(Motor::ERROR_SYSTEM_LEVEL);
        }
        safety_critical_disarm_brake_resistor();
        error_ |= error;
    }
}

/**
 * @brief Runs the periodic sampling tasks
 * 
 * All components that need to sample real-world data should do it in this
 * function as it runs on a high interrupt priority and provides lowest possible
 * timing jitter.
 * 
 * All function called from this function should adhere to the following rules:
 *  - Try to use the same number of CPU cycles in every iteration.
 *    (reason: Tasks that run later in the function still want lowest possible timing jitter)
 *  - Use as few cycles as possible.
 *    (reason: The interrupt blocks other important interrupts (TODO: which ones?))
 *  - Not call any FreeRTOS functions.
 *    (reason: The interrupt priority is higher than the max allowed priority for syscalls)
 * 
 * Time consuming and undeterministic logic/arithmetic should live on
 * control_loop_cb() instead.
 */
void ODrive::sampling_cb() {
    n_evt_sampling_++;

    MEASURE_TIME(task_times_.sampling) {
        for (auto& axis: axes) {
            axis.encoder_.sample_now();
        }
    }
}

/**
 * @brief 控制环回调 —— FOC 一拍的完整编排（在 ControlLoop_IRQ 中调用）。
 *
 * ## 执行上下文
 *
 *   本函数运行在 ControlLoop_IRQHandler (TIM8_UP, NVIC 优先级 6) 中。
 *   - 不是 FreeRTOS 任务上下文 —— 不能调用 FreeRTOS API。
 *   - 优先级低于 TIM1_UP ISR (5)，高于 FreeRTOS syscall 阈值 (5)。
 *   - 每 ~282µs 执行一次（控制频率 ≈ 3.3 kHz）。
 *
 * ## 执行顺序（严格的流水线）
 *
 *   顺序至关重要！每一步的输出是下一步的输入，颠倒顺序会破坏数据流:
 *
 *   阶段 0: 控制环杂项 (control_loop_misc)
 *     0a. reset 所有 OutputPort ── 标记数据"陈旧"（新鲜度门卫）
 *     0b. uart_poll()             ── 当前为空桩
 *     0c. oscilloscope_.update() ── 软件示波器采样（禁用中）
 *
 *   阶段 1: 限位开关更新 (endstop_update)
 *     → 必须在 encoder 更新之前执行，因为限位开关检测依赖 GPIO 采样
 *
 *   阶段 2: 系统检查 (control_loop_checks)
 *     → 过压/欠压/看门狗/编码器故障/其他轴级错误
 *     → 任一项不通过 → disarm 电机
 *
 *   阶段 3: 传感器数据采集
 *     3a. 热敏电阻更新 (thermistor_update)
 *     3b. 编码器更新 (encoder_update) ── 从 raw count 算出位置/速度
 *     → 两个轴的编码器都在此处理完毕，因为后续控制可能交叉引用
 *
 *   阶段 4: 控制算法（逐轴串行执行）
 *     4a. 无感估算器更新 (sensorless_estimator)
 *     4b. 控制器更新 (controller_update)    ── 位置/速度/力矩级联 PID
 *     4c. 开环控制器更新 (open_loop_controller)
 *     4d. 电机状态更新 (motor_update)        ── 状态机 + 力矩处理
 *     4e. 电流环更新 (current_controller)    ── FOC + Park/反Park + SVPWM
 *
 *   阶段 5: 通知轴线程
 *     → osSignalSet 发出信号，唤醒轴状态机线程
 *
 *   阶段 6: 更新错误 GPIO
 *     → 将 any_error() 状态反映到硬件引脚
 *
 * ## 数据流概览
 *
 *   encoder_.phase_ ──────► controller_.update() ──► torque_output_
 *   encoder_.phase_vel_ ───┘                            │
 *   encoder_.pos_estimate_                              ▼
 *                                              motor_.update()
 *                                                    │
 *                                              Idq_setpoint_
 *                                                    │
 *                                                    ▼
 *                                   current_control_.update()
 *                                        (FOC + SVPWM)
 *                                        → PWM CCR 寄存器
 *
 * @param timestamp 控制环时间戳 [HCLK ticks]，由 TIM1 ISR 传入。
 *                  用于同步电流采样时刻与 PWM 输出时刻的时间差。
 */
void ODrive::control_loop_cb(uint32_t timestamp) {
    last_update_timestamp_ = timestamp;
    n_evt_control_loop_++;  // 控制环事件计数器（调试/统计用）

    // ═══════════════════════════════════════════════════════════════════
    // 阶段 0: 控制环杂项 (control_loop_misc)
    // ───────────────────────────────────────────────────────────────────
    // 在控制环最开头执行，不依赖任何传感器数据。
    //
    // 最重要的操作: reset 所有 OutputPort。
    //   每个 OutputPort 有一个 age_ 计数器。reset() 使 age_++，
    //   后续如果某模块未更新该端口（因为故障、跳过、或故意不更新），
    //   下游通过 present() 读会得到 nullopt —— 避免静默使用旧数据。
    //
    //   TODO: 应该用一个可配置的组件列表来管理这些 reset，
    //         而不是硬编码枚举每个端口。
    // ═══════════════════════════════════════════════════════════════════
    MEASURE_TIME(task_times_.control_loop_misc) {
        for (auto& axis: axes) {
            // ── ACIM（异步感应电机）估算器输出 ──
            axis.acim_estimator_.slip_vel_.reset();
            axis.acim_estimator_.stator_phase_vel_.reset();
            axis.acim_estimator_.stator_phase_.reset();

            // ── 控制器输出（力矩指令）──
            axis.controller_.torque_output_.reset();

            // ── 编码器输出（位置/速度估计）──
            axis.encoder_.phase_.reset();
            axis.encoder_.phase_vel_.reset();
            axis.encoder_.pos_estimate_.reset();
            axis.encoder_.vel_estimate_.reset();
            axis.encoder_.pos_circular_.reset();

            // ── 电机 FOC 设定值 ──
            axis.motor_.Vdq_setpoint_.reset();
            axis.motor_.Idq_setpoint_.reset();

            // ── 开环控制器输出 ──
            axis.open_loop_controller_.Idq_setpoint_.reset();
            axis.open_loop_controller_.Vdq_setpoint_.reset();
            axis.open_loop_controller_.phase_.reset();
            axis.open_loop_controller_.phase_vel_.reset();
            axis.open_loop_controller_.total_distance_.reset();

            // ── 无感估算器输出 ──
            axis.sensorless_estimator_.phase_.reset();
            axis.sensorless_estimator_.phase_vel_.reset();
            axis.sensorless_estimator_.vel_estimate_.reset();
        }

        // 串口轮询（桩）—— 如果将来恢复 UART ASCII 协议，命令在此处理
        uart_poll();

        // 软件示波器采样 —— trigger_src_ 和 data_src_ 当前均为 nullptr（禁用）
        odrv.oscilloscope_.update();
    }

    // ═══════════════════════════════════════════════════════════════════
    // 阶段 1: 限位开关更新 (endstop_update)
    // ───────────────────────────────────────────────────────────────────
    // 读取限位开关 GPIO 的采样值，更新触发状态。
    // 必须在 encoder 更新之前完成，因为 endstop 状态可能影响
    // 编码器的方向判断或位置复位。
    // ═══════════════════════════════════════════════════════════════════
    for (auto& axis : axes) {
        MEASURE_TIME(axis.task_times_.endstop_update) {
            axis.min_endstop_.update();   // 下限位（负方向）
            axis.max_endstop_.update();   // 上限位（正方向）
        }
    }

    // ═══════════════════════════════════════════════════════════════════
    // 阶段 2: 系统安全检查 (control_loop_checks)
    // ───────────────────────────────────────────────────────────────────
    // 在所有传感器更新完成后、控制算法执行前进行检查。
    // 这样能确保如果本周期传感器数据有异常，控制算法不会基于
    // 错误数据产生危险输出。
    //
    // do_checks(): 检查过压/欠压/编码器故障/相电流异常等
    // watchdog_check(): 检查看门狗是否超时未喂
    //
    // 任一不通过 → 立即 disarm（硬件关 PWM）
    // ═══════════════════════════════════════════════════════════════════
    MEASURE_TIME(task_times_.control_loop_checks) {
        for (auto& axis: axes) {
            // 检查轴级错误和子组件错误
            bool checks_ok = axis.do_checks(timestamp);

            // 检查看门狗计数器是否已归零（即是否长时间未喂狗）
            bool watchdog_ok = axis.watchdog_check();

            // 任何一项不通过 → 紧急下电
            if (!checks_ok || !watchdog_ok) {
                axis.motor_.disarm();
            }
        }
    }

    // ═══════════════════════════════════════════════════════════════════
    // 阶段 3: 传感器数据采集（先温度，后编码器）
    // ───────────────────────────────────────────────────────────────────
    // 两个轴的编码器在此全部更新完毕，因为后续控制算法可能交叉引用
    // 另一个轴的编码器估计值（例如电子齿轮、同步控制等场景）。
    // ═══════════════════════════════════════════════════════════════════
    for (auto& axis: axes) {
        // 3a. 热敏电阻更新 —— MOSFET 温度和电机温度
        //     内部进行过温检测，超限时设置对应 error 位
        MEASURE_TIME(axis.task_times_.thermistor_update) {
            axis.motor_.fet_thermistor_.update();
            axis.motor_.motor_thermistor_.update();
        }

        // 3b. 编码器更新 —— 从 sample_now() 锁定的 raw count 计算:
        //       - phase_ (电角度)
        //       - phase_vel_ (电角速度)
        //       - pos_estimate_ (机械位置估计)
        //       - vel_estimate_ (机械速度估计)
        //     内部使用 PLL 做速度估计（带宽由 config_.bandwidth 决定）
        MEASURE_TIME(axis.task_times_.encoder_update)
            axis.encoder_.update();
    }

    // ═══════════════════════════════════════════════════════════════════
    // 阶段 4: 控制算法（逐轴串行、严格顺序）
    // ───────────────────────────────────────────────────────────────────
    // 顺序不可颠倒 —— 每个步骤的输出是下一步的输入:
    //
    //   sensorless → phase/vel ──► controller → torque ──► motor → Idq
    //        │                                                    │
    //        └── encoder → phase/vel ──┘                          │
    //                                                              ▼
    //                                        current_control → FOC → SVPWM
    //
    // 开环控制器 (open_loop_controller) 与主控制器并行:
    //   当电机未进入闭环时，open_loop 直接生成 angle 和 Idq，
    //   绕过 encoder 和 controller 的数据路径。
    // ═══════════════════════════════════════════════════════════════════
    for (auto& axis: axes) {
        // 4a. 无感估算器 —— 基于电流和电压估算转子位置和速度
        //     仅在 sensorless 模式下工作（enable_sensorless_mode=true）
        //     输出 phase_ 和 phase_vel_（覆盖或补充 encoder 的数据）
        MEASURE_TIME(axis.task_times_.sensorless_estimator_update)
            axis.sensorless_estimator_.update();

        // 4b. 控制器 —— 位置/速度/力矩级联控制
        //     - 读取 encoder 或 sensorless 的位置/速度
        //     - 根据 control_mode 执行对应级联:
        //         TORQUE:  setpoint → 直接输出力矩
        //         VELOCITY: setpoint → PI 速度环 → 力矩
        //         POSITION: setpoint → P 位置环 → PI 速度环 → 力矩
        //     - 输出 torque_output_（被 motor_.update() 消费）
        //     失败则置位 ERROR_CONTROLLER_FAILED
        MEASURE_TIME(axis.task_times_.controller_update) {
            if (!axis.controller_.update()) {
                axis.error_ |= Axis::ERROR_CONTROLLER_FAILED;
            }
        }

        // 4c. 开环控制器 —— 强拖/启动时用，直接生成旋转磁场
        //     输出自己计算的 phase + Idq_setpoint
        //     当电机闭环运行时，此模块应该输出全零或处于旁路状态
        MEASURE_TIME(axis.task_times_.open_loop_controller_update)
            axis.open_loop_controller_.update(timestamp);

        // 4d. 电机状态更新 —— 处理力矩设定、执行状态机转换
        //     - 从 controller_.torque_output_ 或 open_loop 取力矩
        //     - 按电机类型和方向转换为 Idq_setpoint_
        //     - 执行电流限幅、相电流平衡、刹车电阻等检查
        MEASURE_TIME(axis.task_times_.motor_update)
            axis.motor_.update(timestamp);

        // 4e. 电流环更新 (FieldOrientedController) —— FOC 核心
        //     - 通过 Idq_setpoint_ 读取目标 Id/Iq
        //     - Clarke: Ia,Ib,Ic → Iα,Iβ
        //     - Park:   Iα,Iβ + phase → Id,Iq
        //     - PI 控制: (Idq_setpoint - Idq_measured) → Vd,Vq
        //     - 反Park:  Vd,Vq + phase → Vα,Vβ
        //     - SVPWM:   Vα,Vβ → 三相 PWM 占空比
        //     - PWM 占空比通过 pwm_update_cb() 写入 TIM1 CCR
        //     输入源优先级: controller > open_loop > acim_estimator
        MEASURE_TIME(axis.task_times_.current_controller_update)
            axis.motor_.current_control_.update(timestamp);
    }

    // ═══════════════════════════════════════════════════════════════════
    // 阶段 5: 通知轴状态机线程
    // ───────────────────────────────────────────────────────────────────
    // 控制环 ISR 完成后，给每个轴的 FreeRTOS 线程发信号。
    // 轴线程 (run_state_machine_loop) 可能在等待这个信号，
    // 以便与控制环同步某些需要原子上下文的操作。
    // 信号位 0x0001 表示"完成了一拍控制环"。
    // ═══════════════════════════════════════════════════════════════════
    for (auto& axis: axes) {
        if (axis.thread_id_) {
            osSignalSet(axis.thread_id_, 0x0001);
        }
    }

    // ═══════════════════════════════════════════════════════════════════
    // 阶段 6: 更新错误 GPIO
    // ───────────────────────────────────────────────────────────────────
    // 将 any_error() 的状态反映到硬件错误指示引脚（例如外部 LED 或
    // 安全逻辑）。高电平 = 有错误，低电平 = 正常。
    // ═══════════════════════════════════════════════════════════════════
    get_gpio(odrv.config_.error_gpio_pin).write(odrv.any_error());
}


/** @brief For diagnostics only */
uint32_t ODrive::get_interrupt_status(int32_t irqn) {
    if ((irqn < -14) || (irqn >= 240)) {
        return 0xffffffff;
    }

    uint8_t priority = (irqn < -12)
        ? 0 // hard fault and NMI always have maximum priority
        : NVIC_GetPriority((IRQn_Type)irqn);
    uint32_t counter = GET_IRQ_COUNTER((IRQn_Type)irqn);
    bool is_enabled = (irqn < 0)
        ? true // processor interrupt vectors are always enabled
        : NVIC->ISER[(((uint32_t)(int32_t)irqn) >> 5UL)] & (uint32_t)(1UL << (((uint32_t)(int32_t)irqn) & 0x1FUL));
    
    return priority | ((counter & 0x7ffffff) << 8) | (is_enabled ? 0x80000000 : 0);
}

/** @brief For diagnostics only */
uint32_t ODrive::get_dma_status(uint8_t stream_num) {
#if defined(DMA1_Stream0) && defined(DMA_SxCR_CHSEL_Msk)
    DMA_Stream_TypeDef* streams[] = {
        DMA1_Stream0, DMA1_Stream1, DMA1_Stream2, DMA1_Stream3, DMA1_Stream4, DMA1_Stream5, DMA1_Stream6, DMA1_Stream7,
        DMA2_Stream0, DMA2_Stream1, DMA2_Stream2, DMA2_Stream3, DMA2_Stream4, DMA2_Stream5, DMA2_Stream6, DMA2_Stream7
    };
    if (stream_num >= 16) {
        return 0xffffffff;
    }
    DMA_Stream_TypeDef* stream = streams[stream_num];
    bool is_reset = (stream->CR == 0x00000000)
                 && (stream->NDTR == 0x00000000)
                 && (stream->PAR == 0x00000000)
                 && (stream->M0AR == 0x00000000)
                 && (stream->M1AR == 0x00000000)
                 && (stream->FCR == 0x00000021);
    uint8_t channel = ((stream->CR & DMA_SxCR_CHSEL_Msk) >> DMA_SxCR_CHSEL_Pos);
    uint8_t priority = ((stream->CR & DMA_SxCR_PL_Msk) >> DMA_SxCR_PL_Pos);
    return (is_reset ? 0 : 0x80000000) | ((channel & 0x7) << 2) | (priority & 0x3);
#else
    (void)stream_num;
    return 0;
#endif
}

uint32_t ODrive::get_gpio_states() {
    // TODO: get values that were sampled synchronously with the control loop
    uint32_t val = 0;
    for (size_t i = 0; i < GPIO_COUNT; ++i) {
        val |= ((gpios[i].read() ? 1UL : 0UL) << i);
    }
    return val;
}

/**
 * @brief Main thread started from main().
 */
static void rtos_main(void const*) {
    // Init USB device
#if !ODRIVE_G4_DISABLE_USB_FOR_FDCAN_PA11_PA12
    MX_USB_DEVICE_Init();
#endif


    // Start ADC for temperature measurements and user measurements
    start_general_purpose_adc();

    //osDelay(100);
    // Init communications (this requires the axis objects to be constructed)
    init_communication();

    // Start pwm-in compare modules
    // must happen after communication is initialized
    pwm0_input.init();

    // Set up the CS pins for absolute encoders (TODO: move to GPIO init switch statement)
    for(auto& axis : axes){
        if(axis.encoder_.config_.mode & Encoder::MODE_FLAG_ABS){
            axis.encoder_.abs_spi_cs_pin_init();
        }
    }

    // Try to initialized gate drivers for fault-free startup.
    // If this does not succeed, a fault will be raised and the idle loop will
    // periodically attempt to reinit the gate driver.
    for(auto& axis: axes){
        axis.motor_.setup();
    }

    for(auto& axis: axes){
        axis.encoder_.setup();
    }

    for(auto& axis: axes){
        axis.acim_estimator_.idq_src_.connect_to(&axis.motor_.Idq_setpoint_);
    }

    // Start PWM and enable adc interrupts/callbacks
    start_adc_pwm();
    start_analog_thread();

    // Wait for up to 2s for motor to become ready to allow for error-free
    // startup. This delay gives the current sensor calibration time to
    // converge. If the DRV chip is unpowered, the motor will not become ready
    // but we still enter idle state.
    for (size_t i = 0; i < 2000; ++i) {
        bool motors_ready = std::all_of(axes.begin(), axes.end(), [](auto& axis) {
            return axis.motor_.current_meas_.has_value();
        });
        if (motors_ready) {
            break;
        }
        osDelay(1);
    }

    for (auto& axis: axes) {
        axis.sensorless_estimator_.error_ &= ~SensorlessEstimator::ERROR_UNKNOWN_CURRENT_MEASUREMENT;
    }

    // Start state machine threads. Each thread will go through various calibration
    // procedures and then run the actual controller loops.
    // TODO: generalize for AXIS_COUNT != 2
    for (size_t i = 0; i < AXIS_COUNT; ++i) {
        axes[i].start_thread();
    }

    odrv.system_stats_.fully_booted = true;
#if ODRIVE_G4_ENABLE_DEBUG_NVM_COMMANDS
    start_debug_nvm_thread();
#endif
#if ODRIVE_G4_ENABLE_CANOPEN_NODE
    odrive_canopen_node_start();
#endif

    // Main thread finished starting everything and can delete itself now (yes this is legal).
    vTaskDelete((TaskHandle_t)defaultTaskHandle);
}

/**
 * @brief Carries out early startup tasks that need to run before any static
 * initializers.
 * This function gets called from the startup assembly code.
 */
extern "C" void early_start_checks(void) {
    if(_reboot_cookie == 0xDEADFE75) {
        /* The STM DFU bootloader enables internal pull-up resistors on PB10 (AUX_H)
        * and PB11 (AUX_L), thereby causing shoot-through on the brake resistor
        * FETs and obliterating them unless external 3.3k pull-down resistors are
        * present. Pull-downs are only present on ODrive 3.5 or newer.
        * On older boards we disable DFU by default but if the user insists
        * there's only one thing left that might save it: time.
        * The brake resistor gate driver needs a certain 10V supply (GVDD) to
        * make it work. This voltage is supplied by the motor gate drivers which get
        * disabled at system reset. So over time GVDD voltage _should_ below
        * dangerous levels. This is completely handwavy and should not be relied on
        * so you are on your own on if you ignore this warning.
        *
        * This loop takes 5 cycles per iteration and at this point the system runs
        * on the internal 16MHz RC oscillator so the delay is about 2 seconds.
        */
        for (size_t i = 0; i < (16000000UL / 5UL * 2UL); ++i) {
            __NOP();
        }
        _reboot_cookie = 0xDEADBEEF;
    }

    /* We could jump to the bootloader directly on demand without rebooting
    but that requires us to reset several peripherals and interrupts for it
    to function correctly. Therefore it's easier to just reset the entire chip. */
    if(_reboot_cookie == 0xDEADBEEF) {
        _reboot_cookie = 0xCAFEFEED;  //Reset bootloader trigger
        __set_MSP((uintptr_t)&_estack);
        // http://www.st.com/content/ccc/resource/technical/document/application_note/6a/17/92/02/58/98/45/0c/CD00264379.pdf/files/CD00264379.pdf
        void (*builtin_bootloader)(void) = (void (*)(void))(*((uint32_t *)0x1FFF0004));
        builtin_bootloader();
    }

    /* The bootloader might fail to properly clean up after itself,
    so if we're not sure that the system is in a clean state we
    just reset it again */
    if(_reboot_cookie != 42) {
        _reboot_cookie = 42;
        NVIC_SystemReset();
    }
}

/**
 * @brief Main entry point called from assembly startup code.
 */
extern "C" int main(void) {
    // This procedure of building a USB serial number should be identical
    // to the way the STM's built-in USB bootloader does it. This means
    // that the device will have the same serial number in normal and DFU mode.
    uint32_t uuid0 = *(uint32_t *)(UID_BASE + 0);
    uint32_t uuid1 = *(uint32_t *)(UID_BASE + 4);
    uint32_t uuid2 = *(uint32_t *)(UID_BASE + 8);
    uint32_t uuid_mixed_part = uuid0 + uuid2;
    serial_number = ((uint64_t)uuid_mixed_part << 16) | (uint64_t)(uuid1 >> 16);

    uint64_t val = serial_number;
    for (size_t i = 0; i < 12; ++i) {
        serial_number_str[i] = "0123456789ABCDEF"[(val >> (48-4)) & 0xf];
        val <<= 4;
    }
    serial_number_str[12] = 0;

    // Init low level system functions (clocks, flash interface)
    system_init();

    // Load configuration from NVM. This needs to happen after system_init()
    // since the flash interface must be initialized and before board_init()
    // since board initialization can depend on the config.
    size_t config_size = 0;
    bool success = config_manager.start_load()
            && config_read_all()
            && config_manager.finish_load(&config_size)
            && config_apply_all();
    if (success) {
        odrv.user_config_loaded_ = config_size;
    } else {
        config_clear_all();
        config_apply_all();
    }

    odrv.misconfigured_ = odrv.misconfigured_
            || (odrv.config_.enable_uart_a && !uart_a)
            || (odrv.config_.enable_uart_b && !uart_b)
            || (odrv.config_.enable_uart_c && !uart_c);

    // Init board-specific peripherals
    if (!board_init()) {
        for (;;); // TODO: handle properly
    }

    // Init GPIOs according to their configured mode
    for (size_t i = 0; i < GPIO_COUNT; ++i) {
        // Skip unavailable GPIOs
        if (!get_gpio(i)) {
            continue;
        }

        ODriveIntf::GpioMode mode = odrv.config_.gpio_modes[i];

        GPIO_InitTypeDef GPIO_InitStruct;
        GPIO_InitStruct.Pin = get_gpio(i).pin_mask_;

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
                    alternate_functions[i].begin(), alternate_functions[i].end(),
                    [mode](auto a) { return a.mode == mode; });

            if (it == alternate_functions[i].end()) {
                odrv.misconfigured_ = true; // this GPIO doesn't support the selected mode
                continue;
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
                GPIO_InitStruct.Pull = (i == 0) ? GPIO_PULLDOWN : GPIO_PULLUP; // this is probably swapped but imitates old behavior
                GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
                if (!odrv.config_.enable_uart_a) {
                    odrv.misconfigured_ = true;
                }
            } break;
            case ODriveIntf::GPIO_MODE_UART_B: {
                GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
                GPIO_InitStruct.Pull = (i == 0) ? GPIO_PULLDOWN : GPIO_PULLUP; // this is probably swapped but imitates old behavior
                GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
                if (!odrv.config_.enable_uart_b) {
                    odrv.misconfigured_ = true;
                }
            } break;
            case ODriveIntf::GPIO_MODE_UART_C: {
                GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
                GPIO_InitStruct.Pull = (i == 0) ? GPIO_PULLDOWN : GPIO_PULLUP; // this is probably swapped but imitates old behavior
                GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
                if (!odrv.config_.enable_uart_c) {
                    odrv.misconfigured_ = true;
                }
            } break;
            case ODriveIntf::GPIO_MODE_CAN_A: {
                GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
                GPIO_InitStruct.Pull = GPIO_NOPULL;
                GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
                if (!odrv.config_.enable_can_a) {
                    odrv.misconfigured_ = true;
                }
            } break;
            case ODriveIntf::GPIO_MODE_I2C_A: {
                GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
                GPIO_InitStruct.Pull = GPIO_PULLUP;
                GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
                if (!odrv.config_.enable_i2c_a) {
                    odrv.misconfigured_ = true;
                }
            } break;
            //case ODriveIntf::GPIO_MODE_SPI_A: { // TODO
            //} break;
            case ODriveIntf::GPIO_MODE_PWM: {
                GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
                GPIO_InitStruct.Pull = GPIO_PULLDOWN;
                GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
            } break;
            case ODriveIntf::GPIO_MODE_ENC0: {
                GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
                GPIO_InitStruct.Pull = GPIO_NOPULL;
                GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
            } break;
            case ODriveIntf::GPIO_MODE_ENC1: {
                GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
                GPIO_InitStruct.Pull = GPIO_NOPULL;
                GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
            } break;
            case ODriveIntf::GPIO_MODE_ENC2: {
                GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
                GPIO_InitStruct.Pull = GPIO_NOPULL;
                GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
            } break;
            case ODriveIntf::GPIO_MODE_MECH_BRAKE: {
                GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
                GPIO_InitStruct.Pull = GPIO_NOPULL;
                GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
            } break;
            case ODriveIntf::GPIO_MODE_STATUS: {
                GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
                GPIO_InitStruct.Pull = GPIO_NOPULL;
                GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
            } break;
            default: {
                odrv.misconfigured_ = true;
                continue;
            }
        }

        HAL_GPIO_Init(get_gpio(i).port_, &GPIO_InitStruct);
    }

    // Init usb irq binary semaphore, and start with no tokens by removing the starting one.
    osSemaphoreDef(sem_usb_irq);
    sem_usb_irq = osSemaphoreCreate(osSemaphore(sem_usb_irq), 1);
    osSemaphoreWait(sem_usb_irq, 0);

    // Create an event queue for UART
    osMessageQDef(uart_event_queue, 4, uint32_t);
    uart_event_queue = osMessageCreate(osMessageQ(uart_event_queue), NULL);

    // Create an event queue for USB
    osMessageQDef(usb_event_queue, 7, uint32_t);
    usb_event_queue = osMessageCreate(osMessageQ(usb_event_queue), NULL);

    osSemaphoreDef(sem_can);
    sem_can = osSemaphoreCreate(osSemaphore(sem_can), 1);
    osSemaphoreWait(sem_can, 0);

    // Create main thread
    osThreadDef(defaultTask, rtos_main, osPriorityNormal, 0, stack_size_default_task / sizeof(StackType_t));
    defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

    // Start scheduler
    osKernelStart();
    
    for (;;);
}

#endif
