#define __MAIN_CPP__
#include <Platform/application.hpp>

#include "usart.h"
#include <Platform/CANopen/canopen.hpp>
#include <MotorControl/controller.hpp>
#include <MotorControl/endstop.hpp>
#include <MotorControl/mechanical_brake.hpp>
#include <MotorControl/sensorless_estimator.hpp>
#include <MotorControl/trapTraj.hpp>

/*
* Convenience functions to load and store multiple objects from and to NVM.
* 
* The NVM stores consecutive one-to-one copies of arbitrary objects.
* The types of these objects are passed as template arguments to Config<Ts...>.
*/

/* Includes ------------------------------------------------------------------*/

#include <stdint.h>
#include <stdlib.h>

#include <Drivers/STM32/stm32_nvm.h>
#include "crc.hpp"


/* Private defines -----------------------------------------------------------*/
#define CONFIG_CRC16_INIT 0xabcd
#define CONFIG_CRC16_POLYNOMIAL 0x3d65

/* Private macros ------------------------------------------------------------*/
/* Private typedef -----------------------------------------------------------*/
/* Global constant data ------------------------------------------------------*/
/* Global variables ----------------------------------------------------------*/
/* Private constant data -----------------------------------------------------*/

// IMPORTANT: if you change, reorder or otherwise modify any of the fields in
// the config structs without changing its total length, make sure to increment this number:
static constexpr uint16_t config_version = 0x0002;

/* Private variables ---------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
/* Function implementations --------------------------------------------------*/

/**
 * @brief Manages configuration load and store operations from and to NVM
 * 
 * Usage:
 *  1. start_load()
 *  2. read() (as often needed)
 *  3. finish_load() (to see if all reads were successful and the CRC in the end is valid)
 * 
 *  1. prepare_store()
 *  2. write() (as often as needed)
 *  3. start_store()
 *  4. write() (same sequence as before)
 *  5. finish_store()
 * 
 * The two store passes are required in order to measure the size on the first
 * pass. If the size increases between the first and second pass, finish_store()
 * will return an error.
 */
class ConfigManager {
public:
    /**
     * @brief Starts a load operation. This can be called at any time, even half
     * way through a previous load operation.
     */
    bool start_load(uint16_t version = config_version) {
        if (NVM_init() != 0) {
            return (load_state = kLoadStateFailed), false;
        }
        load_offset = 0;
        load_crc16 = CONFIG_CRC16_INIT ^ version;
        load_state = kLoadStateInProgress;
        return true;
    }

    /**
     * @brief Loads the next chunk from NVM.
     * Note that this may return true even if invalid data was read. The user
     * will know the final verdict by the return value of finish_load().
     */
    template<typename T>
    bool read(T* val) {
        if (load_state != kLoadStateInProgress) {
            return (load_state = kLoadStateFailed), false;
        }
        size_t size = sizeof(T);
        if (NVM_read(load_offset, (uint8_t *)val, size) != 0)
            return (load_state = kLoadStateFailed), false;
        load_crc16 = calc_crc16<CONFIG_CRC16_POLYNOMIAL>(load_crc16, (uint8_t *)val, size);
        load_offset += size;
        return true;
    }

    /**
     * @brief Checks the final state of the load operation.
     * If this function returns false, it is possible that previous read()
     * operations actually returned garbage.
     */
    bool finish_load(size_t* occupied_size) {
        if (occupied_size) {
            *occupied_size = load_offset + 2;
        }

        uint16_t crc16_calculated = load_crc16;
        uint16_t crc16_loaded;
        if (!read(&crc16_loaded)) {
            return (load_state = kLoadStateFailed), false;
        }
        bool result = (load_state == kLoadStateInProgress) && (crc16_loaded == crc16_calculated);
        load_state = kLoadStateIdle;
        return result;
    }

    /**
     * @brief Starts preparation of a new store operation.
     */
    bool prepare_store() {
        if (store_state != kStoreStateIdle) {
            // it might be possible to restart the store process from other states but let's be safe
            return (store_state = kStoreStateFailed), false;
        }
        store_offset = 0;
        store_crc16 = CONFIG_CRC16_INIT ^ config_version;
        store_state = kStoreStatePreparing;
        return true;
    }

    template<typename T>
    bool write(T* val) {
        if (store_state == kStoreStateInProgress) {
            if (NVM_write(store_offset, (uint8_t*)val, sizeof(T)) != 0) {
                return (store_state = kStoreStateFailed), false;
            }
        } else if (store_state != kStoreStatePreparing) {
            return (store_state = kStoreStateFailed), false;
        }
        store_crc16 = calc_crc16<CONFIG_CRC16_POLYNOMIAL>(store_crc16, (uint8_t *)val, sizeof(T));
        store_offset += sizeof(T);
        return true;
    }

    /**
     * @brief Finishes the prepare pass and starts the actual store pass.
     */
    bool start_store(size_t* occupied_size) {
        if (occupied_size) {
            *occupied_size = store_offset + 2;
        }

        if (store_state != kStoreStatePreparing) {
            return (store_state = kStoreStateFailed), false;
        }
        store_offset += 2; // account for CRC16
        if (store_offset > NVM_get_max_write_length()) {
            return (store_state = kStoreStateFailed), false;
        }
        if (NVM_start_write(store_offset) != 0) {
            return (store_state = kStoreStateFailed), false;
        }
        store_offset = 0;
        store_crc16 = CONFIG_CRC16_INIT ^ config_version;
        store_state = kStoreStateInProgress;
        return true;
    }

    /**
     * @brief Commits the store operation.
     * If this function succeeds, the new configuration was successfully saved.
     * If this function fails, the old configuration was not touched.
     */
    bool finish_store() {
        uint16_t crc16 = store_crc16;
        if (!write(&crc16)) {
            return (store_state = kStoreStateFailed), false;
        }
        if (NVM_commit() != 0) {
            return (store_state = kStoreStateFailed), false;
        }
        store_state = kStoreStateIdle;
        return true;
    }

    enum {
        kLoadStateIdle = 0,
        kLoadStateInProgress = 1,
        kLoadStateFailed = 2
    } load_state = kLoadStateIdle;
    size_t load_offset;
    size_t load_crc16;

    enum {
        kStoreStateIdle = 0,
        kStoreStatePreparing = 1,
        kStoreStateInProgress = 2,
        kStoreStateFailed = 3
    } store_state = kStoreStateIdle;
    size_t store_offset;
    size_t store_crc16;
};



extern "C" osThreadId defaultTaskHandle;

constexpr uint32_t stack_size_default_task =
    ODRIVE_STARTUP_THREAD_STACK_SIZE_BYTES;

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

namespace motorcontrol_platform {

Axis* axis_by_index(int32_t index)
{
    return (index >= 0 && index < AXIS_COUNT) ? &axes[index] : nullptr;
}

} // namespace motorcontrol_platform

uint8_t ucHeap[configTOTAL_HEAP_SIZE];

uint32_t _reboot_cookie __attribute__ ((section (".noinit")));
extern char _estack; // provided by the linker script


ODrive odrv{};

ConfigManager config_manager;

ODrive::ODrive()
    : otp_valid_(*(reinterpret_cast<const uint8_t*>(FLASH_OTP_BASE)) != 0xffU)
{
}

void ODrive::reboot()
{
    NVIC_SystemReset();
}

namespace {

bool config_read_axis_data() {
    bool success = true;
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

bool config_read_all() {
    return config_manager.read(&odrv.config_) &&
           config_read_axis_data();
}

static bool config_write_all() {
    bool success = config_manager.write(&odrv.config_);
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

bool config_store_all(size_t* config_size) {
    return config_manager.prepare_store() &&
           config_write_all() &&
           config_manager.start_store(config_size) &&
           config_write_all() &&
           config_manager.finish_store();
}

} // namespace

static void config_clear_all() {
    odrv.config_ = {};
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
        axes[i].controller_.config_.pos_gain = ODRIVE_G4_HALL_POS_GAIN;
        axes[i].controller_.config_.vel_gain = ODRIVE_G4_HALL_VEL_GAIN;
        axes[i].controller_.config_.vel_integrator_gain = ODRIVE_G4_HALL_VEL_INTEGRATOR_GAIN;
        axes[i].controller_.config_.vel_limit = ODRIVE_G4_HALL_VEL_LIMIT_TURNS_PER_SEC;
        axes[i].controller_.config_.enable_overspeed_error =
            ODRIVE_G4_HALL_ENABLE_OVERSPEED_ERROR;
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
#if ODRIVE_G4_USE_PRODUCT_LOCKIN_CONFIG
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

bool ODrive::save_configuration(void) {
    bool success;

    CRITICAL_SECTION() {
        bool any_armed = std::any_of(axes.begin(), axes.end(),
            [](auto& axis){ return axis.motor_.is_armed_; });
        if (any_armed) {
            return false;
        }

        size_t config_size = 0;
        success = config_store_all(&config_size);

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
    return motorcontrol_platform::gate_driver_error();
#elif AXIS_COUNT == 2
    return motorcontrol_platform::gate_driver_error();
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
        odrv.system_stats_.max_stack_usage_startup = stack_size_default_task - uxTaskGetStackHighWaterMark((TaskHandle_t)defaultTaskHandle) * sizeof(StackType_t);

        odrv.system_stats_.stack_size_axis = axes[0].stack_size_;
        odrv.system_stats_.stack_size_startup = stack_size_default_task;

        odrv.system_stats_.prio_axis = osThreadGetPriority(
            static_cast<osThreadId>(axes[0].thread_id_));
        odrv.system_stats_.prio_startup = osThreadGetPriority(defaultTaskHandle);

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
    if (!(vbus_voltage_ >= config_.dc_bus_undervoltage_trip_level))
        disarm_with_error(ERROR_DC_BUS_UNDER_VOLTAGE);
    if (!(vbus_voltage_ <= config_.dc_bus_overvoltage_trip_level))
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

    get_gpio(odrv.config_.error_gpio_pin).write(odrv.any_error());
}


/**
 * @brief Main thread started from main().
 */
static void rtos_main(void const*) {
    //osDelay(100);
    // Init communications (this requires the axis objects to be constructed)

    // Try to initialized gate drivers for fault-free startup.
    // If this does not succeed, a fault will be raised and the idle loop will
    // periodically attempt to reinit the gate driver.
    for(auto& axis: axes){
        axis.motor_.setup();
    }

    for(auto& axis: axes){
        axis.encoder_.setup();
    }

    // Start PWM and enable adc interrupts/callbacks
    start_adc_pwm();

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
    odrv.serial_number_ =
        (static_cast<uint64_t>(uuid_mixed_part) << 16) |
        static_cast<uint64_t>(uuid1 >> 16);

    // Init low level system functions (clocks, flash interface)
    system_init();

    // Load configuration from NVM. This needs to happen after system_init()
    // since the flash interface must be initialized and before board_init()
    // since board initialization can depend on the config.
    size_t config_size = 0;
    bool success = config_manager.start_load()
            && config_read_all()
            && config_manager.finish_load(&config_size);

    success = success && config_apply_all();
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

    // Create main thread
    const osThreadDef_t default_task_definition = {
        const_cast<char*>("defaultTask"), rtos_main, osPriorityNormal, 0,
        stack_size_default_task / sizeof(StackType_t)};
    defaultTaskHandle = osThreadCreate(&default_task_definition, nullptr);

    // Start scheduler
    osKernelStart();
    
    for (;;);
}
