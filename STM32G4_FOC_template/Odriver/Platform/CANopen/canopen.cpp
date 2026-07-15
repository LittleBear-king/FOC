#include <Platform/CANopen/canopen.hpp>

#if ODRIVE_G4_ENABLE_CANOPEN_NODE

#include "cmsis_os.h"
#include "fdcan.h"
#include <Platform/application.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>

extern "C" {
#include "CANopen.h"
#include <OD.h>
}

volatile uint32_t odrv_canopen_status = 0U;
volatile uint32_t odrv_canopen_last_error = 0U;
volatile uint32_t odrv_canopen_nmt_state = 0U;

static constexpr uint32_t stack_size_canopen_thread =
    ODRIVE_CANOPEN_THREAD_STACK_SIZE_BYTES;
static osThreadId canopen_thread_id = 0;
static CO_t* co = nullptr;

enum {
    ODRV_CANOPEN_STATUS_STOPPED = 0,
    ODRV_CANOPEN_STATUS_ALLOCATED = 1,
    ODRV_CANOPEN_STATUS_CAN_READY = 2,
    ODRV_CANOPEN_STATUS_RUNNING = 3,
    ODRV_CANOPEN_STATUS_ERROR = 0x80000000U,
};

#if ODRIVE_G4_CANOPEN_ENABLE_ODRIVE_BRIDGE
static OD_extension_t mit_command_extension{};
static volatile bool mit_command_received = false;
static uint32_t last_mit_command_tick = 0U;

static uint32_t ticks_to_ms(uint32_t ticks)
{
    return static_cast<uint32_t>(
        (static_cast<uint64_t>(ticks) * 1000ULL) / configTICK_RATE_HZ);
}

static float unpack_value(uint32_t raw, uint8_t bits, float min, float max)
{
    if (min == -max && raw == (1UL << (bits - 1U))) {
        return 0.0f;
    }
    const float scale = static_cast<float>((1UL << bits) - 1UL);
    return min + static_cast<float>(raw) * (max - min) / scale;
}

static int16_t pack_feedback(float value, float range)
{
    if (!(range > 0.0f) || !std::isfinite(value)) {
        return 0;
    }
    return static_cast<int16_t>(std::lroundf(
        std::clamp(value / range, -1.0f, 1.0f) * 32767.0f));
}

static ODR_t write_mit_command(OD_stream_t* stream, const void* buffer,
                               OD_size_t count, OD_size_t* written)
{
    const ODR_t result = OD_writeOriginal(stream, buffer, count, written);
    if (result == ODR_OK) {
        mit_command_received = true;
    }
    return result;
}

static void apply_mit_command(Axis& axis)
{
    const uint64_t frame = OD_RAM.x2100_mitCommand;
    uint8_t data[8];
    for (uint8_t i = 0; i < 8; ++i) {
        data[i] = static_cast<uint8_t>(frame >> (8U * i));
    }

    const uint16_t p = (static_cast<uint16_t>(data[0]) << 8) | data[1];
    const uint16_t v = (static_cast<uint16_t>(data[2]) << 4) | (data[3] >> 4);
    const uint16_t kp = (static_cast<uint16_t>(data[3] & 0x0FU) << 8) | data[4];
    const uint16_t kd = (static_cast<uint16_t>(data[5]) << 4) | (data[6] >> 4);
    const uint16_t torque = (static_cast<uint16_t>(data[6] & 0x0FU) << 8) | data[7];

    auto& range = OD_RAM.x2120_MIT_RangeConfiguration;
    auto& command = OD_RAM.x2110_controlCommand;
    command.targetPosition = unpack_value(p, 16, range.positionMin, range.positionMax);
    command.targetVelocity = unpack_value(v, 12, range.velocityMin, range.velocityMax);
    command.kp = unpack_value(kp, 12, range.kpMin, range.kpMax);
    command.kd = unpack_value(kd, 12, range.kdMin, range.kdMax);
    command.targetTorque = unpack_value(torque, 12, range.torqueMin, range.torqueMax);
    command.commandTimestamp = xTaskGetTickCount();
    command.commandSequence++;

    const bool mode_changed =
        axis.controller_.config_.control_mode != Controller::CONTROL_MODE_TORQUE_CONTROL;
    axis.controller_.config_.control_mode = Controller::CONTROL_MODE_TORQUE_CONTROL;
    axis.controller_.config_.input_mode = Controller::INPUT_MODE_MIT;
    if (mode_changed) {
        axis.controller_.control_mode_updated();
    }
    axis.controller_.vel_integrator_torque_ = 0.0f;
    axis.controller_.set_input_pos(command.targetPosition);
    axis.controller_.input_vel_ = command.targetVelocity;
    axis.controller_.input_kp_ = command.kp;
    axis.controller_.input_kd_ = command.kd;
    axis.controller_.input_torque_ = command.targetTorque;
    last_mit_command_tick = xTaskGetTickCount();
}

static uint16_t make_status(const Axis& axis, bool watchdog_ok)
{
    uint16_t status = 1U << 0;
    if (axis.current_state_ == Axis::AXIS_STATE_CLOSED_LOOP_CONTROL) status |= 1U << 1;
    if (axis.motor_.is_armed_) status |= 1U << 2;
    if (odrv.any_error()) status |= 1U << 3;
    if (watchdog_ok) status |= 1U << 5;
    if (axis.encoder_.pos_estimate_valid_) status |= 1U << 6;
    if (axis.encoder_.vel_estimate_valid_) status |= 1U << 7;
    if (axis.motor_.is_calibrated_ && axis.encoder_.is_ready_) status |= 1U << 8;
    if (axis.controller_.trajectory_done_) status |= 1U << 9;
    return status;
}

static void update_feedback(Axis& axis, bool watchdog_ok)
{
    const float position = axis.encoder_.pos_estimate_.any().value_or(0.0f);
    const float velocity = axis.encoder_.vel_estimate_.any().value_or(0.0f);
    const float torque = axis.motor_.current_control_.Iq_measured_ * axis.motor_.config_.torque_constant;
    const uint16_t status = make_status(axis, watchdog_ok);
    auto& feedback_range = OD_RAM.x2121_feedbackRangeConfiguration;

    const uint16_t p = static_cast<uint16_t>(pack_feedback(position, feedback_range.positionFeedbackRange));
    const uint16_t v = static_cast<uint16_t>(pack_feedback(velocity, feedback_range.velocityFeedbackRange));
    const uint16_t t = static_cast<uint16_t>(pack_feedback(torque, feedback_range.torqueFeedbackRange));
    OD_RAM.x2101_jointFeedback = static_cast<uint64_t>(p)
        | (static_cast<uint64_t>(v) << 16)
        | (static_cast<uint64_t>(t) << 32)
        | (static_cast<uint64_t>(status) << 48);

    auto& runtime = OD_RAM.x2140_realTimeStatus;
    runtime.positionEstimate = position;
    runtime.velocityEstimate = velocity;
    runtime.torqueEstimate = torque;
    runtime.torqueCommand = axis.controller_.torque_setpoint_;
    runtime.iqMeasured = axis.motor_.current_control_.Iq_measured_;
    runtime.idMeasured = axis.motor_.current_control_.Id_measured_;
    runtime.busVoltage = odrv.vbus_voltage_;
    runtime.busCurrent = odrv.ibus_;
    runtime.axisState = static_cast<uint8_t>(axis.current_state_);
    runtime.statusWord = status;
    runtime.controlProfileActive = OD_RAM.x2000_deviceCommand.controlProfile;
    const uint32_t command_age_ms = ticks_to_ms(
        xTaskGetTickCount() - last_mit_command_tick);
    runtime.lastCommandAge = static_cast<uint16_t>(
        std::min<uint32_t>(command_age_ms, UINT16_MAX));

    auto& error = OD_RAM.x2141_error;
    const uint64_t motor_error = static_cast<uint64_t>(axis.motor_.error_);
    error.systemError = static_cast<uint32_t>(odrv.error_);
    error.axisError = static_cast<uint32_t>(axis.error_);
    error.motorErrorLow = static_cast<uint32_t>(motor_error);
    error.motorErrorHigh = static_cast<uint32_t>(motor_error >> 32);
    error.encoderError = static_cast<uint32_t>(axis.encoder_.error_);
    error.controllerError = static_cast<uint32_t>(axis.controller_.error_);
    error.CANopenError = odrv_canopen_last_error;
    OD_RAM.x1001_errorRegister = odrv.any_error() ? CO_ERR_REG_GENERIC_ERR : 0U;

    OD_RAM.x2300_calibrationAndHoming.calibrationState =
        static_cast<uint8_t>(axis.current_state_);
    OD_RAM.x2300_calibrationAndHoming.homingState =
        axis.current_state_ == Axis::AXIS_STATE_HOMING ? 1U : 0U;

    auto& encoder = OD_RAM.x2210_encoderParameters;
    encoder.encoderMode = static_cast<uint16_t>(axis.encoder_.config_.mode);
    encoder.CPR = static_cast<uint32_t>(axis.encoder_.config_.cpr);
    encoder.direction = static_cast<int8_t>(axis.encoder_.config_.direction);
    encoder.phaseOffset = axis.encoder_.config_.phase_offset;
    encoder.phaseOffsetFloat = axis.encoder_.config_.phase_offset_float;
    encoder.bandwidth = axis.encoder_.config_.bandwidth;
    encoder.calibrationRange = axis.encoder_.config_.calib_range;
    encoder.pre_calibrated = axis.encoder_.config_.pre_calibrated;
    encoder.SPI_ErrorRate = axis.encoder_.spi_error_rate_;

    OD_RAM.x2400_configurationStorage.configurationValid =
        odrv.user_config_loaded_ != 0U;
    OD_RAM.x2400_configurationStorage.configurationSize =
        odrv.user_config_loaded_;
}

static void process_device_commands(Axis& axis)
{
    static uint16_t last_sequence = 0U;
    auto& command = OD_RAM.x2000_deviceCommand;

    if (command.faultReset) {
        odrv.clear_errors();
        command.faultReset = false;
        OD_RAM.x2141_error.faultResetCounter++;
    }

    if (command.commandSequence != last_sequence) {
        last_sequence = command.commandSequence;
        command.lastAcceptedSequence = last_sequence;
        command.commandResult = 0U;
        if (command.deviceCommand == 1U) axis.requested_state_ = Axis::AXIS_STATE_IDLE;
        else if (command.deviceCommand == 2U) command.enableRequest = true;
        else if (command.deviceCommand == 3U) axis.requested_state_ = Axis::AXIS_STATE_FULL_CALIBRATION_SEQUENCE;
        else if (command.deviceCommand == 4U) axis.requested_state_ = Axis::AXIS_STATE_MOTOR_CALIBRATION;
        else if (command.deviceCommand == 5U) axis.requested_state_ = Axis::AXIS_STATE_ENCODER_OFFSET_CALIBRATION;
        else if (command.deviceCommand == 6U) axis.requested_state_ = Axis::AXIS_STATE_HOMING;
        else if (command.deviceCommand == 7U) odrv.clear_errors();
        else if (command.deviceCommand == 8U) odrv.save_configuration();
        else command.commandResult = 1U;
        command.deviceCommand = 0U;
    }

    auto& storage = OD_RAM.x2400_configurationStorage;
    if (storage.eraseConfiguration != 0U) {
        storage.eraseConfiguration = 0U;
        odrv.erase_configuration();
    }

    if (storage.reboot != 0U) {
        storage.reboot = 0U;
        odrv.reboot();
    }
}

static void odrive_canopen_process_odrive_bridge()
{
    Axis& axis = axes[0];
    if (mit_command_received) {
        mit_command_received = false;
        apply_mit_command(axis);
    }

    process_device_commands(axis);

    const uint32_t age_ticks = xTaskGetTickCount() - last_mit_command_tick;
    const uint32_t timeout_ticks = pdMS_TO_TICKS(
        OD_RAM.x2130_safetyAndWatchdog.commandWatchdogTimeout);
    const bool watchdog_ok = !OD_RAM.x2130_safetyAndWatchdog.commandWatchdogEnable
        || age_ticks <= timeout_ticks;
    const bool mit_control_active =
        OD_RAM.x2000_deviceCommand.enableRequest ||
        axis.current_state_ == Axis::AXIS_STATE_CLOSED_LOOP_CONTROL;

    if (mit_control_active && !watchdog_ok) {
        axis.controller_.input_torque_ = 0.0f;
        if (OD_RAM.x2130_safetyAndWatchdog.timeoutAction >= 2U) {
            OD_RAM.x2000_deviceCommand.enableRequest = false;
            axis.requested_state_ = Axis::AXIS_STATE_IDLE;
        }
    }

    if (OD_RAM.x2000_deviceCommand.enableRequest && watchdog_ok && !odrv.any_error()) {
        if (axis.current_state_ != Axis::AXIS_STATE_CLOSED_LOOP_CONTROL) {
            axis.requested_state_ = Axis::AXIS_STATE_CLOSED_LOOP_CONTROL;
        }
    } else if (axis.current_state_ == Axis::AXIS_STATE_CLOSED_LOOP_CONTROL) {
        axis.requested_state_ = Axis::AXIS_STATE_IDLE;
    }

    update_feedback(axis, watchdog_ok);
}
#endif

static void odrive_canopen_prepare_od()
{
    OD_PERSIST_COMM.x1000_deviceType = 0x00000000UL;
    OD_PERSIST_COMM.x1017_producerHeartbeatTime = ODRIVE_G4_CANOPEN_HEARTBEAT_MS;
    OD_PERSIST_COMM.x1018_identity.vendor_ID = 0x00000000UL;
    OD_PERSIST_COMM.x1018_identity.productCode = 0x0000431UL;
    OD_PERSIST_COMM.x1018_identity.revisionNumber = 0x00000001UL;
    OD_PERSIST_COMM.x1018_identity.serialNumber = *(uint32_t*)UID_BASE;

    OD_RAM.x2000_deviceCommand.deviceCommand = 0U;
    OD_RAM.x2000_deviceCommand.commandSequence = 0U;
    OD_RAM.x2000_deviceCommand.lastAcceptedSequence = 0U;
    OD_RAM.x2000_deviceCommand.commandResult = 0U;
    OD_RAM.x2000_deviceCommand.controlProfile = 0U;
    OD_RAM.x2000_deviceCommand.enableRequest = false;
    OD_RAM.x2000_deviceCommand.faultReset = false;

    // The command source normally transmits every 8 ms. Keep enough margin
    // for CAN arbitration and RTOS scheduling, while still stopping quickly
    // when command communication is actually lost.
    OD_RAM.x2130_safetyAndWatchdog.commandWatchdogTimeout =
        ODRIVE_G4_CANOPEN_COMMAND_TIMEOUT_MS;

    /* Enable the generated asynchronous PDOs. CANopenNode adds Node-ID to
     * these predefined base identifiers during CO_CANopenInitPDO(). */
    OD_PERSIST_COMM.x1400_RPDOCommunicationParameter.COB_IDUsedByRPDO = 0x00000200UL;
    OD_PERSIST_COMM.x1400_RPDOCommunicationParameter.transmissionType = 254U;
    OD_PERSIST_COMM.x1400_RPDOCommunicationParameter.eventTimer = 0U;

    OD_PERSIST_COMM.x1800_TPDOCommunicationParameter.COB_IDUsedByTPDO = 0x40000180UL;
    OD_PERSIST_COMM.x1800_TPDOCommunicationParameter.transmissionType = 254U;
    OD_PERSIST_COMM.x1800_TPDOCommunicationParameter.inhibitTime = 0U;
    OD_PERSIST_COMM.x1800_TPDOCommunicationParameter.eventTimer = ODRIVE_G4_CANOPEN_TPDO_PERIOD_MS;
    OD_PERSIST_COMM.x1800_TPDOCommunicationParameter.SYNCStartValue = 0U;
}

static bool odrive_canopen_init_stack()
{
    uint32_t heap_used = 0U;
    uint32_t err_info = 0U;

    odrive_canopen_prepare_od();

    co = CO_new(nullptr, &heap_used);
    if (co == nullptr) {
        odrv_canopen_last_error = 1U;
        return false;
    }
    odrv_canopen_status = ODRV_CANOPEN_STATUS_ALLOCATED;

    CO_ReturnError_t err = CO_CANinit(co, &hfdcan1, (uint16_t)(ODRIVE_G4_CANOPEN_BAUDRATE / 1000UL));
    if (err != CO_ERROR_NO) {
        odrv_canopen_last_error = 0x1000U | (uint32_t)err;
        return false;
    }
    odrv_canopen_status = ODRV_CANOPEN_STATUS_CAN_READY;

    err = CO_CANopenInit(co,
                         nullptr,
                         nullptr,
                         OD,
                         nullptr,
                         CO_NMT_STARTUP_TO_OPERATIONAL |
                             CO_NMT_ERR_ON_ERR_REG |
                             CO_ERR_REG_GENERIC_ERR |
                             CO_ERR_REG_COMMUNICATION,
                         500U,
                         1000U,
                         500U,
                         false,
                         ODRIVE_G4_CANOPEN_NODE_ID,
                         &err_info);
    if (err != CO_ERROR_NO) {
        odrv_canopen_last_error = 0x20000000UL | ((uint32_t)err << 16U) | (err_info & 0xFFFFU);
        return false;
    }

#if ODRIVE_G4_CANOPEN_ENABLE_ODRIVE_BRIDGE
    mit_command_extension.object = nullptr;
    mit_command_extension.read = OD_readOriginal;
    mit_command_extension.write = write_mit_command;
    if (OD_extension_init(OD_ENTRY_H2100, &mit_command_extension) != ODR_OK) {
        odrv_canopen_last_error = 0x20800000UL;
        return false;
    }
#endif

    err = CO_CANopenInitPDO(co, co->em, OD, ODRIVE_G4_CANOPEN_NODE_ID, &err_info);
    if (err != CO_ERROR_NO) {
        odrv_canopen_last_error = 0x21000000UL | ((uint32_t)err << 16U) | (err_info & 0xFFFFU);
        return false;
    }

    CO_CANsetNormalMode(co->CANmodule);
    odrv_canopen_status = ODRV_CANOPEN_STATUS_RUNNING;
    return true;
}

static void canopen_thread(void const*)
{
    if (!odrive_canopen_init_stack()) {
        odrv_canopen_status = ODRV_CANOPEN_STATUS_ERROR;
        vTaskDelete(nullptr);
        return;
    }

    uint32_t last_tick = xTaskGetTickCount();

    for (;;) {
        const uint32_t now = xTaskGetTickCount();
        const uint32_t elapsed_ticks = now - last_tick;
        last_tick = now;
        const uint32_t elapsed_us = elapsed_ticks * (1000000UL / configTICK_RATE_HZ);

        CO_NMT_reset_cmd_t reset = CO_process(co, false, elapsed_us, nullptr);
        CO_CANmodule_process(co->CANmodule);
        odrv_canopen_nmt_state = (uint32_t)CO_NMT_getInternalState(co->NMT);

        CO_process_RPDO(co, false, elapsed_us, nullptr);

#if ODRIVE_G4_CANOPEN_ENABLE_ODRIVE_BRIDGE
        odrive_canopen_process_odrive_bridge();
#endif

        CO_process_TPDO(co, false, elapsed_us, nullptr);

        if (reset != CO_RESET_NOT) {
            odrv_canopen_last_error = 0x30000000UL | (uint32_t)reset;
        }

        osDelay(1);
    }
}

extern "C" void odrive_canopen_node_start(void)
{
    if (canopen_thread_id != 0) {
        return;
    }

    const osThreadDef_t thread_definition = {
        const_cast<char*>("canopen"), canopen_thread, osPriorityNormal,
        0, stack_size_canopen_thread / sizeof(StackType_t)};
    canopen_thread_id = osThreadCreate(&thread_definition, nullptr);
}

#endif
