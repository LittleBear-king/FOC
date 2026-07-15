#include <Platform/CANopen/canopen.hpp>

#if ODRIVE_G4_ENABLE_CANOPEN_NODE

#include "cmsis_os.h"
#include "fdcan.h"
#include <Platform/application.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

extern "C" {
#include "CANopen.h"
#include <OD.h>
}

volatile uint32_t odrv_canopen_status = 0U;
volatile uint32_t odrv_canopen_last_error = 0U;
volatile uint32_t odrv_canopen_nmt_state = 0U;
volatile uint32_t odrv_canopen_bridge_count = 0U;
volatile uint32_t odrv_canopen_bridge_controlword = 0U;
volatile uint32_t odrv_canopen_bridge_statusword = 0U;
volatile int32_t odrv_canopen_bridge_mode = 0;
volatile int32_t odrv_canopen_bridge_target_position = 0;
volatile int32_t odrv_canopen_bridge_target_velocity = 0;
volatile int32_t odrv_canopen_bridge_target_torque = 0;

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
enum {
    CIA402_MODE_PROFILE_POSITION = 1,
    CIA402_MODE_PROFILE_VELOCITY = 3,
    CIA402_MODE_PROFILE_TORQUE = 4,
    CIA402_MODE_CYCLIC_SYNC_POSITION = 8,
    CIA402_MODE_CYCLIC_SYNC_VELOCITY = 9,
    CIA402_MODE_CYCLIC_SYNC_TORQUE = 10,
};

static float odrive_canopen_from_i32_units(int32_t raw, float units_per_internal_unit)
{
    return (float)raw / units_per_internal_unit;
}

static int32_t odrive_canopen_to_i32_units(float value, float units_per_internal_unit)
{
    const float scaled = value * units_per_internal_unit;
    const float clamped = std::clamp(scaled,
                                     (float)std::numeric_limits<int32_t>::min(),
                                     (float)std::numeric_limits<int32_t>::max());
    return (int32_t)std::lroundf(clamped);
}

static int8_t odrive_canopen_default_mode_from_controller(const Controller& controller)
{
    switch (controller.config_.control_mode) {
        case Controller::CONTROL_MODE_POSITION_CONTROL:
            return CIA402_MODE_CYCLIC_SYNC_POSITION;
        case Controller::CONTROL_MODE_VELOCITY_CONTROL:
            return CIA402_MODE_CYCLIC_SYNC_VELOCITY;
        case Controller::CONTROL_MODE_TORQUE_CONTROL:
            return CIA402_MODE_CYCLIC_SYNC_TORQUE;
        default:
            return 0;
    }
}

static bool odrive_canopen_configure_controller_for_mode(Axis& axis, int8_t mode)
{
    Controller::ControlMode control_mode;
    Controller::InputMode input_mode = Controller::INPUT_MODE_PASSTHROUGH;

    switch (mode) {
        case CIA402_MODE_PROFILE_POSITION:
            control_mode = Controller::CONTROL_MODE_POSITION_CONTROL;
            input_mode = Controller::INPUT_MODE_POS_FILTER;
            break;

        case CIA402_MODE_CYCLIC_SYNC_POSITION:
            control_mode = Controller::CONTROL_MODE_POSITION_CONTROL;
            input_mode = Controller::INPUT_MODE_PASSTHROUGH;
            break;

        case CIA402_MODE_PROFILE_VELOCITY:
            control_mode = Controller::CONTROL_MODE_VELOCITY_CONTROL;
            input_mode = Controller::INPUT_MODE_VEL_RAMP;
            break;

        case CIA402_MODE_CYCLIC_SYNC_VELOCITY:
            control_mode = Controller::CONTROL_MODE_VELOCITY_CONTROL;
            input_mode = Controller::INPUT_MODE_PASSTHROUGH;
            break;

        case CIA402_MODE_PROFILE_TORQUE:
            control_mode = Controller::CONTROL_MODE_TORQUE_CONTROL;
            input_mode = Controller::INPUT_MODE_TORQUE_RAMP;
            break;

        case CIA402_MODE_CYCLIC_SYNC_TORQUE:
            control_mode = Controller::CONTROL_MODE_TORQUE_CONTROL;
            input_mode = Controller::INPUT_MODE_PASSTHROUGH;
            break;

        default:
            return false;
    }

    const bool control_mode_changed = axis.controller_.config_.control_mode != control_mode;
    axis.controller_.config_.control_mode = control_mode;
    axis.controller_.config_.input_mode = input_mode;

    if (control_mode_changed && !axis.controller_.control_mode_updated()) {
        return false;
    }

    OD_RAM.x6061_operationModeDisplay = mode;
    return true;
}

static void odrive_canopen_apply_targets(Axis& axis)
{
    const float target_position =
        odrive_canopen_from_i32_units(OD_RAM.x607A_targetPosition,
                                      ODRIVE_G4_CANOPEN_POSITION_UNITS_PER_TURN);
    const float target_velocity =
        odrive_canopen_from_i32_units(OD_RAM.x60FF_targetVelocity,
                                      ODRIVE_G4_CANOPEN_VELOCITY_UNITS_PER_TURN_PER_SEC);
    const float target_torque =
        (float)OD_RAM.x6071_targetTorque / ODRIVE_G4_CANOPEN_TORQUE_UNITS_PER_NM;

    axis.controller_.set_input_pos(target_position);
    axis.controller_.input_vel_ = target_velocity;
    axis.controller_.input_torque_ = target_torque;
}

static void odrive_canopen_update_actual_values(Axis& axis)
{
    const float pos = axis.encoder_.pos_estimate_.any().value_or(0.0f);
    const float vel = axis.encoder_.vel_estimate_.any().value_or(0.0f);

    OD_RAM.x6064_positionActual =
        odrive_canopen_to_i32_units(pos, ODRIVE_G4_CANOPEN_POSITION_UNITS_PER_TURN);
    OD_RAM.x606C_velocityActual =
        odrive_canopen_to_i32_units(vel, ODRIVE_G4_CANOPEN_VELOCITY_UNITS_PER_TURN_PER_SEC);
}

static void odrive_canopen_update_statusword(Axis& axis)
{
    uint16_t status = 0;
    const bool fault = odrv.any_error();
    const bool operation_enabled = axis.current_state_ == Axis::AXIS_STATE_CLOSED_LOOP_CONTROL
                                && axis.motor_.is_armed_
                                && !fault;

    if (fault) {
        status |= (1U << 3);  // fault
        status |= (1U << 6);  // switch on disabled
    } else {
        status |= (1U << 0);  // ready to switch on
        status |= (1U << 1);  // switched on
        status |= (1U << 5);  // quick stop inactive
        if (operation_enabled) {
            status |= (1U << 2);  // operation enabled
        }
        if (axis.current_state_ == Axis::AXIS_STATE_IDLE) {
            status |= (1U << 6);  // switch on disabled
        }
    }

    OD_RAM.x6041_statusWord = status;
    OD_RAM.x1001_errorRegister = fault ? CO_ERR_REG_GENERIC_ERR : 0U;
    odrv_canopen_bridge_statusword = status;
}

static void odrive_canopen_process_odrive_bridge()
{
    Axis& axis = axes[0];
    static uint16_t previous_controlword = 0U;

    odrv_canopen_bridge_count++;
    odrv_canopen_bridge_controlword = OD_RAM.x6040_controlWord;
    odrv_canopen_bridge_mode = OD_RAM.x6060_operationMode;
    odrv_canopen_bridge_target_position = OD_RAM.x607A_targetPosition;
    odrv_canopen_bridge_target_velocity = OD_RAM.x60FF_targetVelocity;
    odrv_canopen_bridge_target_torque = OD_RAM.x6071_targetTorque;

    odrive_canopen_update_actual_values(axis);

    const uint16_t controlword = OD_RAM.x6040_controlWord;
    const uint16_t rising_bits = (uint16_t)(controlword & ~previous_controlword);
    previous_controlword = controlword;

    if ((rising_bits & 0x0080U) != 0U) {
        odrv.clear_errors();
        axis.requested_state_ = Axis::AXIS_STATE_IDLE;
    }

    int8_t requested_mode = OD_RAM.x6060_operationMode;
    if (requested_mode == 0) {
        requested_mode = odrive_canopen_default_mode_from_controller(axis.controller_);
    }

    const bool enable_operation = (controlword & 0x000FU) == 0x000FU;
    if (enable_operation && !odrv.any_error()) {
        if (odrive_canopen_configure_controller_for_mode(axis, requested_mode)) {
            odrive_canopen_apply_targets(axis);
            if (axis.current_state_ != Axis::AXIS_STATE_CLOSED_LOOP_CONTROL) {
                axis.requested_state_ = Axis::AXIS_STATE_CLOSED_LOOP_CONTROL;
            }
        }
    } 
    // else if ((controlword & 0x000FU) != 0x000FU) {
    //     if (axis.current_state_ == Axis::AXIS_STATE_CLOSED_LOOP_CONTROL) {
    //         axis.requested_state_ = Axis::AXIS_STATE_IDLE;
    //     }
    // }

    odrive_canopen_update_statusword(axis);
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
        const_cast<char*>("canopen"), canopen_thread, osPriorityBelowNormal,
        0, stack_size_canopen_thread / sizeof(StackType_t)};
    canopen_thread_id = osThreadCreate(&thread_definition, nullptr);
}

#endif
