#ifndef __MOTOR_HPP
#define __MOTOR_HPP

#include <cmath>
#include <limits>

class Axis; // declared in axis.hpp
class Motor;

#include "odrive_types.hpp"
#include "foc.hpp"
#include <Platform/platform.hpp>
#include "thermistor.hpp"

class Motor {
public:
    using Error = ODriveIntf::MotorIntf::Error;
    static constexpr Error ERROR_NONE = ODriveIntf::MotorIntf::ERROR_NONE;
    static constexpr Error ERROR_PHASE_RESISTANCE_OUT_OF_RANGE = ODriveIntf::MotorIntf::ERROR_PHASE_RESISTANCE_OUT_OF_RANGE;
    static constexpr Error ERROR_PHASE_INDUCTANCE_OUT_OF_RANGE = ODriveIntf::MotorIntf::ERROR_PHASE_INDUCTANCE_OUT_OF_RANGE;
    static constexpr Error ERROR_DRV_FAULT = ODriveIntf::MotorIntf::ERROR_DRV_FAULT;
    static constexpr Error ERROR_CONTROL_DEADLINE_MISSED = ODriveIntf::MotorIntf::ERROR_CONTROL_DEADLINE_MISSED;
    static constexpr Error ERROR_MODULATION_MAGNITUDE = ODriveIntf::MotorIntf::ERROR_MODULATION_MAGNITUDE;
    static constexpr Error ERROR_CURRENT_SENSE_SATURATION = ODriveIntf::MotorIntf::ERROR_CURRENT_SENSE_SATURATION;
    static constexpr Error ERROR_CURRENT_LIMIT_VIOLATION = ODriveIntf::MotorIntf::ERROR_CURRENT_LIMIT_VIOLATION;
    static constexpr Error ERROR_MODULATION_IS_NAN = ODriveIntf::MotorIntf::ERROR_MODULATION_IS_NAN;
    static constexpr Error ERROR_MOTOR_THERMISTOR_OVER_TEMP = ODriveIntf::MotorIntf::ERROR_MOTOR_THERMISTOR_OVER_TEMP;
    static constexpr Error ERROR_FET_THERMISTOR_OVER_TEMP = ODriveIntf::MotorIntf::ERROR_FET_THERMISTOR_OVER_TEMP;
    static constexpr Error ERROR_TIMER_UPDATE_MISSED = ODriveIntf::MotorIntf::ERROR_TIMER_UPDATE_MISSED;
    static constexpr Error ERROR_CURRENT_MEASUREMENT_UNAVAILABLE = ODriveIntf::MotorIntf::ERROR_CURRENT_MEASUREMENT_UNAVAILABLE;
    static constexpr Error ERROR_CONTROLLER_FAILED = ODriveIntf::MotorIntf::ERROR_CONTROLLER_FAILED;
    static constexpr Error ERROR_I_BUS_OUT_OF_RANGE = ODriveIntf::MotorIntf::ERROR_I_BUS_OUT_OF_RANGE;
    static constexpr Error ERROR_BRAKE_RESISTOR_DISARMED = ODriveIntf::MotorIntf::ERROR_BRAKE_RESISTOR_DISARMED;
    static constexpr Error ERROR_SYSTEM_LEVEL = ODriveIntf::MotorIntf::ERROR_SYSTEM_LEVEL;
    static constexpr Error ERROR_BAD_TIMING = ODriveIntf::MotorIntf::ERROR_BAD_TIMING;
    static constexpr Error ERROR_UNKNOWN_PHASE_ESTIMATE = ODriveIntf::MotorIntf::ERROR_UNKNOWN_PHASE_ESTIMATE;
    static constexpr Error ERROR_UNKNOWN_PHASE_VEL = ODriveIntf::MotorIntf::ERROR_UNKNOWN_PHASE_VEL;
    static constexpr Error ERROR_UNKNOWN_TORQUE = ODriveIntf::MotorIntf::ERROR_UNKNOWN_TORQUE;
    static constexpr Error ERROR_UNKNOWN_CURRENT_COMMAND = ODriveIntf::MotorIntf::ERROR_UNKNOWN_CURRENT_COMMAND;
    static constexpr Error ERROR_UNKNOWN_CURRENT_MEASUREMENT = ODriveIntf::MotorIntf::ERROR_UNKNOWN_CURRENT_MEASUREMENT;
    static constexpr Error ERROR_UNKNOWN_VBUS_VOLTAGE = ODriveIntf::MotorIntf::ERROR_UNKNOWN_VBUS_VOLTAGE;
    static constexpr Error ERROR_UNKNOWN_VOLTAGE_COMMAND = ODriveIntf::MotorIntf::ERROR_UNKNOWN_VOLTAGE_COMMAND;
    static constexpr Error ERROR_UNKNOWN_GAINS = ODriveIntf::MotorIntf::ERROR_UNKNOWN_GAINS;
    static constexpr Error ERROR_CONTROLLER_INITIALIZING = ODriveIntf::MotorIntf::ERROR_CONTROLLER_INITIALIZING;
    static constexpr Error ERROR_UNBALANCED_PHASES = ODriveIntf::MotorIntf::ERROR_UNBALANCED_PHASES;

    using MotorType = ODriveIntf::MotorIntf::MotorType;
    static constexpr MotorType MOTOR_TYPE_HIGH_CURRENT = ODriveIntf::MotorIntf::MOTOR_TYPE_HIGH_CURRENT;
    static constexpr MotorType MOTOR_TYPE_GIMBAL = ODriveIntf::MotorIntf::MOTOR_TYPE_GIMBAL;
    static constexpr MotorType MOTOR_TYPE_ACIM = ODriveIntf::MotorIntf::MOTOR_TYPE_ACIM;


    // NOTE: for gimbal motors, all units of Nm are instead V.
    // example: vel_gain is [V/(turn/s)] instead of [Nm/(turn/s)]
    // example: current_lim and calibration_current will instead determine the maximum voltage applied to the motor.
    struct Config_t {
        bool pre_calibrated = false; // can be set to true to indicate that all values here are valid
        int32_t pole_pairs = 7;
        float calibration_current = 10.0f;    // [A]
        float resistance_calib_max_voltage = 2.0f; // [V] - You may need to increase this if this voltage isn't sufficient to drive calibration_current through the motor.
        float phase_inductance = 0.0f;        // to be set by measure_phase_inductance
        float phase_resistance = 0.0f;        // to be set by measure_phase_resistance
        float torque_constant = 0.04f;         // [Nm/A] for PM motors, [Nm/A^2] for induction motors. Equal to 8.27/Kv of the motor
        MotorType motor_type = MOTOR_TYPE_HIGH_CURRENT;
        // Read out max_allowed_current to see max supported value for current_lim.
        // float current_lim = 70.0f; //[A]
        float current_lim = 10.0f;          //[A]
        float current_lim_margin = 8.0f;    // Maximum violation of current_lim
        float torque_lim = std::numeric_limits<float>::infinity();           //[Nm]. 
        // Value used to compute shunt amplifier gains
        float requested_current_range = 60.0f; // [A]
        float current_control_bandwidth = 1000.0f;  // [rad/s]
        float inverter_temp_limit_lower = 100;
        float inverter_temp_limit_upper = 120;

        float acim_gain_min_flux = 10; // [A]
        float acim_autoflux_min_Id = 10; // [A]
        bool acim_autoflux_enable = false;
        float acim_autoflux_attack_gain = 10.0f;
        float acim_autoflux_decay_gain = 1.0f;
        
        bool R_wL_FF_enable = false; // Enable feedforwards for R*I and w*L*I terms
        bool bEMF_FF_enable = false; // Enable feedforward for bEMF

        float I_bus_hard_min = -INFINITY;
        float I_bus_hard_max = INFINITY;
        float I_leak_max = 0.1f;

        float dc_calib_tau = 0.2f;

        // custom property setters
        Motor* parent = nullptr;
        void set_pre_calibrated(bool value) {
            pre_calibrated = value;
            parent->is_calibrated_ = parent->is_calibrated_ || parent->config_.pre_calibrated;
        }
        void set_phase_inductance(float value) { phase_inductance = value; parent->update_current_controller_gains(); }
        void set_phase_resistance(float value) { phase_resistance = value; parent->update_current_controller_gains(); }
        void set_current_control_bandwidth(float value) { current_control_bandwidth = value; parent->update_current_controller_gains(); }
    };

    Motor(uint8_t current_sensor_mask,
          float shunt_conductance,
          OnboardThermistorCurrentLimiter& fet_thermistor,
          OffboardThermistorCurrentLimiter& motor_thermistor);

    bool arm(PhaseControlLaw<3>* control_law);
    void apply_pwm_timings(uint16_t timings[3], bool tentative);
    bool disarm(bool* was_armed = nullptr);
    bool apply_config();
    bool setup();

    void update_current_controller_gains();
    void disarm_with_error(Error error);
    bool do_checks(uint32_t timestamp);
    float effective_current_lim();
    float max_available_torque();
    std::optional<float> phase_current_from_adcval(uint32_t adc_value);
    bool measure_phase_resistance(float test_current, float max_voltage);
    bool measure_phase_inductance(float test_voltage);
    bool run_calibration();
    void update(uint32_t timestamp);

    // These functions are called as appropriate from the board.cpp file.
    void current_meas_cb(uint32_t timestamp, std::optional<Iph_ABC_t> current,
                         float bus_voltage);
    void dc_calib_cb(uint32_t timestamp, std::optional<Iph_ABC_t> current);
    void pwm_update_cb(uint32_t output_timestamp);

    // hardware config
    const uint8_t current_sensor_mask_;
    const float shunt_conductance_;
    OnboardThermistorCurrentLimiter& fet_thermistor_;
    OffboardThermistorCurrentLimiter& motor_thermistor_;

    Config_t config_;
    Axis* axis_ = nullptr; // set by Axis constructor

//private:

    uint32_t n_evt_current_measurement_ = 0;
    uint32_t n_evt_pwm_update_ = 0;

    // variables exposed on protocol
    Error error_ = ERROR_NONE;
    float last_error_time_ = 0.0f;
    // Do not write to this variable directly!
    // It is for exclusive use by the safety_critical_... functions.
    bool is_armed_ = false;
    uint8_t armed_state_ = 0;
    bool is_calibrated_ = false; // Set in apply_config()
    std::optional<Iph_ABC_t> current_meas_;
    Iph_ABC_t DC_calib_ = {0.0f, 0.0f, 0.0f};
    float dc_calib_running_since_ = 0.0f; // current sensor calibration needs some time to settle
    float I_bus_ = 0.0f; // this motors contribution to the bus current
    float bus_voltage_ = 0.0f;
    float phase_current_rev_gain_ = 0.0f; // Reverse gain for ADC to Amps (to be set by DRV8301_setup)
    FieldOrientedController current_control_;
    float effective_current_lim_ = 10.0f; // [A]
    float max_allowed_current_ = 0.0f; // [A] set in setup()
    float max_dc_calib_ = 0.0f; // [A] set in setup()

    InputPort<float> torque_setpoint_src_; // Usually points to the Controller object's output
    InputPort<float> phase_vel_src_; // Usually points to the Encoder object's output

    float direction_ = 0.0f; // if -1 then positive torque is converted to negative Iq
    OutputPort<float2D> Vdq_setpoint_ = {{0.0f, 0.0f}}; // fed to the FOC
    OutputPort<float2D> Idq_setpoint_ = {{0.0f, 0.0f}}; // fed to the FOC
    
    PhaseControlLaw<3>* control_law_;
};


#endif // __MOTOR_HPP
