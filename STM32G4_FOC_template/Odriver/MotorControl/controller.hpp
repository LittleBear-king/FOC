#ifndef __CONTROLLER_HPP
#define __CONTROLLER_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include "odrive_types.hpp"
#include "component.hpp"

class Axis;

class Controller {
public:
    using Error = ODriveIntf::ControllerIntf::Error;
    static constexpr Error ERROR_NONE = ODriveIntf::ControllerIntf::ERROR_NONE;
    static constexpr Error ERROR_OVERSPEED = ODriveIntf::ControllerIntf::ERROR_OVERSPEED;
    static constexpr Error ERROR_INVALID_INPUT_MODE = ODriveIntf::ControllerIntf::ERROR_INVALID_INPUT_MODE;
    static constexpr Error ERROR_UNSTABLE_GAIN = ODriveIntf::ControllerIntf::ERROR_UNSTABLE_GAIN;
    static constexpr Error ERROR_INVALID_MIRROR_AXIS = ODriveIntf::ControllerIntf::ERROR_INVALID_MIRROR_AXIS;
    static constexpr Error ERROR_INVALID_LOAD_ENCODER = ODriveIntf::ControllerIntf::ERROR_INVALID_LOAD_ENCODER;
    static constexpr Error ERROR_INVALID_ESTIMATE = ODriveIntf::ControllerIntf::ERROR_INVALID_ESTIMATE;
    static constexpr Error ERROR_INVALID_CIRCULAR_RANGE = ODriveIntf::ControllerIntf::ERROR_INVALID_CIRCULAR_RANGE;
    static constexpr Error ERROR_SPINOUT_DETECTED = ODriveIntf::ControllerIntf::ERROR_SPINOUT_DETECTED;

    using ControlMode = ODriveIntf::ControllerIntf::ControlMode;
    static constexpr ControlMode CONTROL_MODE_VOLTAGE_CONTROL = ODriveIntf::ControllerIntf::CONTROL_MODE_VOLTAGE_CONTROL;
    static constexpr ControlMode CONTROL_MODE_TORQUE_CONTROL = ODriveIntf::ControllerIntf::CONTROL_MODE_TORQUE_CONTROL;
    static constexpr ControlMode CONTROL_MODE_VELOCITY_CONTROL = ODriveIntf::ControllerIntf::CONTROL_MODE_VELOCITY_CONTROL;
    static constexpr ControlMode CONTROL_MODE_POSITION_CONTROL = ODriveIntf::ControllerIntf::CONTROL_MODE_POSITION_CONTROL;

    using InputMode = ODriveIntf::ControllerIntf::InputMode;
    static constexpr InputMode INPUT_MODE_INACTIVE = ODriveIntf::ControllerIntf::INPUT_MODE_INACTIVE;
    static constexpr InputMode INPUT_MODE_PASSTHROUGH = ODriveIntf::ControllerIntf::INPUT_MODE_PASSTHROUGH;
    static constexpr InputMode INPUT_MODE_VEL_RAMP = ODriveIntf::ControllerIntf::INPUT_MODE_VEL_RAMP;
    static constexpr InputMode INPUT_MODE_POS_FILTER = ODriveIntf::ControllerIntf::INPUT_MODE_POS_FILTER;
    static constexpr InputMode INPUT_MODE_MIX_CHANNELS = ODriveIntf::ControllerIntf::INPUT_MODE_MIX_CHANNELS;
    static constexpr InputMode INPUT_MODE_TRAP_TRAJ = ODriveIntf::ControllerIntf::INPUT_MODE_TRAP_TRAJ;
    static constexpr InputMode INPUT_MODE_TORQUE_RAMP = ODriveIntf::ControllerIntf::INPUT_MODE_TORQUE_RAMP;
    static constexpr InputMode INPUT_MODE_MIRROR = ODriveIntf::ControllerIntf::INPUT_MODE_MIRROR;
    static constexpr InputMode INPUT_MODE_TUNING = ODriveIntf::ControllerIntf::INPUT_MODE_TUNING;
    static constexpr InputMode INPUT_MODE_MIT = ODriveIntf::ControllerIntf::INPUT_MODE_MIT;

    static constexpr uint32_t anticogging_map_size = 1;

    struct Anticogging_t {
        uint32_t index = 0;
        float cogging_map[anticogging_map_size];
        bool pre_calibrated = false;
        bool calib_anticogging = false;
        float calib_pos_threshold = 1.0f;
        float calib_vel_threshold = 1.0f;
        float cogging_ratio = 1.0f;
        bool anticogging_enabled = true;
    };

    struct Autotuning_t {
        float frequency = 0.0f;
        float pos_amplitude = 0.0f;
        float vel_amplitude = 0.0f;
        float torque_amplitude = 0.0f;
    };

    struct Config_t {
        ControlMode control_mode = CONTROL_MODE_POSITION_CONTROL;  //see: ControlMode_t
        InputMode input_mode = INPUT_MODE_PASSTHROUGH;             //see: InputMode_t
        float pos_gain = 20.0f;                  // [(turn/s) / turn]
        float vel_gain = 1.0f / 6.0f;            // [Nm/(turn/s)]
        // float vel_gain = 0.2f / 200.0f,       // [Nm/(rad/s)] <sensorless example>
        float vel_integrator_gain = 2.0f / 6.0f; // [Nm/(turn/s * s)]
        float vel_limit = 20.0f;                  // [turn/s] Infinity to disable.
        float vel_limit_tolerance = 1.2f;        // ratio to vel_lim. Infinity to disable.
        float vel_integrator_limit = INFINITY;   // Vel. integrator clamping value. Infinity to disable.
        float vel_ramp_rate = 1.0f;              // [(turn/s) / s]

        float mit_kp_limit = 25;
        float mit_kd_limit = 25;
        float mit_torque_limit = 5;
 
        float torque_ramp_rate = 0.01f;          // Nm / sec
        
        bool circular_setpoints = false;
        float circular_setpoint_range = 1.0f;    // Circular range when circular_setpoints is true. [turn]
        uint32_t steps_per_circular_range = 1024;

        float inertia = 0.0f;                    // [Nm/(turn/s^2)]
        float input_filter_bandwidth = 2.0f;     // [1/s]
        float homing_speed = 0.25f;              // [turn/s]
        Anticogging_t anticogging;
        float gain_scheduling_width = 10.0f;
        bool enable_gain_scheduling = false;
        bool enable_vel_limit = true;
        bool enable_overspeed_error = true;
        bool enable_torque_mode_vel_limit = true;  // enable velocity limit in current control mode (requires a valid velocity estimator)
        uint8_t axis_to_mirror = -1;
        float mirror_ratio = 1.0f;
        float torque_mirror_ratio = 0.0f;
        uint8_t load_encoder_axis = -1;  // default depends on Axis number and is set in load_configuration(). Set to -1 to select sensorless estimator.
        float mechanical_power_bandwidth = 20.0f; // [rad/s] filter cutoff for mechanical power for spinout detction
        float electrical_power_bandwidth = 20.0f; // [rad/s] filter cutoff for electrical power for spinout detection
        float spinout_electrical_power_threshold = 10.0f; // [W] electrical power threshold for spinout detection
        float spinout_mechanical_power_threshold = -10.0f; // [W] mechanical power threshold for spinout detection

        // custom setters
        Controller* parent;
        void set_input_filter_bandwidth(float value) { input_filter_bandwidth = value; parent->update_filter_gains(); }
        void set_steps_per_circular_range(uint32_t value) { steps_per_circular_range = value > 0 ? value : steps_per_circular_range; }
        void set_control_mode(ControlMode value) { control_mode = value; parent->control_mode_updated(); }
    };

    
    bool apply_config();

    void reset();
    void set_error(Error error);

    constexpr void input_pos_updated() {
        input_pos_updated_ = true;
    }
    bool control_mode_updated();
    void set_input_pos_and_steps(float pos);

    bool select_encoder(size_t encoder_num);

    // Trajectory-Planned control
    void move_to_pos(float goal_point);
    void move_incremental(float displacement, bool from_goal_point);
    
    // TODO: make this more similar to other calibration loops
    void start_anticogging_calibration();
    float remove_anticogging_bias();
    bool anticogging_calibration(float pos_estimate, float vel_estimate);
    
    float get_anticogging_value(uint32_t index) {
        return (index < anticogging_map_size) ? config_.anticogging.cogging_map[index] : 0.0f;
    }

    void update_filter_gains();
    bool update();

    Config_t config_;
    Axis* axis_ = nullptr; // set by Axis constructor

    Error error_ = ERROR_NONE;
    float last_error_time_ = 0.0f;

    // Inputs
    InputPort<float> pos_estimate_linear_src_;
    InputPort<float> pos_estimate_circular_src_;
    InputPort<float> vel_estimate_src_;
    InputPort<float> pos_wrap_src_; 

    float pos_setpoint_ = 0.0f; // [turns]
    float vel_setpoint_ = 0.0f; // [turn/s]
    // float vel_setpoint = 800.0f; <sensorless example>
    float vel_integrator_torque_ = 0.0f;    // [Nm]
    float torque_setpoint_ = 0.0f;  // [Nm]

    float input_pos_ = 0.0f;     // [turns]
    float input_vel_ = 0.0f;     // [turn/s]
    float input_torque_ = 0.0f;  // [Nm]
    float input_kp_ = 0.0f;  // MIT position gain
    float input_kd_ = 0.0f;  // MIT velocity gain
    float input_filter_kp_ = 0.0f;
    float input_filter_ki_ = 0.0f;

    Autotuning_t autotuning_;
    float autotuning_phase_ = 0.0f;
    
    bool input_pos_updated_ = false;
    
    bool trajectory_done_ = true;

    bool anticogging_valid_ = false;
    float mechanical_power_ = 0.0f; // [W]
    float electrical_power_ = 0.0f; // [W]

    // Outputs
    OutputPort<float> torque_output_ = 0.0f;

    // custom setters
    void set_input_pos(float value) { set_input_pos_and_steps(value); input_pos_updated(); }
};

#endif // __CONTROLLER_HPP
