/**
 * @file    foc_types.h
 * @brief   FOC 工程公共类型定义，包含坐标、电机参数、限幅、状态和配置结构。
 *
 * 关键内容:
 * - foc_motor_config_t: 顶层运行配置，连接控制、启动、安全、观测器和传感器模块。
 * - foc_motor_state_t / foc_fault_t: 运行状态和故障位定义。
 * - foc_abc_t / foc_alpha_beta_t / foc_dq_t: FOC 坐标变换中的基础向量类型。
 */
#ifndef FOC_TYPES_H
#define FOC_TYPES_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 闭环反馈来源。
 *
 * 顶层电机对象只关心“角度和速度从哪里来”，不直接依赖具体传感器或 MCU 外设。
 */
typedef enum
{
    FOC_FEEDBACK_SOURCE_OPEN_LOOP = 0U,   /**< 开环相位，仅用于启动、校准或调试。 */
    FOC_FEEDBACK_SOURCE_HALL,             /**< 霍尔传感器反馈。 */
    FOC_FEEDBACK_SOURCE_ENCODER,          /**< 增量式或绝对值编码器反馈。 */
    FOC_FEEDBACK_SOURCE_SENSORLESS        /**< 无感观测器反馈。 */
} foc_feedback_source_t;

/**
 * @brief 无感观测器算法类型。
 */
typedef enum
{
    FOC_OBSERVER_TYPE_DISABLED = 0U,      /**< 不启用观测器。 */
    FOC_OBSERVER_TYPE_OPEN_LOOP,          /**< 开环角度跟踪器，常用于仿真或强拖。 */
    FOC_OBSERVER_TYPE_FLUX_PLL,           /**< 磁链观测器 + PLL，参考 ODrive 思路。 */
    FOC_OBSERVER_TYPE_SMO,                /**< 滑模观测器，适合中高速反电动势明显的场景。 */
    FOC_OBSERVER_TYPE_MRAS,               /**< 模型参考自适应观测器骨架，便于后续增强。 */
    FOC_OBSERVER_TYPE_HFI                 /**< 高频注入框架，适合低速/零速角度辨识。 */
} foc_observer_type_t;

/**
 * @brief 编码器类型。
 */
typedef enum
{
    FOC_ENCODER_TYPE_NONE   = 0U,  /**< 无编码器。 */
    FOC_ENCODER_TYPE_ABZ    = 1U,  /**< ABZ 增量编码器（TIM 编码器模式）。 */
    FOC_ENCODER_TYPE_SPI    = 2U,  /**< SPI 绝对值编码器（BISS/T-format/SSI）。 */
} foc_encoder_type_t;

/**
 * @brief 电流采样拓扑。
 */
typedef enum
{
    FOC_CURRENT_SENSE_TOPOLOGY_1_SHUNT = 0U,  /**< 单电阻采样，需要结合 PWM 扇区重构。 */
    FOC_CURRENT_SENSE_TOPOLOGY_2_SHUNT,       /**< 双电阻采样，第三相由 KCL 重构。 */
    FOC_CURRENT_SENSE_TOPOLOGY_3_SHUNT        /**< 三电阻采样，调试和工业应用最直观。 */
} foc_current_sense_topology_t;

/**
 * @brief dq 电流给定策略。
 */
typedef enum
{
    FOC_TORQUE_STRATEGY_IQ_ONLY = 0U,     /**< Id = 0，仅使用 Iq 输出转矩。 */
    FOC_TORQUE_STRATEGY_MTPA,             /**< 最大转矩电流比，适合凸极 PMSM/IPM。 */
    FOC_TORQUE_STRATEGY_FIELD_WEAKENING,  /**< 弱磁控制，用负 Id 扩展高速区。 */
    FOC_TORQUE_STRATEGY_MTPA_FW           /**< 低速 MTPA，高速叠加弱磁。 */
} foc_torque_strategy_t;

/**
 * @brief PWM 调制策略。
 */
typedef enum
{
    FOC_MODULATION_TYPE_SINE_PWM = 0U,    /**< 正弦 PWM，便于基础验证。 */
    FOC_MODULATION_TYPE_SVPWM,            /**< 空间矢量 PWM，母线利用率更高。 */
    FOC_MODULATION_TYPE_DPWM_MIN,         /**< 钳位最小相的 DPWM，降低开关损耗。 */
    FOC_MODULATION_TYPE_DPWM_MAX          /**< 钳位最大相的 DPWM，降低开关损耗。 */
} foc_modulation_type_t;

/**
 * @brief 启动序列状态。
 */
typedef enum
{
    FOC_START_SEQUENCE_STATE_IDLE = 0U,          /**< 空闲，PWM 关闭。 */
    FOC_START_SEQUENCE_STATE_WAIT_BUS,           /**< 等待母线电压达到启动条件。 */
    FOC_START_SEQUENCE_STATE_ADC_CALIB,          /**< 电流采样零漂校准。 */
    FOC_START_SEQUENCE_STATE_ALIGNMENT,          /**< 转子直流对齐或传感器零位对齐。 */
    FOC_START_SEQUENCE_STATE_OPEN_LOOP,          /**< 开环 IF 强拖加速。 */
    FOC_START_SEQUENCE_STATE_TRANSITION,         /**< 开环到闭环的平滑切换。 */
    FOC_START_SEQUENCE_STATE_CLOSED_LOOP,        /**< 正常闭环运行。 */
    FOC_START_SEQUENCE_STATE_FAULT               /**< 启动失败或故障锁存。 */
} foc_start_sequence_state_t;

/**
 * @brief 控制相位来源。
 */
typedef enum
{
    FOC_PHASE_SOURCE_OPEN_LOOP = 0U,      /**< 启动斜坡相位。 */
    FOC_PHASE_SOURCE_HALL,                /**< 霍尔电角度。 */
    FOC_PHASE_SOURCE_ENCODER,             /**< 编码器电角度。 */
    FOC_PHASE_SOURCE_OBSERVER             /**< 观测器电角度。 */
} foc_phase_source_t;

/**
 * @brief 轨迹规划类型。
 */
typedef enum
{
    FOC_TRAJECTORY_TYPE_DIRECT = 0U,      /**< 直接给定。 */
    FOC_TRAJECTORY_TYPE_RAMP,             /**< 一阶斜坡限速。 */
    FOC_TRAJECTORY_TYPE_TRAPEZOID         /**< 梯形速度轨迹。 */
} foc_trajectory_type_t;

/**
 * @brief FOC 故障位。
 *
 * 故障位尽量保持“原因明确”，顶层可以根据严重程度选择锁存、自动恢复或只记录。
 */
typedef enum
{
    FOC_FAULT_NONE                    = 0U,
    FOC_FAULT_BUS_UNDERVOLTAGE        = (1UL << 0),
    FOC_FAULT_BUS_OVERVOLTAGE         = (1UL << 1),
    FOC_FAULT_OVERCURRENT             = (1UL << 2),
    FOC_FAULT_CURRENT_NOT_READY       = (1UL << 3),
    FOC_FAULT_SENSOR_INVALID          = (1UL << 4),
    FOC_FAULT_OBSERVER_INVALID        = (1UL << 5),
    FOC_FAULT_START_SEQUENCE_TIMEOUT  = (1UL << 6),
    FOC_FAULT_START_SEQUENCE_FAILED   = (1UL << 7),
    FOC_FAULT_INTERNAL                = (1UL << 8),
    FOC_FAULT_CURRENT_OFFSET_INVALID  = (1UL << 9),
    FOC_FAULT_CURRENT_SATURATION      = (1UL << 10),
    FOC_FAULT_PHASE_CURRENT_IMBALANCE = (1UL << 11),
    FOC_FAULT_OBSERVER_UNLOCKED       = (1UL << 12),
    FOC_FAULT_HARDWARE_BREAK          = (1UL << 13),
    FOC_FAULT_STO_ACTIVE              = (1UL << 14),
    FOC_FAULT_OVERTEMPERATURE         = (1UL << 15),
    FOC_FAULT_I2T_OVERLOAD            = (1UL << 16),
    FOC_FAULT_CONTROL_TIMEOUT         = (1UL << 17),
    FOC_FAULT_COMMUNICATION_TIMEOUT   = (1UL << 18),
    FOC_FAULT_CURRENT_TOPOLOGY_UNSUPPORTED = (1UL << 19),
    FOC_FAULT_NUMERIC_INVALID         = (1UL << 20)
} foc_fault_t;

/**
 * @brief 三相静止坐标量。
 */
typedef struct
{
    float a;    /**< A 相。 */
    float b;    /**< B 相。 */
    float c;    /**< C 相。 */
} foc_abc_t;

/**
 * @brief alpha-beta 静止坐标量。
 */
typedef struct
{
    float alpha;    /**< alpha 轴。 */
    float beta;     /**< beta 轴。 */
} foc_alpha_beta_t;

/**
 * @brief dq 旋转坐标量。
 */
typedef struct
{
    float d;    /**< d 轴，通常对应磁链方向。 */
    float q;    /**< q 轴，通常对应转矩方向。 */
} foc_dq_t;

/**
 * @brief 三相 PWM 占空比。
 */
typedef struct
{
    float duty_a;   /**< A 相占空比，范围通常为 [0,1]。 */
    float duty_b;   /**< B 相占空比，范围通常为 [0,1]。 */
    float duty_c;   /**< C 相占空比，范围通常为 [0,1]。 */
} foc_phase_duty_t;

/**
 * @brief 电机参数。
 */
typedef struct
{
    float phase_resistance_ohm;           /**< 相电阻 Rs [ohm]。 */
    float ld_h;                           /**< d 轴电感 Ld [H]。 */
    float lq_h;                           /**< q 轴电感 Lq [H]。 */
    float pm_flux_linkage_wb;             /**< 永磁体磁链 [Wb]。 */
    float pole_pairs;                     /**< 极对数。 */
    float torque_constant_nm_per_a;        /**< Torque constant Kt [N*m/A]. */
    float current_loop_bandwidth_rad_s;   /**< 电流环目标带宽 [rad/s]。 */
    float speed_loop_bandwidth_rad_s;     /**< 速度环目标带宽 [rad/s]。 */
    float inertia;                        /**< 转动惯量，预留给前馈/辨识。 */
    float damping;                        /**< 阻尼，预留给前馈/辨识。 */
} foc_motor_params_t;

/**
 * @brief 运行限制。
 */
typedef struct
{
    float bus_voltage_min_v;              /**< 欠压阈值 [V]。 */
    float bus_voltage_max_v;              /**< 过压阈值 [V]。 */
    float max_phase_current_a;            /**< 单相最大允许电流 [A]。 */
    float max_iq_current_a;               /**< q 轴最大给定电流 [A]。 */
    float max_speed_mech_rad_s;           /**< 最大机械速度 [rad/s]。 */
    float max_modulation;                 /**< 最大调制深度，SVPWM 建议不超过 0.95。 */
    float min_duty;                       /**< 最小占空比，预留采样窗口和驱动余量。 */
    float max_duty;                       /**< 最大占空比，预留采样窗口和驱动余量。 */
    float base_electrical_speed_rad_s;    /**< 弱磁开始介入的电角速度 [rad/s]。 */
    float field_weakening_current_a;      /**< 最大弱磁负 Id 电流绝对值 [A]。 */
    float deadtime_comp_voltage_v;        /**< 死区补偿电压幅值 [V]，0 表示关闭。 */
} foc_limits_t;

/**
 * @brief FOC electrical-angle feedback.
 */
typedef struct
{
    bool valid;                           /**< 当前反馈是否可信。 */
    float electrical_angle_rad;           /**< 电角度 [rad]。 */
    float electrical_speed_rad_s;         /**< 电角速度 [rad/s]。 */
    uint8_t sensor_state;                 /**< 传感器原始状态码，未使用时为 0。 */
    int8_t sensor_sector;                 /**< 传感器解码扇区，未使用或非法时为 -1。 */
    int8_t transition_direction;          /**< 最近一次相邻跳变方向，+1/-1，0 表示未知或非法。 */
    uint32_t valid_transition_count;      /**< 合法相邻跳变计数。 */
    uint32_t invalid_transition_count;    /**< 非法状态或非相邻跳变计数。 */
    bool transition_valid;                /**< 最近一次跳变是否为合法相邻跳变。 */
} foc_electrical_angle_feedback_t;

/**
 * @brief 运行遥测快照。
 */
typedef struct
{
    foc_start_sequence_state_t start_sequence_state; /**< 启动序列状态。 */
    foc_phase_source_t phase_source;          /**< 当前控制相位来源。 */
    foc_feedback_source_t feedback_source;    /**< 目标闭环反馈来源。 */
    foc_observer_type_t observer_type;        /**< 当前观测器算法。 */
    uint32_t fault_flags;                     /**< 顶层故障位。 */
    uint32_t current_sense_fault_flags;       /**< 电流采样子模块故障位。 */
    uint32_t safety_warning_flags;            /**< 温度、I²t 等未跳闸告警位。 */
    float i2t_load;                           /**< 热负荷标幺值，1 表示达到跳闸边界。 */
    float bus_voltage_v;                      /**< 母线电压 [V]。 */
    float speed_ref_mech_rad_s;               /**< 机械速度给定 [rad/s]。 */
    float speed_fb_mech_rad_s;                /**< 机械速度反馈 [rad/s]。 */
    float electrical_angle_rad;               /**< 当前控制电角度 [rad]。 */
    foc_abc_t i_abc;                          /**< 三相电流 [A]。 */
    foc_alpha_beta_t i_ab;                    /**< alpha-beta 电流 [A]。 */
    foc_dq_t i_dq;                            /**< dq 电流反馈 [A]。 */
    foc_dq_t i_dq_ref;                        /**< dq 电流给定 [A]。 */
    foc_dq_t v_dq;                            /**< dq 电压输出 [V]。 */
    foc_alpha_beta_t v_ab;                    /**< alpha-beta 电压输出 [V]。 */
    foc_alpha_beta_t observer_injection_v_ab; /**< 观测器/HFI 叠加注入电压 [V]。 */
    foc_phase_duty_t duty;                    /**< 三相 PWM 占空比。 */
} foc_runtime_telemetry_t;

#ifdef __cplusplus
}
#endif

#endif /* FOC_TYPES_H */
