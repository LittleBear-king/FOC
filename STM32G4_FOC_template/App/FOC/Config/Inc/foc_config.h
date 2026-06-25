/**
 * @file    foc_config.h
 * @brief   FOC 工程级静态配置入口，集中定义快环周期、默认模式和硬件缩放参数。
 *
 * 关键内容:
 * - 控制/速度/安全环默认周期和分频。
 * - 母线电压、电流采样、PWM 限幅等首板 bring-up 参数。
 * - 运行模式、反馈来源和调制策略的默认选择。
 */
#ifndef FOC_CONFIG_H
#define FOC_CONFIG_H

#include "foc_types.h"

/**
 * @brief 默认控制周期。
 *
 * 当前模板按 10 kHz 电流环设计。若后续修改 TIM/ADC 触发频率，需要同步调整该值。
 */
#define FOC_CFG_SAMPLE_PERIOD_S                    (0.0001f)

/**
 * @brief 快环执行时间预算和周期超期门限。
 *
 * 执行时间超过控制周期的 80%，说明留给中断抖动和后台抢占的余量不足；
 * 相邻采样入口超过标称周期的 150%，视为丢拍或严重中断延迟。
 */
#define FOC_CFG_CONTROL_EXECUTION_BUDGET_RATIO     (0.80f)
#define FOC_CFG_CONTROL_PERIOD_LIMIT_RATIO         (1.50f)

/**
 * @brief 默认闭环反馈来源。
 *
 * 模板工程已配置 TIM4 霍尔接口，因此默认先走霍尔闭环，方便首板安全调通。
 */
#define FOC_CFG_FEEDBACK_SOURCE                    FOC_FEEDBACK_SOURCE_OPEN_LOOP

/**
 * @brief 默认观测器类型。
 *
 * 即使闭环先使用霍尔，也保持磁链观测器在线运行，便于后续切换无感或对比调试。
 */
#define FOC_CFG_OBSERVER_TYPE                      FOC_OBSERVER_TYPE_FLUX_PLL

/**
 * @brief 默认电流采样拓扑。
 */
#define FOC_CFG_CURRENT_SENSE_TOPOLOGY             FOC_CURRENT_SENSE_TOPOLOGY_3_SHUNT

/**
 * @brief 默认转矩电流策略。
 */
#define FOC_CFG_TORQUE_STRATEGY                    FOC_TORQUE_STRATEGY_IQ_ONLY

/**
 * @brief 默认 PWM 调制方式。
 */
#define FOC_CFG_MODULATION_TYPE                    FOC_MODULATION_TYPE_SVPWM

/**
 * @brief 电机本体参数。
 *
 * 当前电机按 4 极，即 2 极对配置。线线电阻 0.4 ohm、线线电感 0.8 mH
 * 按星形接法折算为相电阻 0.2 ohm、相电感 0.4 mH。
 * 反电势按 6.6 V/krpm line-line RMS 换算，得到约 0.0257 Wb。
 */
#define FOC_CFG_MOTOR_PHASE_RESISTANCE_OHM         (0.20f)
#define FOC_CFG_MOTOR_LD_H                         (0.0004f)
#define FOC_CFG_MOTOR_LQ_H                         (0.0004f)
#define FOC_CFG_MOTOR_PM_FLUX_LINKAGE_WB           (0.0182f)
#define FOC_CFG_MOTOR_POLE_PAIRS                   (2.0f)
#define FOC_CFG_MOTOR_CURRENT_LOOP_BANDWIDTH_RAD_S (1200.0f)
#define FOC_CFG_MOTOR_SPEED_LOOP_BANDWIDTH_RAD_S   (60.0f)
#define FOC_CFG_MOTOR_INERTIA                      (0.0f)
#define FOC_CFG_MOTOR_DAMPING                      (0.0f)

/**
 * @brief 霍尔角度附加偏置。
 *
 * 保持与原模板中 120 度相移一致，便于沿用现有接线方向。
 */
#define FOC_CFG_HALL_OFFSET_RAD                    0.0f//(2.09439510239f)

/**
 * @brief 平台侧 ADC 电流换算系数。
 *
 * 当前沿用模板工程实测的 0.02197 A/LSB。换采样电阻、运放增益或 ADC 参考电压后需重算。
 */
#define FOC_CFG_CURRENT_LSB_TO_AMP                 (0.02197f)

/**
 * @brief 母线电压换算系数。
 *
 * 公式来源：ADC * 3.3 / 4096 * 26。
 */
#define FOC_CFG_VBUS_LSB_TO_VOLT                   (0.020947265625f)

/**
 * @brief 电位器/外部命令归一化系数。
 */
#define FOC_CFG_POT_LSB_TO_UNIT                    (1.0f / 4095.0f)

/**
 * @brief 电流零漂校准采样数。
 */
#define FOC_CFG_OFFSET_CALIB_SAMPLES               (256U)

/**
 * @brief ADC 有效原始码下限。
 *
 * 用于提前发现注入组读数饱和、线束断开或运放输出贴边。
 */
#define FOC_CFG_CURRENT_ADC_RAW_MIN                (2U)

/**
 * @brief ADC 有效原始码上限。
 */
#define FOC_CFG_CURRENT_ADC_RAW_MAX                (4093U)

/**
 * @brief 零漂相对 ADC 中点允许偏差。
 */
#define FOC_CFG_CURRENT_OFFSET_MAX_DEVIATION_LSB   (900.0f)

/**
 * @brief 三相电流和允许误差。
 *
 * 三电阻采样理论上 Ia + Ib + Ic = 0，该阈值用于识别采样不同步、增益错误或某相异常。
 */
#define FOC_CFG_CURRENT_PHASE_SUM_MAX_A            (1.5f)

/**
 * @brief 电流低通滤波系数。
 *
 * 1.0 表示不过滤；越小越平滑但相位延迟越大。电流环调试初期建议保持 1.0。
 */
#define FOC_CFG_CURRENT_FILTER_ALPHA               (1.0f)

/**
 * @brief 磁链观测器非线性收敛增益。
 */
#define FOC_CFG_OBSERVER_GAIN                      (900.0f)

/**
 * @brief 观测器 PLL 带宽。
 */
#define FOC_CFG_OBSERVER_PLL_BANDWIDTH             (400.0f)

/**
 * @brief 滑模/反电动势观测器滤波增益。
 */
#define FOC_CFG_OBSERVER_SLIDING_GAIN              (1200.0f)

/**
 * @brief HFI 注入电压。
 */
#define FOC_CFG_HFI_VOLTAGE_V                      (0.3f)

/**
 * @brief HFI 注入频率。
 */
#define FOC_CFG_HFI_FREQUENCY_HZ                   (1000.0f)

/**
 * @brief 启动序列最长持续时间。
 */
#define FOC_CFG_START_SEQUENCE_TIMEOUT_S           (5.0f)

/**
 * @brief 对齐阶段电流爬升时间。
 */
#define FOC_CFG_START_SEQUENCE_ALIGN_RAMP_TIME_S   (0.10f)

/**
 * @brief 开环强拖电流爬升时间。
 */
#define FOC_CFG_START_SEQUENCE_OPEN_LOOP_IQ_RAMP_TIME_S   (0.20f)

/**
 * @brief 观测器连续锁定多久后允许闭环接管。
 */
#define FOC_CFG_START_SEQUENCE_OBSERVER_LOCK_TIME_S (0.02f)

/**
 * @brief 正常运行速度给定上升斜率 [机械 rad/s^2]。
 */
#define FOC_CFG_SPEED_RAMP_UP_RAD_S2                (100.0f)

/**
 * @brief 正常运行速度给定下降斜率 [机械 rad/s^2]。
 */
#define FOC_CFG_SPEED_RAMP_DOWN_RAD_S2              (160.0f)

/**
 * @brief 电流环死区补偿电压。
 *
 * 初次上板建议保持 0，确认方向和电流采样正确后再逐步启用。
 */
#define FOC_CFG_DEADTIME_COMP_VOLTAGE_V            (0.0f)

/**
 * @brief 母线电压软件保护连续确认样本数。
 */
#define FOC_CFG_BUS_FAULT_DEBOUNCE_SAMPLES          (5U)

/**
 * @brief 闭环反馈连续丢失确认样本数。
 */
#define FOC_CFG_FEEDBACK_FAULT_DEBOUNCE_SAMPLES     (3U)

/**
 * @brief I²t 连续电流及冷热时间常数。
 *
 * 模板值仅用于建立保护链路，必须根据功率级和电机热试验重新标定。
 */
#define FOC_CFG_CONTINUOUS_CURRENT_A                (5.0f)
#define FOC_CFG_I2T_TRIP_TIME_S                     (5.0f)
#define FOC_CFG_I2T_COOLDOWN_TIME_S                 (20.0f)

/**
 * @brief 温度告警/跳闸阈值。
 *
 * 当前板级适配尚未配置 NTC ADC，因此温度输入无效时不会误触发。
 */
#define FOC_CFG_TEMPERATURE_WARNING_C               (85.0f)
#define FOC_CFG_TEMPERATURE_TRIP_C                  (100.0f)

/**
 * @brief 霍尔边沿超时。
 *
 * 超时后速度估计归零，但合法静态霍尔码仍可提供转子扇区角度。
 */
#define FOC_CFG_HALL_EDGE_TIMEOUT_MS                (100U)
#define FOC_CFG_HALL_PLL_BANDWIDTH_RAD_S            (20.0f)

#endif /* FOC_CONFIG_H */
