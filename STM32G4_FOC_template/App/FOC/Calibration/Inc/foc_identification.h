/**
 * @file    foc_identification.h
 * @brief   电机参数辨识接口，输出 Rs、Ld/Lq、磁链和可选惯量。
 *
 * 关键函数:
 * - foc_identification_accumulate_resistance(): DC 注入稳态下累积估算相电阻。
 * - foc_identification_measure_axis_inductance(): 按指定 d/q 轴记录电感结果。
 * - foc_identification_accumulate_flux(): 基于反电动势和速度估算永磁磁链。
 */
#ifndef FOC_IDENTIFICATION_H
#define FOC_IDENTIFICATION_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 参数辨识流程状态。
 */
typedef enum
{
    FOC_ID_STATE_IDLE = 0U,
    FOC_ID_STATE_RESISTANCE,
    FOC_ID_STATE_INDUCTANCE,
    FOC_ID_STATE_FLUX,
    FOC_ID_STATE_INERTIA,
    FOC_ID_STATE_DONE,
    FOC_ID_STATE_FAULT
} foc_identification_state_t;

/**
 * @brief 参数辨识结果有效位。
 */
typedef enum
{
    FOC_ID_RESULT_NONE       = 0U,
    FOC_ID_RESULT_RESISTANCE = (1UL << 0),
    FOC_ID_RESULT_LD         = (1UL << 1),
    FOC_ID_RESULT_LQ         = (1UL << 2),
    FOC_ID_RESULT_FLUX       = (1UL << 3),
    FOC_ID_RESULT_INERTIA    = (1UL << 4)
} foc_identification_result_mask_t;

/**
 * @brief 参数辨识结果。
 */
typedef struct
{
    float phase_resistance_ohm;  /**< 相电阻 Rs [ohm]。 */
    float ld_h;                  /**< d 轴电感 Ld [H]。 */
    float lq_h;                  /**< q 轴电感 Lq [H]。 */
    float flux_linkage_wb;       /**< 永磁体磁链 [Wb]。 */
    float inertia;               /**< 转动惯量估计。 */
    uint32_t valid_mask;         /**< 各结果有效位。 */
    bool valid;                  /**< Rs/Ld/Lq/磁链是否全部有效。 */
} foc_identification_result_t;

typedef struct
{
    volatile bool Enable;
    volatile float AngleRad;
    volatile float CurrentA;
    volatile float RampTimeS;
    volatile float ElapsedS;
    volatile float CurrentRefA;
} foc_rotor_alignment_t;

typedef struct
{
    volatile bool Enable;
    volatile bool Active;
    volatile bool Done;
    volatile bool Fault;
    volatile float AngleRad;
    volatile float VoltageV;
    volatile float VoltageStartV;
    volatile float RampTimeS;
    volatile float SampleTimeS;
    volatile float MaxCurrentA;
    volatile float MinCurrentA;
    volatile float ElapsedS;
    volatile float PointElapsedS;
    volatile float VoltageRefV;
    volatile float CurrentAvgA;
    volatile float VoltageOffsetV;
    volatile uint32_t PointIndex;
    volatile uint32_t SweepPointCount;
    volatile uint32_t FitPointCount;
    volatile float FitVoltageSumV;
    volatile float FitCurrentSumA;
    volatile float FitCurrentVoltageSumVA;
    volatile float FitCurrentSquaredSumA2;
} foc_phase_resistance_measurement_t;

typedef struct
{
    float sample_period_s;
    float current_limit_a;
} foc_rotor_alignment_step_input_t;

typedef struct
{
    float electrical_angle_rad;
    float id_ref_a;
} foc_rotor_alignment_step_output_t;

typedef struct
{
    float sample_period_s;
    float voltage_limit_v;
    float id_meas_a;
    float iq_meas_a;
} foc_phase_resistance_step_input_t;

typedef struct
{
    bool voltage_override;
    float electrical_angle_rad;
    float vd_ref_v;
    float vq_ref_v;
} foc_phase_resistance_step_output_t;

typedef struct
{
    volatile bool Enable;
    volatile bool Active;
    volatile bool Done;
    volatile bool Fault;
    volatile bool DAxis;
    volatile bool HasLastCurrent;
    volatile float AngleRad;
    volatile float VoltageV;
    volatile float VoltageStartV;
    volatile float MaxCurrentA;
    volatile float MinCurrentDeltaA;
    volatile float ElapsedS;
    volatile float VoltageRefV;
    volatile float CurrentNowA;
    volatile float LastCurrentA;
    volatile float CurrentDeltaA;
    volatile float CurrentSlopeAperS;
    volatile float CurrentSlopeAvgAperS;
    volatile float InductanceH;
    volatile float VoltageOffsetV;
    volatile uint32_t PointIndex;
    volatile uint32_t SweepPointCount;
    volatile uint32_t SamplesPerPoint;
    volatile uint32_t DiscardSamples;
    volatile uint32_t PointSampleCount;
    volatile uint32_t PointValidSampleCount;
    volatile uint32_t PointDiscardCount;
    volatile uint32_t FitPointCount;
    volatile int8_t PulseSign;
    volatile float PointVoltageSumV;
    volatile float PointSlopeSumAperS;
    volatile float FitVoltageSumV;
    volatile float FitSlopeSumAperS;
    volatile float FitSlopeVoltageSumVAperS;
    volatile float FitSlopeSquaredSumA2perS2;
} foc_phase_inductance_measurement_t;

typedef struct
{
    float sample_period_s;
    float voltage_limit_v;
    float id_meas_a;
    float iq_meas_a;
} foc_phase_inductance_step_input_t;

typedef struct
{
    bool voltage_override;
    float electrical_angle_rad;
    float vd_ref_v;
    float vq_ref_v;
} foc_phase_inductance_step_output_t;

/**
 * @brief 参数辨识累积对象。
 *
 * 该模块只负责数值累积和估算，电压注入、转子锁定、限流和状态切换由启动/校准调度器负责。
 */
typedef struct
{
    foc_identification_state_t state; /**< 当前辨识阶段。 */
    float sample_period_s;            /**< 调用周期 [s]。 */
    float state_time_s;               /**< 当前阶段累计时间 [s]。 */
    float voltage_acc;                /**< 电阻辨识电压累积。 */
    float current_acc;                /**< 电阻辨识电流累积。 */
    uint32_t sample_count;            /**< 电阻辨识样本数。 */
    float flux_acc;                   /**< 磁链估计累积。 */
    uint32_t flux_sample_count;       /**< 磁链有效样本数。 */
    float inertia_acc;                /**< 惯量估计累积。 */
    uint32_t inertia_sample_count;    /**< 惯量有效样本数。 */
    foc_identification_result_t result; /**< 当前辨识结果。 */
} foc_identification_t;

/**
 * @brief 初始化参数辨识对象。
 */
void foc_identification_init(foc_identification_t *id, float sample_period_s);

/**
 * @brief 清空辨识状态和结果。
 */
void foc_identification_reset(foc_identification_t *id);

void foc_rotor_alignment_init(foc_rotor_alignment_t *alignment);

void foc_rotor_alignment_reset_run(foc_rotor_alignment_t *alignment);

void foc_rotor_alignment_step(
    foc_rotor_alignment_t *alignment,
    const foc_rotor_alignment_step_input_t *input,
    foc_rotor_alignment_step_output_t *output);

void foc_phase_resistance_measurement_init(
    foc_phase_resistance_measurement_t *measurement);

void foc_phase_resistance_measurement_reset_run(
    foc_phase_resistance_measurement_t *measurement,
    foc_identification_t *id);

void foc_phase_resistance_measurement_step(
    foc_phase_resistance_measurement_t *measurement,
    foc_identification_t *id,
    const foc_phase_resistance_step_input_t *input,
    foc_phase_resistance_step_output_t *output);

void foc_phase_inductance_measurement_init(
    foc_phase_inductance_measurement_t *measurement);

void foc_phase_inductance_measurement_reset_run(
    foc_phase_inductance_measurement_t *measurement,
    foc_identification_t *id);

void foc_phase_inductance_measurement_step(
    foc_phase_inductance_measurement_t *measurement,
    foc_identification_t *id,
    const foc_phase_inductance_step_input_t *input,
    foc_phase_inductance_step_output_t *output);

/**
 * @brief 累积直流注入阶段的电压和电流，估算相电阻。
 */
void foc_identification_accumulate_resistance(foc_identification_t *id,
                                              float voltage_v,
                                              float current_a);

/**
 * @brief 根据电压阶跃和电流变化估算等效相电感，并同时写入 Ld/Lq。
 */
void foc_identification_accumulate_inductance(foc_identification_t *id,
                                              float voltage_step_v,
                                              float current_delta_a,
                                              float delta_time_s);

/**
 * @brief 根据指定 dq 轴的电压阶跃估算 Ld 或 Lq。
 *
 * @param d_axis true 写入 Ld，false 写入 Lq。
 */
void foc_identification_measure_axis_inductance(foc_identification_t *id,
                                                bool d_axis,
                                                float voltage_step_v,
                                                float current_delta_a,
                                                float delta_time_s);

/**
 * @brief 在稳态旋转阶段根据 q 轴电压方程累积磁链估计。
 */
void foc_identification_accumulate_flux(foc_identification_t *id,
                                        float electrical_speed_rad_s,
                                        float vq_v,
                                        float iq_a);

/**
 * @brief 根据净电磁转矩和机械角加速度累积转动惯量估计。
 */
void foc_identification_accumulate_inertia(foc_identification_t *id,
                                           float net_torque_nm,
                                           float mech_accel_rad_s2);

#ifdef __cplusplus
}
#endif

#endif /* FOC_IDENTIFICATION_H */
