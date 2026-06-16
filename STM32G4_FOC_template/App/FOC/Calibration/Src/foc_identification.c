/**
 * @file    foc_identification.c
 * @brief   电机电气/机械参数辨识的累积计算实现。
 *
 * 关键函数:
 * - foc_identification_accumulate_resistance(): 用稳态 V/I 累积比值估算 Rs。
 * - foc_identification_accumulate_inductance(): 用电压阶跃和电流变化估算 L。
 * - foc_identification_accumulate_flux(): 由反电动势和电角速度估算磁链。
 * - foc_identification_accumulate_inertia(): 由转矩和加速度估算等效惯量。
 */
#include "foc_identification.h"

#include <string.h>

#include "common_math.h"

static void foc_identification_update_valid(foc_identification_t *id)
{
    /* Rs、Ld、Lq 和磁链齐全后才认为电气参数辨识完成；惯量作为可选机械参数。 */
    uint32_t required = FOC_ID_RESULT_RESISTANCE |
                        FOC_ID_RESULT_LD |
                        FOC_ID_RESULT_LQ |
                        FOC_ID_RESULT_FLUX;

    id->result.valid = (id->result.valid_mask & required) == required;
    if (id->result.valid)
    {
        id->state = FOC_ID_STATE_DONE;
    }
}

void foc_identification_init(foc_identification_t *id, float sample_period_s)
{
    memset(id, 0, sizeof(*id));
    id->sample_period_s = sample_period_s;
    id->state = FOC_ID_STATE_IDLE;
}

void foc_identification_reset(foc_identification_t *id)
{
    float sample_period_s = id->sample_period_s;
    foc_identification_init(id, sample_period_s);
}

void foc_identification_accumulate_resistance(foc_identification_t *id,
                                              float voltage_v,
                                              float current_a)
{
    /*
     * 转子锁定、稳态直流注入时 di/dt≈0，可由 V=R*I 得到：
     *   Rs = sum(V) / sum(I)
     *
     * 使用累积比值比逐样本 V/I 平均更能抑制小电流处的除法噪声。
     */
    id->state = FOC_ID_STATE_RESISTANCE;
    id->state_time_s += id->sample_period_s;
    id->voltage_acc += voltage_v;
    id->current_acc += current_a;
    id->sample_count++;

    if ((id->sample_count > 0U) &&
        (common_math_absf(id->current_acc) > 1.0e-6f))
    {
        id->result.phase_resistance_ohm =
            common_math_absf(id->voltage_acc / id->current_acc);
        id->result.valid_mask |= FOC_ID_RESULT_RESISTANCE;
        foc_identification_update_valid(id);
    }
}

void foc_identification_accumulate_inductance(foc_identification_t *id,
                                              float voltage_step_v,
                                              float current_delta_a,
                                              float delta_time_s)
{
    float inductance_h = 0.0f;

    id->state = FOC_ID_STATE_INDUCTANCE;
    if ((common_math_absf(current_delta_a) <= 1.0e-6f) || (delta_time_s <= 0.0f))
    {
        return;
    }

    /*
     * 短时电压阶跃中忽略电阻压降，可由 V=L*di/dt 估算：
     *   L = V*dt/di
     *
     * 该简化接口默认非凸极或未对齐轴，因此把结果同时写入 Ld/Lq。
     */
    inductance_h =
        common_math_absf(voltage_step_v * delta_time_s / current_delta_a);
    id->result.ld_h = inductance_h;
    id->result.lq_h = inductance_h;
    id->result.valid_mask |= FOC_ID_RESULT_LD | FOC_ID_RESULT_LQ;
    foc_identification_update_valid(id);
}

void foc_identification_measure_axis_inductance(foc_identification_t *id,
                                                bool d_axis,
                                                float voltage_step_v,
                                                float current_delta_a,
                                                float delta_time_s)
{
    float inductance_h = 0.0f;

    id->state = FOC_ID_STATE_INDUCTANCE;
    if ((common_math_absf(current_delta_a) <= 1.0e-6f) || (delta_time_s <= 0.0f))
    {
        return;
    }

    /*
     * 转子已对齐时，沿 d/q 轴分别施加短脉冲可辨识 Ld 和 Lq。
     * 实际使用应扣除 Rs*I 压降，并限制脉冲能量，防止过流或转子移动。
     */
    inductance_h =
        common_math_absf(voltage_step_v * delta_time_s / current_delta_a);
    if (d_axis)
    {
        id->result.ld_h = inductance_h;
        id->result.valid_mask |= FOC_ID_RESULT_LD;
    }
    else
    {
        id->result.lq_h = inductance_h;
        id->result.valid_mask |= FOC_ID_RESULT_LQ;
    }

    foc_identification_update_valid(id);
}

void foc_identification_accumulate_flux(foc_identification_t *id,
                                        float electrical_speed_rad_s,
                                        float vq_v,
                                        float iq_a)
{
    float flux_estimate_wb = 0.0f;

    id->state = FOC_ID_STATE_FLUX;
    if ((common_math_absf(electrical_speed_rad_s) <= 1.0f) ||
        ((id->result.valid_mask & FOC_ID_RESULT_RESISTANCE) == 0U))
    {
        return;
    }

    /*
     * 在 Id≈0、稳态运行且忽略 Lq*dIq/dt 时：
     *   Vq = Rs*Iq + we*psi_f
     *   psi_f = (Vq-Rs*Iq)/we
     *
     * 低速时分母过小、逆变器电压误差占比高，因此设置最低电角速度门限。
     */
    flux_estimate_wb = (vq_v - (id->result.phase_resistance_ohm * iq_a)) /
                       electrical_speed_rad_s;
    id->flux_acc += common_math_absf(flux_estimate_wb);
    id->flux_sample_count++;
    id->result.flux_linkage_wb = id->flux_acc / (float)id->flux_sample_count;
    id->result.valid_mask |= FOC_ID_RESULT_FLUX;
    foc_identification_update_valid(id);
}

void foc_identification_accumulate_inertia(foc_identification_t *id,
                                           float net_torque_nm,
                                           float mech_accel_rad_s2)
{
    float inertia_estimate = 0.0f;

    id->state = FOC_ID_STATE_INERTIA;
    if (common_math_absf(mech_accel_rad_s2) <= 1.0e-3f)
    {
        return;
    }

    /*
     * 忽略或已补偿摩擦/负载转矩时，机械方程近似为：
     *   Tnet = J*dwm/dt
     *   J = Tnet/accel
     *
     * 真实辨识需要已知转矩常数、平滑速度微分，并在多个加减速段平均。
     */
    inertia_estimate = common_math_absf(net_torque_nm / mech_accel_rad_s2);
    id->inertia_acc += inertia_estimate;
    id->inertia_sample_count++;
    id->result.inertia = id->inertia_acc / (float)id->inertia_sample_count;
    id->result.valid_mask |= FOC_ID_RESULT_INERTIA;
    foc_identification_update_valid(id);
}
