/**
 * @file    foc_torque.c
 * @brief   转矩到 Id/Iq 电流参考的策略实现。
 *
 * 关键函数:
 * - foc_torque_build_current_ref(): 统一执行 Iq 限幅、MTPA、弱磁和电流圆约束。
 */
#include "foc_torque.h"

#include <math.h>

#include "common_math.h"

static float foc_torque_mtpa_id(const foc_torque_config_t *config, float iq_a)
{
    /*
     * IPMSM 转矩方程：
     *
     *   Te = 1.5*p*[psi_f*Iq + (Ld-Lq)*Id*Iq]
     *
     * 在给定电流幅值下令转矩最大，可得到当前使用的解析 Id 解。
     * 当 Ld≈Lq 时磁阻转矩接近 0，表贴式 PMSM 的最优结果退化为 Id=0。
     */
    float delta_l = config->motor.lq_h - config->motor.ld_h;
    float flux = config->motor.pm_flux_linkage_wb;
    float root_term = 0.0f;

    if (common_math_absf(delta_l) < 1.0e-8f)
    {
        return 0.0f;
    }

    root_term = (flux * flux) + (8.0f * delta_l * delta_l * iq_a * iq_a);
    return (flux - common_math_sqrtf(root_term)) / (4.0f * delta_l);
}

static float foc_torque_field_weakening_id(const foc_torque_config_t *config,
                                           float electrical_speed_rad_s)
{
    /*
     * 高速区反电动势接近母线电压上限，需要注入负 Id 抵消永磁体磁链。
     * 当前采用“超过基速后线性增加负 Id”的工程化策略，优点是稳定、参数少；
     * 它不是基于实时电压裕量闭环的最优弱磁，量产高速应用可改成电压环弱磁。
     */
    float speed_abs = common_math_absf(electrical_speed_rad_s);
    float ratio = 0.0f;

    if (speed_abs <= config->limits.base_electrical_speed_rad_s)
    {
        return 0.0f;
    }

    ratio = (speed_abs - config->limits.base_electrical_speed_rad_s) /
            config->limits.base_electrical_speed_rad_s;

    return -common_math_clampf(ratio * config->limits.field_weakening_current_a,
                               0.0f,
                               config->limits.field_weakening_current_a);
}

void foc_torque_build_current_ref(const foc_torque_config_t *config,
                                  float iq_command_a,
                                  float electrical_speed_rad_s,
                                  foc_dq_t *current_ref_out)
{
    float id_ref = 0.0f;
    float id_limit = common_math_minf(config->limits.field_weakening_current_a,
                                      config->limits.max_phase_current_a);
    float iq_limit_from_circle = 0.0f;

    /*
     * 这一步的职责不是“求最优转矩”，而是把上层抽象的转矩诉求变成物理上可执行、
     * 且不越过电流边界的 dq 参考。
     */

    /* 上层命令先受 Iq 限制，任何策略都不能绕过系统电流保护边界。 */
    float iq_ref = common_math_clampf(iq_command_a,
                                      -config->limits.max_iq_current_a,
                                      config->limits.max_iq_current_a);

    switch (config->strategy)
    {
        case FOC_TORQUE_STRATEGY_MTPA:
            id_ref = foc_torque_mtpa_id(config, iq_ref);
            break;

        case FOC_TORQUE_STRATEGY_FIELD_WEAKENING:
            id_ref = foc_torque_field_weakening_id(config, electrical_speed_rad_s);
            break;

        case FOC_TORQUE_STRATEGY_MTPA_FW:
            /*
             * 组合策略先叠加 MTPA Id 与弱磁 Id，再由函数末尾的 Id 边界和总电流圆
             * 统一限制，避免两种策略各自合法、叠加后却超出逆变器电流能力。
             */
            id_ref = foc_torque_mtpa_id(config, iq_ref) +
                     foc_torque_field_weakening_id(config, electrical_speed_rad_s);
            break;

        case FOC_TORQUE_STRATEGY_IQ_ONLY:
        default:
            id_ref = 0.0f;
            break;
    }

    /* field_weakening_current_a 同时作为允许的 Id 绝对值边界。 */
    current_ref_out->d = common_math_clampf(id_ref,
                                            -id_limit,
                                            id_limit);

    /*
     * MTPA 和弱磁都会占用 d 轴电流，如果仍允许 Iq 达到独立上限，总电流可能满足：
     *
     *   sqrt(Id² + Iq²) > Imax
     *
     * 这会绕过相电流能力边界。最终按电流圆重新计算可用 Iq，优先保留保护磁链所需
     * 的 Id，再削减转矩电流。Imax 当前复用 max_phase_current_a；产品可进一步拆分
     * 峰值/连续 dq 电流限制并结合 I²t 动态降额。
     */
    if (config->limits.max_phase_current_a > common_math_absf(current_ref_out->d))
    {
        iq_limit_from_circle = common_math_sqrtf((config->limits.max_phase_current_a *
                                                  config->limits.max_phase_current_a) -
                                                 (current_ref_out->d * current_ref_out->d));
    }

    iq_limit_from_circle = common_math_minf(iq_limit_from_circle,
                                            config->limits.max_iq_current_a);
    current_ref_out->q = common_math_clampf(iq_ref,
                                             -iq_limit_from_circle,
                                             iq_limit_from_circle);
}
