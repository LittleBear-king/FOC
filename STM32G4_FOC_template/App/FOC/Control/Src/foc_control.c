/**
 * @file    foc_control.c
 * @brief   FOC 电流环和速度环控制实现。
 *
 * 关键函数:
 * - foc_current_controller_run(): 快环核心，完成 Park 域电流闭环、限压和调制。
 * - foc_speed_controller_run(): 慢环速度 PI，按 divider 输出 Iq 给定。
 * - foc_current_controller_reset(): 故障、停机或模式切换时清空控制器状态。
 */
#include "foc_control.h"

#include <math.h>
#include <string.h>

#include "common_math.h"
#include "foc_math.h"

static float foc_pi_run_internal(foc_pi_controller_t *pi, float error, float sample_period_s)
{
    /* FOC 层统一复用 Common 中带条件积分抗饱和的 PI 实现。 */
    return common_pi_run(pi, error, sample_period_s);
}

void foc_pi_init(foc_pi_controller_t *pi,
                 float kp,
                 float ki,
                 float integral_limit,
                 float output_limit)
{
    common_pi_init(pi, kp, ki, integral_limit, output_limit);
}

void foc_pi_reset(foc_pi_controller_t *pi)
{
    common_pi_reset(pi);
}

float foc_pi_run(foc_pi_controller_t *pi, float error, float sample_period_s)
{
    return foc_pi_run_internal(pi, error, sample_period_s);
}

void foc_current_controller_init(foc_current_controller_t *controller,
                                 const foc_motor_params_t *motor,
                                 const foc_limits_t *limits,
                                 float sample_period_s)
{
    /*
     * 电流环参数按一阶对象带宽法整定：
     *
     *   被控对象近似为 G(s) = 1 / (L*s + R)
     *   Kp = L * wc
     *   Ki = R * wc
     *
     * 这里使用 (Ld + Lq) / 2 作为等效电感，使同一组 PI 参数可以覆盖表贴式
     * PMSM 和轻度凸极电机。对于 Ld/Lq 差异较大的 IPM，建议分别计算 d/q 轴增益。
     */
    float electrical_inductance = 0.5f * (motor->ld_h + motor->lq_h);
    float kp = electrical_inductance * motor->current_loop_bandwidth_rad_s;
    float ki = motor->phase_resistance_ohm * motor->current_loop_bandwidth_rad_s;

    /*
     * SVPWM 线性区可用相电压矢量幅值约为 Vbus/sqrt(3)。
     * max_modulation 继续保留余量，避免过调制和窄脉冲破坏 ADC 采样窗口。
     */
    float v_limit = limits->bus_voltage_max_v * limits->max_modulation * FOC_ONE_BY_SQRT3_F;

    memset(controller, 0, sizeof(*controller));
    controller->motor = *motor;
    controller->limits = *limits;
    controller->sample_period_s = sample_period_s;
    controller->modulation.type = FOC_MODULATION_TYPE_SVPWM;
    controller->modulation.min_duty = limits->min_duty;
    controller->modulation.max_duty = limits->max_duty;
    controller->deadtime.enabled = limits->deadtime_comp_voltage_v > 0.0f;
    controller->deadtime.compensation_voltage_v = limits->deadtime_comp_voltage_v;
    controller->deadtime.current_threshold_a = 0.05f;

    foc_pi_init(&controller->d_axis, kp, ki, v_limit, v_limit);
    foc_pi_init(&controller->q_axis, kp, ki, v_limit, v_limit);
}

void foc_current_controller_set_modulation(foc_current_controller_t *controller,
                                           foc_modulation_type_t type)
{
    controller->modulation.type = type;
}

void foc_current_controller_set_deadtime(foc_current_controller_t *controller,
                                         bool enabled,
                                         float compensation_voltage_v,
                                         float current_threshold_a)
{
    controller->deadtime.enabled = enabled;
    controller->deadtime.compensation_voltage_v = compensation_voltage_v;
    controller->deadtime.current_threshold_a = current_threshold_a;
}

void foc_current_controller_reset(foc_current_controller_t *controller)
{
    /* 复位后 dq 电流环重新从“零积分、零上一拍电压”开始，适合故障后冷启动。 */
    foc_pi_reset(&controller->d_axis);
    foc_pi_reset(&controller->q_axis);
    memset(&controller->last_v_dq, 0, sizeof(controller->last_v_dq));
}

void foc_current_controller_run(foc_current_controller_t *controller,
                                const foc_dq_t *i_dq_ref,
                                const foc_dq_t *i_dq_meas,
                                const foc_abc_t *i_abc_meas,
                                float electrical_speed_rad_s,
                                float electrical_angle_rad,
                                float bus_voltage_v,
                                const foc_alpha_beta_t *v_ab_injection,
                                foc_dq_t *v_dq_out,
                                foc_alpha_beta_t *v_ab_out,
                                foc_phase_duty_t *duty_out)
{
    /*
     * 输入输出边界：
     *  - i_dq_ref / i_dq_meas 位于同步旋转坐标系，是 PI 的直接工作对象
     *  - i_abc_meas 用于死区补偿判定三相导通方向
     *  - v_ab_injection 允许在主电流环之外叠加 HFI/辨识电压
     *
     * 函数内部始终保持“先求 dq 主电压，再转换到 alpha-beta，再补偿/注入，再调制”
     * 的顺序，避免不同坐标系量混合造成物理意义不清。
     *
     * PMSM 在同步旋转坐标系下的稳态电压方程：
     *
     *   vd = Rs*id + Ld*did/dt - we*Lq*iq
     *   vq = Rs*iq + Lq*diq/dt + we*(Ld*id + psi_f)
     *
     * PI 负责电阻和动态项，下面两个前馈项主动补偿 dq 交叉耦合及永磁体反电动势。
     * 电角速度符号、Park 变换方向和电机相序必须一致，否则前馈会变成正反馈。
     */
    float v_limit = bus_voltage_v * controller->limits.max_modulation * FOC_ONE_BY_SQRT3_F;
    float vd_decouple = -electrical_speed_rad_s * controller->motor.lq_h * i_dq_meas->q;
    float vq_decouple = electrical_speed_rad_s *
                        ((controller->motor.ld_h * i_dq_meas->d) +
                         controller->motor.pm_flux_linkage_wb);
    float vd = 0.0f;
    float vq = 0.0f;
    float magnitude = 0.0f;
    float scale = 1.0f;

    common_pi_set_limits(&controller->d_axis, v_limit, v_limit);
    common_pi_set_limits(&controller->q_axis, v_limit, v_limit);

    /* 先闭合两个电流 PI，再叠加模型前馈解耦电压。 */
    vd = foc_pi_run_internal(&controller->d_axis,
                             i_dq_ref->d - i_dq_meas->d,
                             controller->sample_period_s) + vd_decouple;
    vq = foc_pi_run_internal(&controller->q_axis,
                             i_dq_ref->q - i_dq_meas->q,
                             controller->sample_period_s) + vq_decouple;

    /*
     * dq 电压圆限幅保持电压矢量方向不变，比逐轴削顶更不容易引入转矩方向畸变。
     * 当前 PI 自身有条件积分抗饱和；若后续要求更高动态性能，可加入矢量限幅后的
     * back-calculation，把实际输出与 PI 原始输出之差反馈到积分器。
     */
    magnitude = common_math_sqrtf((vd * vd) + (vq * vq));
    if ((magnitude > v_limit) && (magnitude > 1.0e-6f))
    {
        scale = v_limit / magnitude;
        vd *= scale;
        vq *= scale;
    }

    v_dq_out->d = vd;
    v_dq_out->q = vq;
    controller->last_v_dq = *v_dq_out;

    /* 将同步坐标系电压旋回定子坐标系，随后再处理逆变器非理想和额外注入。 */
    foc_math_inverse_park(v_dq_out, electrical_angle_rad, v_ab_out);

    /*
     * 死区补偿依赖相电流方向，因此必须在反 Park 后按三相符号补偿，
     * 再通过 Clarke 形式叠加到 alpha-beta 电压。
     */
    foc_deadtime_compensate(&controller->deadtime, i_abc_meas, v_ab_out);

    if (v_ab_injection != 0)
    {
        /*
         * HFI 或辨识电压属于定子坐标系附加激励。它不参与常规 dq PI 计算，
         * 从而保持主控制器与观测器/辨识算法解耦。
         */
        v_ab_out->alpha += v_ab_injection->alpha;
        v_ab_out->beta += v_ab_injection->beta;
    }

    /*
     * 死区补偿和高频注入可能使最终电压再次越过母线能力，因此调制前必须二次限幅。
     * 若省略此处，调制器会靠占空比裁剪兜底，输出矢量角度会发生不可控畸变。
     */
    magnitude = common_math_sqrtf((v_ab_out->alpha * v_ab_out->alpha) +
                                  (v_ab_out->beta * v_ab_out->beta));
    if ((magnitude > v_limit) && (magnitude > 1.0e-6f))
    {
        scale = v_limit / magnitude;
        v_ab_out->alpha *= scale;
        v_ab_out->beta *= scale;
    }

    foc_modulation_run(&controller->modulation, v_ab_out, bus_voltage_v, duty_out);
}

void foc_speed_controller_init(foc_speed_controller_t *controller,
                               float bandwidth_rad_s,
                               float output_limit_a,
                               float sample_period_s,
                               uint16_t divider)
{
    /*
     * 当前速度环使用经验带宽映射，适合作为安全初值，不是严格机械模型整定。
     * 已知惯量 J 时，推荐依据机械对象 J*s+B 重新计算 Kp/Ki，并保证速度环带宽
     * 至少比电流环低 5~10 倍。
     */
    float kp = bandwidth_rad_s * 0.02f;
    float ki = bandwidth_rad_s * bandwidth_rad_s * 0.002f;

    if (divider == 0U)
    {
        divider = 1U;
    }

    (void)memset(controller, 0, sizeof(*controller));
    controller->sample_period_s = sample_period_s * (float)divider;
    controller->divider = divider;
    foc_pi_init(&controller->pi, kp, ki, output_limit_a, output_limit_a);
}

void foc_speed_controller_reset(foc_speed_controller_t *controller)
{
    /* 连同分频计数一起清零，确保重新使能时从完整周期开始积分。 */
    controller->counter = 0U;
    controller->iq_ref_a = 0.0f;
    foc_pi_reset(&controller->pi);
}

bool foc_speed_controller_run(foc_speed_controller_t *controller,
                              float speed_ref_rad_s,
                              float speed_fb_rad_s,
                              float *iq_ref_out)
{
    /*
     * 该函数输出的是“本拍应沿用的 Iq 参考”，而不是“本拍是否有新算出来的 Iq”。
     * 因此即使返回 false，调用方也仍应使用 `iq_ref_out` 作为后续转矩策略输入。
     *
     * 速度环通过 divider 在电流快环中分频运行。未到更新拍时保持上一拍 Iq，
     * 避免速度 PI 的实际采样周期与积分计算周期不一致。
     */
    controller->counter++;
    if (controller->counter < controller->divider)
    {
        *iq_ref_out = controller->iq_ref_a;
        return false;
    }

    controller->counter = 0U;
    controller->iq_ref_a = foc_pi_run_internal(&controller->pi,
                                               speed_ref_rad_s - speed_fb_rad_s,
                                               controller->sample_period_s);
    *iq_ref_out = controller->iq_ref_a;
    return true;
}
