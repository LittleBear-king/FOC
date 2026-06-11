#include "foc_observer.h"

#include <math.h>
#include <string.h>

#include "common_math.h"

static void foc_observer_pll_config(foc_observer_t *observer)
{
    if (observer->config.pll_bandwidth <= 0.0f)
    {
        observer->config.pll_bandwidth = 400.0f;
    }

    /*
     * 按临界阻尼附近的二阶 PLL 配置：
     *   Kp = 2*wc
     *   Ki = wc^2
     *
     * 这里通过 0.25*Kp^2 得到 Ki=wc^2。带宽越大跟踪越快，但角度噪声和
     * 速度纹波也越大；无感切换前应确认 PLL 在目标强拖速度下稳定锁定。
     */
    observer->pll.kp = 2.0f * observer->config.pll_bandwidth;
    observer->pll.ki = 0.25f * observer->pll.kp * observer->pll.kp;
}

static void foc_observer_pll_seed(foc_observer_t *observer, float angle_rad, float speed_rad_s)
{
    /*
     * 开环强拖切入观测器前，用当前开环角度/速度初始化 PLL。
     * 这样可避免 PLL 从零状态追赶真实转速，降低切换瞬间的相位冲击。
     */
    observer->pll.phase_rad = common_math_wrap_pm_pi(angle_rad);
    observer->pll.speed_rad_s = speed_rad_s;
}

static void foc_observer_pll_step(foc_observer_t *observer, float raw_angle)
{
    float ts = observer->config.sample_period_s;
    float phase_error = common_math_wrap_pm_pi(raw_angle - observer->pll.phase_rad);

    /*
     * 相位误差经积分形成速度估计，速度再积分形成相位；比例项直接修正相位。
     * phase_error 必须先包络到 [-pi,pi]，否则跨越 ±pi 时会产生近 2pi 的假误差。
     */
    observer->pll.speed_rad_s += observer->pll.ki * phase_error * ts;
    observer->pll.phase_rad = common_math_wrap_pm_pi(observer->pll.phase_rad +
                                                     (observer->pll.speed_rad_s * ts) +
                                                     (observer->pll.kp * phase_error * ts));
}

void foc_observer_init(foc_observer_t *observer, const foc_observer_config_t *config)
{
    (void)memset(observer, 0, sizeof(*observer));
    observer->config = *config;

    /*
     * 为关键参数提供保守默认值，防止上层遗漏配置后出现除零或“有输出但不收敛”。
     * 产品参数仍应由电机辨识结果和实际控制频率覆盖。
     */
    if (observer->config.sample_period_s <= 0.0f)
    {
        observer->config.sample_period_s = 0.0001f;
    }

    if (observer->config.observer_gain <= 0.0f)
    {
        observer->config.observer_gain = 900.0f;
    }

    if (observer->config.sliding_gain <= 0.0f)
    {
        observer->config.sliding_gain = 1200.0f;
    }

    foc_observer_pll_config(observer);
}

void foc_observer_reset(foc_observer_t *observer)
{
    foc_observer_config_t config = observer->config;

    /* 只清动态状态，保留算法选择、电机参数和增益配置。 */
    (void)memset(observer, 0, sizeof(*observer));
    observer->config = config;
    foc_observer_pll_config(observer);
}

void foc_observer_seed_open_loop(foc_observer_t *observer, float angle_rad, float speed_rad_s)
{
    foc_observer_pll_seed(observer, angle_rad, speed_rad_s);
    observer->output.electrical_angle_rad = common_math_wrap_pm_pi(angle_rad);
    observer->output.electrical_speed_rad_s = speed_rad_s;
}

static void foc_observer_run_open_loop(foc_observer_t *observer,
                                       float open_loop_angle_rad,
                                       float open_loop_speed_rad_s)
{
    /* 调试/仿真旁路：原样发布启动状态机生成的角度和速度。 */
    observer->output.valid = true;
    observer->output.locked = true;
    observer->output.electrical_angle_rad = common_math_wrap_pm_pi(open_loop_angle_rad);
    observer->output.electrical_speed_rad_s = open_loop_speed_rad_s;
}

static void foc_observer_run_flux_pll(foc_observer_t *observer,
                                      const foc_alpha_beta_t *i_ab,
                                      const foc_alpha_beta_t *v_ab,
                                      float open_loop_angle_rad,
                                      float open_loop_speed_rad_s)
{
    /*
     * 磁链观测器基于定子电压方程：
     *
     *   d(psi_s)/dt = v_s - Rs*i_s
     *   psi_pm = psi_s - Ls*i_s
     *
     * 对 v-Ri 积分得到定子磁链 flux_state，再减去电感磁链得到永磁体磁链
     * eta_state。永磁体磁链向量的 atan2 即转子电角度。
     *
     * 当前使用 Ls=(Ld+Lq)/2，适合 SPMSM 或轻度凸极电机；强凸极 IPM 应使用
     * 更完整的 dq 模型或扩展反电动势模型。
     */
    float ts = observer->config.sample_period_s;
    float rs = observer->config.motor.phase_resistance_ohm;
    float ls = 0.5f * (observer->config.motor.ld_h + observer->config.motor.lq_h);
    float psi_f = observer->config.motor.pm_flux_linkage_wb;
    float psi_f_sq = psi_f * psi_f;
    float y_alpha = observer->last_v_ab.alpha - (rs * i_ab->alpha);
    float y_beta = observer->last_v_ab.beta - (rs * i_ab->beta);
    float eta_norm_sq = 0.0f;
    float eta_factor = 0.0f;
    float raw_angle = 0.0f;

    /*
     * 欧拉积分电压模型。低速时 v-Ri 很小，ADC/死区/电压模型偏置会被积分放大，
     * 因此磁链观测器通常需要先强拖到一定速度后再接管。
     */
    observer->flux_state.alpha += y_alpha * ts;
    observer->flux_state.beta += y_beta * ts;
    observer->eta_state.alpha = observer->flux_state.alpha - (ls * i_ab->alpha);
    observer->eta_state.beta = observer->flux_state.beta - (ls * i_ab->beta);

    eta_norm_sq = (observer->eta_state.alpha * observer->eta_state.alpha) +
                  (observer->eta_state.beta * observer->eta_state.beta);

    if (psi_f_sq > 1.0e-8f)
    {
        /*
         * 非线性幅值校正把 |eta| 拉回已知永磁磁链 psi_f：
         *   correction ~ (psi_f^2-|eta|^2)*eta
         *
         * observer_gain 太小会收敛慢，太大会放大电流噪声并引起离散振荡。
         */
        eta_factor = 0.5f * observer->config.observer_gain *
                     ((psi_f_sq - eta_norm_sq) / psi_f_sq);
        observer->flux_state.alpha += eta_factor * observer->eta_state.alpha * ts;
        observer->flux_state.beta += eta_factor * observer->eta_state.beta * ts;
        observer->eta_state.alpha = observer->flux_state.alpha - (ls * i_ab->alpha);
        observer->eta_state.beta = observer->flux_state.beta - (ls * i_ab->beta);
    }

    observer->last_v_ab = *v_ab;

    /* 原始磁链角度先经过 PLL，避免直接 atan2 的角度噪声进入 Park 变换。 */
    raw_angle = atan2f(observer->eta_state.beta, observer->eta_state.alpha);
    foc_observer_pll_step(observer, raw_angle);

    if ((eta_norm_sq > (0.1f * psi_f_sq)) && (eta_norm_sq < (4.0f * psi_f_sq)))
    {
        /* 连续多拍处于合理磁链幅值区间后才声明有效，过滤瞬时假收敛。 */
        observer->stable_counter++;
    }
    else
    {
        /* 发散时丢弃锁定状态，并重新贴近开环轨迹等待再次收敛。 */
        observer->stable_counter = 0U;
        foc_observer_pll_seed(observer, open_loop_angle_rad, open_loop_speed_rad_s);
    }

    observer->output.valid = observer->stable_counter > 20U;
    observer->output.locked = observer->output.valid;
    observer->output.electrical_angle_rad = observer->pll.phase_rad;
    observer->output.electrical_speed_rad_s = observer->pll.speed_rad_s;
}

static void foc_observer_run_smo(foc_observer_t *observer,
                                 const foc_alpha_beta_t *i_ab,
                                 const foc_alpha_beta_t *v_ab)
{
    /*
     * 当前是轻量反电动势/SMO 接口实现：
     *   e_est <- LPF(v - Rs*i)
     *
     * 它保留了 SMO 的统一接口和 PLL 后端，但尚未实现电流模型、符号滑模项、
     * sat 边界层及反电动势相位补偿。因此可用于架构联调，不应直接视为量产 SMO。
     */
    float rs = observer->config.motor.phase_resistance_ohm;
    float gain = observer->config.sliding_gain;
    float raw_angle = 0.0f;

    observer->back_emf.alpha += gain *
                                ((v_ab->alpha - rs * i_ab->alpha) - observer->back_emf.alpha) *
                                observer->config.sample_period_s;
    observer->back_emf.beta += gain *
                               ((v_ab->beta - rs * i_ab->beta) - observer->back_emf.beta) *
                               observer->config.sample_period_s;

    /*
     * 反电动势与转子磁链约有 90° 电角度关系，具体偏移取决于坐标系和相序约定。
     * 当前未额外补偿，启用前必须与编码器角度对比确认方向和固定偏差。
     */
    raw_angle = atan2f(observer->back_emf.beta, observer->back_emf.alpha);
    foc_observer_pll_step(observer, raw_angle);

    /* 反电动势过低时角度不可观，因此以最低速度门限作为基础有效性条件。 */
    observer->output.valid = common_math_absf(observer->pll.speed_rad_s) > 5.0f;
    observer->output.locked = observer->output.valid;
    observer->output.electrical_angle_rad = observer->pll.phase_rad;
    observer->output.electrical_speed_rad_s = observer->pll.speed_rad_s;
}

static void foc_observer_run_mras(foc_observer_t *observer,
                                  const foc_alpha_beta_t *i_ab,
                                  const foc_alpha_beta_t *v_ab)
{
    /*
     * MRAS 正式实现应同时运行“参考模型”和“可调模型”，利用两者误差通过
     * 自适应律更新速度/参数。当前仅复用反电动势估计和 PLL，是接口骨架，
     * 后续可在此加入电流模型、Popov 稳定自适应律及 Rs 在线修正。
     */
    foc_observer_run_smo(observer, i_ab, v_ab);
}

static void foc_observer_run_hfi(foc_observer_t *observer,
                                 float open_loop_angle_rad,
                                 float open_loop_speed_rad_s)
{
    /*
     * HFI 利用凸极电机 Ld!=Lq 时高频阻抗随转子角度变化的特性辨识零低速位置。
     * 本函数目前只生成沿估计 d 轴的正弦注入电压：
     *
     *   v_hfi_ab = Vh*sin(wh*t)*[cos(theta), sin(theta)]
     *
     * 完整 HFI 还需要同步解调高频电流、低通提取位置误差、PLL 跟踪以及南北极
     * 极性辨识。未完成这些环节前 output.valid 保持 false。
     */
    float sin_hfi = 0.0f;
    float cos_theta = 1.0f;
    float sin_theta = 0.0f;

    observer->hfi_phase_rad = common_math_wrap_0_2pi(observer->hfi_phase_rad +
                                                     (COMMON_TWO_PI_F *
                                                      observer->config.hfi_frequency_hz *
                                                      observer->config.sample_period_s));
    common_math_sin_cos(observer->hfi_phase_rad, &sin_hfi, 0);
    common_math_sin_cos(open_loop_angle_rad, &sin_theta, &cos_theta);

    observer->output.injection_v_ab.alpha = observer->config.hfi_voltage_v * sin_hfi * cos_theta;
    observer->output.injection_v_ab.beta = observer->config.hfi_voltage_v * sin_hfi * sin_theta;
    observer->output.electrical_angle_rad = common_math_wrap_pm_pi(open_loop_angle_rad);
    observer->output.electrical_speed_rad_s = open_loop_speed_rad_s;
    observer->output.valid = false;
    observer->output.locked = false;
}

void foc_observer_run(foc_observer_t *observer,
                      const foc_alpha_beta_t *i_ab,
                      const foc_alpha_beta_t *v_ab,
                      float open_loop_angle_rad,
                      float open_loop_speed_rad_s)
{
    /* 每拍先清零附加注入，避免从 HFI 切换到其他观测器后残留高频电压。 */
    observer->output.injection_v_ab.alpha = 0.0f;
    observer->output.injection_v_ab.beta = 0.0f;

    switch (observer->config.type)
    {
        case FOC_OBSERVER_TYPE_DISABLED:
            observer->output.valid = false;
            observer->output.locked = false;
            observer->output.electrical_angle_rad = common_math_wrap_pm_pi(open_loop_angle_rad);
            observer->output.electrical_speed_rad_s = open_loop_speed_rad_s;
            break;

        case FOC_OBSERVER_TYPE_OPEN_LOOP:
            foc_observer_run_open_loop(observer, open_loop_angle_rad, open_loop_speed_rad_s);
            break;

        case FOC_OBSERVER_TYPE_FLUX_PLL:
            foc_observer_run_flux_pll(observer,
                                      i_ab,
                                      v_ab,
                                      open_loop_angle_rad,
                                      open_loop_speed_rad_s);
            break;

        case FOC_OBSERVER_TYPE_SMO:
            foc_observer_run_smo(observer, i_ab, v_ab);
            break;

        case FOC_OBSERVER_TYPE_MRAS:
            foc_observer_run_mras(observer, i_ab, v_ab);
            break;

        case FOC_OBSERVER_TYPE_HFI:
        default:
            foc_observer_run_hfi(observer, open_loop_angle_rad, open_loop_speed_rad_s);
            break;
    }
}
