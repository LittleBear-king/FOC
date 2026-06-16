/**
 * @file    foc_safety.c
 * @brief   FOC 安全监控实现，包含去抖、I2T、母线电压和反馈有效性检查。
 *
 * 关键函数:
 * - foc_safety_step_fast(): 每个控制周期更新告警/故障并返回锁存故障。
 * - foc_safety_clear_latched(): 只在无外部停机/硬件保护时清除可恢复故障。
 * - foc_safety_latch_external(): 供硬件比较器、STO 或平台层强制锁存故障。
 */
#include "foc_safety.h"

#include <math.h>
#include <string.h>

#include "common_math.h"

static uint16_t foc_safety_debounce_limit(uint16_t configured)
{
    return configured == 0U ? 1U : configured;
}

static bool foc_safety_debounce(bool condition, uint16_t limit, uint16_t *counter)
{
    if (!condition)
    {
        *counter = 0U;
        return false;
    }

    if (*counter < limit)
    {
        (*counter)++;
    }

    return *counter >= limit;
}

static float foc_safety_max_phase_current_sq(const foc_abc_t *current)
{
    float ia_sq = current->a * current->a;
    float ib_sq = current->b * current->b;
    float ic_sq = current->c * current->c;

    return common_math_maxf(ia_sq, common_math_maxf(ib_sq, ic_sq));
}

static void foc_safety_update_i2t(foc_safety_t *safety,
                                  float phase_current_sq,
                                  uint32_t *active_faults)
{
    float continuous_sq = safety->config.continuous_current_a *
                          safety->config.continuous_current_a;
    float trip_sq = safety->config.i2t_trip_current_a *
                    safety->config.i2t_trip_current_a;
    float ts = safety->config.sample_period_s;

    /*
     * 泄漏 I²t 模型使用 0..1 标幺热负荷：
     *
     *   d(load)/dt = (I²-Icont²)/(Itrip²-Icont²)/Ttrip, I>Icont
     *   d(load)/dt = -1/Tcool,                         I<=Icont
     *
     * 该模型不替代 MOSFET/绕组的精确热网络，但能避免“略低于瞬时过流阈值”
     * 的持续过载无限运行。量产参数应由热试验反标，而不是直接沿用模板值。
     */
    if ((phase_current_sq > continuous_sq) && (trip_sq > continuous_sq))
    {
        float overload_ratio = (phase_current_sq - continuous_sq) /
                               (trip_sq - continuous_sq);
        safety->i2t_load += overload_ratio * ts / safety->config.i2t_trip_time_s;
    }
    else
    {
        safety->i2t_load -= ts / safety->config.i2t_cooldown_time_s;
    }

    safety->i2t_load = common_math_clampf(safety->i2t_load, 0.0f, 1.5f);

    if (safety->i2t_load >= 0.8f)
    {
        safety->warning_flags |= FOC_SAFETY_WARNING_I2T;
    }

    if (safety->i2t_load >= 1.0f)
    {
        *active_faults |= FOC_FAULT_I2T_OVERLOAD;
    }
}

void foc_safety_init(foc_safety_t *safety, const foc_safety_config_t *config)
{
    foc_safety_config_t local = *config;

    if (local.sample_period_s <= 0.0f)
    {
        local.sample_period_s = 0.0001f;
    }

    if (local.phase_current_trip_a <= 0.0f)
    {
        local.phase_current_trip_a = 1.0f;
    }

    if ((local.continuous_current_a <= 0.0f) ||
        (local.continuous_current_a >= local.phase_current_trip_a))
    {
        local.continuous_current_a = 0.7f * local.phase_current_trip_a;
    }

    if (local.i2t_trip_current_a <= local.continuous_current_a)
    {
        local.i2t_trip_current_a = local.phase_current_trip_a;
    }

    if (local.i2t_trip_time_s <= 0.0f)
    {
        local.i2t_trip_time_s = 5.0f;
    }

    if (local.i2t_cooldown_time_s <= 0.0f)
    {
        local.i2t_cooldown_time_s = 20.0f;
    }

    (void)memset(safety, 0, sizeof(*safety));
    safety->config = local;
}

void foc_safety_reset(foc_safety_t *safety)
{
    foc_safety_config_t config = safety->config;

    (void)memset(safety, 0, sizeof(*safety));
    safety->config = config;
}

void foc_safety_clear_latched(foc_safety_t *safety)
{
    safety->active_faults = 0U;
    safety->latched_faults = 0U;
    safety->warning_flags = 0U;
    safety->undervoltage_counter = 0U;
    safety->overvoltage_counter = 0U;
    safety->feedback_invalid_counter = 0U;
}

uint32_t foc_safety_step_fast(foc_safety_t *safety, const foc_safety_input_t *input)
{
    uint32_t active = input->subsystem_faults;
    float phase_current_sq = 0.0f;
    float trip_current_sq = safety->config.phase_current_trip_a *
                            safety->config.phase_current_trip_a;

    /*
     * active 表示“本拍仍在发生的故障”，latched_faults 表示“曾经发生过且尚未人工清除”。
     * 两者分离后，上层既能知道当前是否还在过流/过温，也能在条件瞬时消失后继续保持
     * PWM 禁止，避免功率级自行抖动重启。
     */
    safety->warning_flags = FOC_SAFETY_WARNING_NONE;

    if ((!common_math_isfinite(input->bus_voltage_v)) ||
        (!common_math_isfinite(input->phase_current_a.a)) ||
        (!common_math_isfinite(input->phase_current_a.b)) ||
        (!common_math_isfinite(input->phase_current_a.c)) ||
        (input->temperature_valid && !common_math_isfinite(input->temperature_c)))
    {
        active |= FOC_FAULT_NUMERIC_INVALID;
    }
    else
    {
        phase_current_sq = foc_safety_max_phase_current_sq(&input->phase_current_a);
    }

    /* 硬件 Break 和 STO 不去抖，任何一拍检测到都必须立即锁存停机。 */
    if (input->hardware_break_active)
    {
        active |= FOC_FAULT_HARDWARE_BREAK;
    }

    if (input->sto_active)
    {
        active |= FOC_FAULT_STO_ACTIVE;
    }

    if (phase_current_sq > trip_current_sq)
    {
        active |= FOC_FAULT_OVERCURRENT;
    }

    /*
     * 上电母线建立阶段允许欠压等待；一旦离开 WAIT_BUS，欠压和过压都必须连续
     * 多拍确认，避免 ADC 单点毛刺误停机。硬件过压钳位仍应独立于本软件路径。
     */
    if (foc_safety_debounce(input->run_request &&
                            !input->waiting_for_bus &&
                            (input->bus_voltage_v < safety->config.bus_voltage_min_v),
                            foc_safety_debounce_limit(safety->config.bus_fault_debounce_samples),
                            &safety->undervoltage_counter))
    {
        active |= FOC_FAULT_BUS_UNDERVOLTAGE;
    }

    if (foc_safety_debounce(input->bus_voltage_v > safety->config.bus_voltage_max_v,
                            foc_safety_debounce_limit(safety->config.bus_fault_debounce_samples),
                            &safety->overvoltage_counter))
    {
        active |= FOC_FAULT_BUS_OVERVOLTAGE;
    }

    if (foc_safety_debounce(input->feedback_required && !input->feedback_valid,
                            foc_safety_debounce_limit(safety->config.feedback_debounce_samples),
                            &safety->feedback_invalid_counter))
    {
        active |= FOC_FAULT_SENSOR_INVALID;
    }

    if (input->temperature_valid)
    {
        if (input->temperature_c >= safety->config.temperature_warning_c)
        {
            safety->warning_flags |= FOC_SAFETY_WARNING_TEMPERATURE;
        }

        if (input->temperature_c >= safety->config.temperature_trip_c)
        {
            active |= FOC_FAULT_OVERTEMPERATURE;
        }
    }

    if ((active & FOC_FAULT_NUMERIC_INVALID) == 0U)
    {
        foc_safety_update_i2t(safety, phase_current_sq, &active);
    }

    safety->active_faults = active;
    safety->latched_faults |= active;
    return safety->latched_faults;
}

void foc_safety_latch_external(foc_safety_t *safety, uint32_t fault_flags)
{
    /* 外部模块一旦确认硬故障，直接并入锁存集合，不等待本模块下一轮条件判断。 */
    safety->latched_faults |= fault_flags;
}
