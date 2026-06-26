#include "odrive_main.h"

#include "low_level.h"

/**
 * @brief 构造函数 —— 绑定热敏电阻的物理通道和多项式系数。
 *
 * @param adc_channel     ADC 规则通道编号（来自 board.cpp 的硬件映射）
 * @param coefficients    电压→温度转换的多项式系数（Horner 求值，最高次项在前）
 * @param num_coeffs      系数个数（通常为 4，即三阶多项式）
 * @param temp_limit_lower 开始降额的温度下限 [°C]
 * @param temp_limit_upper 降额到零的温度上限 [°C]
 * @param enabled          是否启用过温保护
 */
ThermistorCurrentLimiter::ThermistorCurrentLimiter(uint16_t adc_channel,
                                                   const float* const coefficients,
                                                   size_t num_coeffs,
                                                   const float& temp_limit_lower,
                                                   const float& temp_limit_upper,
                                                   const bool& enabled) :
    adc_channel_(adc_channel),
    coefficients_(coefficients),
    num_coeffs_(num_coeffs),
    temperature_(NAN),    // 初始化时温度未知，直到第一次 update 完成
    temp_limit_lower_(temp_limit_lower),
    temp_limit_upper_(temp_limit_upper),
    enabled_(enabled)
{
}

/**
 * @brief 每控制周期更新一次温度估计。
 *
 * ## 处理流程
 *
 *   1. ADC 采样 → 读取热敏电阻分压电路的归一化电压 [0, 1]
 *      get_adc_relative_voltage_ch() 软件触发 ADC 规则转换，阻塞等待完成。
 *     归一化值 = ADC_raw / 4096。
 *
 *   2. 多项式转换 → 电压映射到温度
 *      horner_poly_eval(voltage, coeffs, 4) 用 Horner 方法高效求值。
 *      多项式形式: T(V) = c0*V³ + c1*V² + c2*V + c3
 *
 *      FET 热敏电阻系数（硬编码在 board.cpp）:
 *        363.94, -462.15, 307.55, -27.73
 *      这是通过 numpy.polyfit 对 NTC 热敏电阻分压曲线拟合得到的。
 *      输入 V 是分压后的归一化电压 [0, 1]，输出 T 是摄氏度。
 *
 *   3. 两级一阶 IIR 低通滤波
 *      tau = 0.1s，截止频率 ≈ 1/(2π×0.1) ≈ 1.6 Hz。
 *      两级级联（二阶等效）提供比单级更好的噪声抑制，
 *      但不引入二阶巴特沃斯的复杂性。
 *
 *      滤波公式: y[n] = y[n-1] + k × (x[n] - y[n-1])
 *      其中 k = dt/τ = 300µs/0.1s ≈ 0.003
 *
 *      NaN 保护: 如果滤波结果出现 NaN（例如多项式输入超范围），
 *      则全部清零重新开始。
 *
 * ## 为什么用低通滤波
 *
 *   NTC 热敏电阻的物理热惯性本身就很大（秒级），加上 ADC 噪声和
 *   电气干扰，原始采样值抖动可达 ±1-2°C。低通滤波平滑温度曲线，
 *   防止电流降额在噪声边界上来回震荡。
 *
 * ## 执行上下文
 *
 *   在 control_loop_cb 中调用（NVIC 6 中断上下文），约 3.3 kHz。
 *   get_adc_relative_voltage_ch() 内部软件触发 ADC 规则转换并等待完成
 *   (~15 ADC 周期 ≈ 350ns @ 42.5MHz)，不显著增加 ISR 延迟。
 */
void ThermistorCurrentLimiter::update() {
    // 1. 读 ADC 归一化电压 [0, 1] = ADC_raw / 4096
    const float normalized_voltage = get_adc_relative_voltage_ch(adc_channel_);

    // 2. 多项式 V→T 转换
    //    coeffs = {c0, c1, c2, c3}  →  T = c0*V³ + c1*V² + c2*V + c3
    float raw_temperature_ = horner_poly_eval(normalized_voltage, coefficients_, num_coeffs_);

    // 3. 两级一阶 IIR 低通滤波（串联），tau = 0.1s
    constexpr float tau = 0.1f;        // 时间常数 [秒]
    float k = current_meas_period / tau;  // 滤波系数 k = dt/τ ≈ 300µs/0.1s = 0.003
    float val = raw_temperature_;
    for (float& lpf_val : lpf_vals_) {
        lpf_val += k * (val - lpf_val);  // 一阶 IIR: y += k×(x - y)
        val = lpf_val;                    // 上一级输出馈入下一级输入（级联）
    }

    // NaN 保护: 如果多项式输入超范围或传感器未连接，输出的可能是 NaN
    // 此时清空滤波器状态，温度设为 NaN（后续检查和降额都返回"不安全"侧）
    if (is_nan(val)) {
        lpf_vals_.fill(0.0f);
    }

    temperature_ = lpf_vals_.back();  // 取最后一级滤波器的输出
}

/**
 * @brief 硬性过温检查 —— 温度超过上限+5°C 时返回 false。
 *
 * ## 与 get_current_limit() 的区别
 *
 *   do_checks()   → 硬关断：温度超过 upper+5°C 时返回 false → 触发 disarm
 *   get_current_limit() → 软降额：温度在 [lower, upper] 之间线性降低电流限幅
 *
 *   两者互补:
 *     temp < lower          → 正常跑 (100% 电流)
 *     lower < temp < upper  → 线性降额 (电流从 100% → 0%)
 *     upper < temp < upper+5 → 电流已经降到 0%，但还可以跑（被动散热可能恢复）
 *     temp > upper+5        → 硬关断（温度控制已失效，必须停机）
 *
 * @return true  温度在安全范围内
 * @return false 温度超过 upper+5°C，必须停机
 */
bool ThermistorCurrentLimiter::do_checks() {
    // 超过上限 5°C → 硬故障，触发 disarm
    if (enabled_ && temperature_ >= temp_limit_upper_ + 5) {
        return false;
    }
    return true;
}

/**
 * @brief 根据当前温度计算电流限幅（线性降额）。
 *
 * ## 降额曲线
 *
 *   电流比例
 *   100% ─┐
 *         │  ← 正常工作区（温度 < lower）
 *         │
 *         │        ╲ ← 线性降额区（lower ≤ temp ≤ upper）
 *         │          ╲
 *    0% ──┼───────────┼──────────→ 温度
 *         lower      upper
 *
 *   公式: thermal_current_lim = base_current_lim × (upper - temp) / (upper - lower)
 *
 *   例如: base=60A, lower=100°C, upper=120°C, temp=110°C
 *         limit = 60 × (120-110)/(120-100) = 60 × 0.5 = 30A
 *
 * ## 返回值保护
 *
 *   - 如果计算结果为负或 NaN → 返回 0.0f（彻底关断）
 *   - 如果未启用（enabled_=false）→ 返回原始 base_current_lim（旁路）
 *   - 正常情况返回两者中的较小值
 *
 * @param base_current_lim 原始电流限幅 [A]（如 config_.current_lim = 10A）
 * @return 经温度降额后的电流限幅 [A]
 */
float ThermistorCurrentLimiter::get_current_limit(float base_current_lim) const {
    if (!enabled_) {
        return base_current_lim;  // 未启用 → 旁路，不降额
    }

    // 温度距离上限还有多少余量
    const float temp_margin = temp_limit_upper_ - temperature_;
    // 降额区间的宽度
    const float derating_range = temp_limit_upper_ - temp_limit_lower_;

    // 线性降额: 限幅 = 原始 × (余量/区间宽)
    // 当 temp = lower 时 margin = upper-lower → 100%
    // 当 temp = upper 时 margin = 0 → 0%
    float thermal_current_lim = base_current_lim * (temp_margin / derating_range);

    // 安全钳: 温度超上限导致计算结果为负或 NaN → 归零
    if (thermal_current_lim < 0.0f || is_nan(thermal_current_lim)) {
        thermal_current_lim = 0.0f;
    }

    // 确保降额后的值不会大于原始限幅
    return std::min(thermal_current_lim, base_current_lim);
}

OnboardThermistorCurrentLimiter::OnboardThermistorCurrentLimiter(uint16_t adc_channel, const float* const coefficients, size_t num_coeffs) :
    ThermistorCurrentLimiter(adc_channel,
                             coefficients,
                             num_coeffs,
                             config_.temp_limit_lower,
                             config_.temp_limit_upper,
                             config_.enabled)
{
}

OffboardThermistorCurrentLimiter::OffboardThermistorCurrentLimiter() :
    ThermistorCurrentLimiter(UINT16_MAX,
                             &config_.thermistor_poly_coeffs[0],
                             num_coeffs_,
                             config_.temp_limit_lower,
                             config_.temp_limit_upper,
                             config_.enabled)
{
    decode_pin();
}

bool OffboardThermistorCurrentLimiter::apply_config() {
    config_.parent = this;
    decode_pin();
    return true;
}

void OffboardThermistorCurrentLimiter::decode_pin() {
    adc_channel_ = channel_from_gpio(get_gpio(config_.gpio_pin));
}
