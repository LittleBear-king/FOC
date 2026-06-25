# FOC Parameter Identification Guide

本文说明如何在当前 `STM32G4_FOC_template` 中实现相电阻、相电感和永磁磁链识别，并总结 ODrive 与 VESC/bldc 的对应算法。目标不是把 ODrive/VESC 原样搬进来，而是把它们验证过的测量思想落到当前工程的 `foc_motor_t`、ADC 注入快环、SVPWM 和 `foc_identification` 框架中。

## 1. 先给结论

建议实现顺序：

1. 先做电流零漂和母线电压校准确认。
2. 实现相电阻识别，低压 DC 注入，转子锁定，拟合 `V = Rs * I + Voffset`。
3. 实现相电感识别，正负短脉冲注入，按 `L = V / (di/dt)` 拟合。
4. 在有 Hall 或开环强拖可稳定旋转后，再做磁链识别，按反电动势方程估算 `psi_f`。
5. 识别完成后重算电流环 PI：`Kp = bandwidth * L`，`Ki = bandwidth * Rs`。
6. 保存到 NVM，并在下次上电加载。

输出电压校准是否必要：

- 对第一次能跑起来：不是必须。
- 对准确识别 Rs/L/磁链、低速无感、HFI、死区较大或小电阻大电流电机：有必要。
- 当前工程至少应该先做“软件电压偏置拟合”，也就是相电阻/电感识别里保存 `VoltageOffsetV`。后续再做真正的死区/母线/逆变器电压模型校准。

## 2. 当前工程已有基础

当前工程已经有参数识别的数值模块：

- `App/FOC/Calibration/Inc/foc_identification.h`
- `App/FOC/Calibration/Src/foc_identification.c`
- `foc_motor_t.PhaseResistance`
- `foc_motor_t.PhaseInductance`
- `foc_motor_t.Identification`

已有的电阻识别接口：

```c
void foc_phase_resistance_measurement_step(
    foc_phase_resistance_measurement_t *measurement,
    foc_identification_t *id,
    const foc_phase_resistance_step_input_t *input,
    foc_phase_resistance_step_output_t *output);
```

它已经实现了多点电压扫描，并用线性拟合求：

```text
V = Rs * I + Voffset
```

这比单点 `Rs = V / I` 更好，因为可以把死区、电压偏置、低占空比非线性的一部分吸收到 `Voffset`。

已有的电感识别接口：

```c
void foc_phase_inductance_measurement_step(
    foc_phase_inductance_measurement_t *measurement,
    foc_identification_t *id,
    const foc_phase_inductance_step_input_t *input,
    foc_phase_inductance_step_output_t *output);
```

它已经实现了正负电压脉冲、丢弃首拍、按电流斜率拟合：

```text
V = L * (di/dt) + Voffset
```

目前缺的是：把这些 `step()` 接到 `foc_motor_on_current_sample()` 的状态机里，并给上层提供开始/停止/读取结果的 API。

## 3. 总体状态机设计

建议在 `foc_motor_control_state_t` 中新增专用状态，而不是把识别塞进正常 `CURRENT_CONTROL`：

```c
FOC_MOTOR_CONTROL_STATE_IDENT_RESISTANCE,
FOC_MOTOR_CONTROL_STATE_IDENT_LD,
FOC_MOTOR_CONTROL_STATE_IDENT_LQ,
FOC_MOTOR_CONTROL_STATE_IDENT_FLUX,
```

或者新增一个单独的 `foc_identification_mode_t`，在 `foc_motor_on_current_sample()` 中优先处理。

推荐流程：

```text
IDLE
  -> CURRENT_OFFSET_CALIBRATION
  -> IDENT_RESISTANCE
  -> IDENT_LD
  -> IDENT_LQ
  -> IDENT_FLUX
  -> DONE
```

硬性安全条件：

- 只有 `run_request == false` 时允许开始识别。
- 识别期间禁止普通转矩/速度/位置命令。
- 任意 ADC 饱和、过流、母线欠压/过压、Break、NaN 都立即停 PWM 并进入 fault。
- 识别电流限制必须比正常运行电流低，初期建议 `0.2 A ~ 1.0 A`。
- 识别电压限制必须低，初期建议 `0.2 V ~ 2.0 V`，并受 `Vbus * max_modulation / sqrt(3)` 限制。

## 4. 相电阻识别

### 4.1 物理模型

转子静止且电流稳定时：

```text
Vd = Rs * Id
Vq = Rs * Iq
```

如果固定电角度并只施加 d 轴电压：

```text
Vd = Rs * Id + Voffset
```

`Voffset` 包含死区、电压死区、PWM 非线性、电流采样偏置残留、低占空比驱动误差等。

### 4.2 推荐实现

在快环中，完成 ADC 转换、Clarke/Park 之后，如果当前处于 `IDENT_RESISTANCE`：

1. 使用固定电角度，例如 `PhaseResistance.AngleRad = 0`。
2. 不跑普通 PI。
3. 调用 `foc_phase_resistance_measurement_step()`。
4. 如果 `output.voltage_override == true`，直接使用：

```c
Frame->ControlElectricalAngle.valid = true;
Frame->ControlElectricalAngle.electrical_angle_rad = output.electrical_angle_rad;
Frame->VoltageDQOutV.d = output.vd_ref_v;
Frame->VoltageDQOutV.q = output.vq_ref_v;
```

5. 逆 Park 到 `VoltageABOutV`。
6. SVPWM 输出。
7. `measurement.Done` 后，把 `id->result.phase_resistance_ohm` 写入 `pMotor->MotorParams.phase_resistance_ohm`。
8. 重算 PI。

### 4.3 当前工程的多点拟合

当前 `foc_phase_resistance_measurement_step()` 已经支持这些参数：

```c
pMotor->PhaseResistance.Enable = true;
pMotor->PhaseResistance.AngleRad = 0.0f;
pMotor->PhaseResistance.VoltageStartV = 0.1f;
pMotor->PhaseResistance.VoltageV = 0.8f;
pMotor->PhaseResistance.RampTimeS = 0.05f;
pMotor->PhaseResistance.SampleTimeS = 0.2f;
pMotor->PhaseResistance.MaxCurrentA = 1.0f;
pMotor->PhaseResistance.MinCurrentA = 0.05f;
pMotor->PhaseResistance.SweepPointCount = 5U;
```

拟合公式：

```text
Rs =
  (N * sum(I*V) - sum(I) * sum(V)) /
  (N * sum(I^2) - sum(I)^2)

Voffset =
  (sum(V) - Rs * sum(I)) / N
```

保留 `VoltageOffsetV` 很有价值，它就是最初级的输出电压校准结果。

### 4.4 ODrive 的电阻算法

参考：

- `D:\foc\FOC\FOC\ODrive-master\Firmware\MotorControl\motor.cpp`
- `ResistanceMeasurementControlLaw`
- `Motor::measure_phase_resistance()`

ODrive 的思路：

1. 在 alpha-beta 坐标系施加 `V_alpha`。
2. 使用一个简单积分器调节测试电压，让 `I_alpha` 跟踪目标电流：

```text
test_voltage += kI * Ts * (target_current - actual_current)
```

3. 如果 `abs(test_voltage) > resistance_calib_max_voltage`，认为电阻测量失败。
4. 测量结束后：

```text
phase_resistance = test_voltage / target_current
```

5. 同时低通 `I_beta`，如果 `abs(I_beta) / test_current > 0.2`，认为三相不平衡或接线异常。

优点：

- 自动找到能达到目标电流的电压。
- 对不同电阻电机适应性好。
- 能检测 `I_beta` 异常。

缺点：

- 单点估算，不能显式分离 `Voffset`。
- 对电压输出非线性、死区和低电流误差不如多点拟合稳。

对当前工程的建议：

- 保留当前多点拟合实现。
- 可以借鉴 ODrive 的 `I_beta` 平衡检查：电阻识别时 `abs(iq_meas_a) / abs(id_meas_a)` 不应超过 `0.2`。
- 若多点扫描太慢，可增加 ODrive 式“目标电流闭环注入”作为快速模式。

### 4.5 VESC/bldc 的电阻算法

参考：

- `D:\foc\FOC\FOC\bldc-master\bldc-master\motor\mcpwm_foc.c`
- `mcpwm_foc_measure_resistance()`

VESC/bldc 的思路：

1. 锁定电角度 `phase_override = true`。
2. 使用电流控制模式，缓慢把 `Iq_set` ramp 到目标电流。
3. 等待电流上升和转子锁定。
4. 累积平均总电流和总电压：

```text
current_avg = avg_current_tot / sample_num
voltage_avg = avg_voltage_tot / sample_num
resistance = voltage_avg / current_avg
```

5. 可选择测完是否停机。批量测量 R/L 时可以不停机，减少重复锁定时间。

优点：

- 简单，和现有电流环复用程度高。
- 电流目标明确，对电机热功耗可控。

缺点：

- 依赖电流环已经有一组可用的 PI 参数。
- 对新电机第一次识别时，PI 参数可能还不准。

对当前工程的建议：

- 初次识别用电压扫描，不依赖 PI。
- 已有旧参数时，可以用 VESC 式电流闭环测温升后的在线 Rs。

## 5. 相电感识别

### 5.1 物理模型

短时间内忽略反电动势，转子近似静止：

```text
V = Rs * I + L * di/dt
```

如果脉冲足够短、电流不大，`Rs * I` 可先忽略：

```text
L ~= V / (di/dt) = V * dt / dI
```

更好的做法是多点拟合：

```text
V = L * slope + Voffset
slope = di/dt
```

### 5.2 推荐实现

在 `IDENT_LD` 中：

- 固定电角度。
- 沿 d 轴注入正负电压脉冲。
- 测量 `Id` 的相邻采样差分。
- 识别 `Ld`。

在 `IDENT_LQ` 中：

- 同样固定电角度。
- 沿 q 轴注入正负电压脉冲。
- 测量 `Iq` 的相邻采样差分。
- 识别 `Lq`。

当前 `foc_phase_inductance_measurement_step()` 已经用 `measurement->DAxis` 区分 d/q 轴：

```c
pMotor->PhaseInductance.DAxis = true;  // Ld
pMotor->PhaseInductance.DAxis = false; // Lq
```

初始参数建议：

```c
pMotor->PhaseInductance.Enable = true;
pMotor->PhaseInductance.AngleRad = 0.0f;
pMotor->PhaseInductance.VoltageStartV = 0.2f;
pMotor->PhaseInductance.VoltageV = 0.8f;
pMotor->PhaseInductance.MaxCurrentA = 1.0f;
pMotor->PhaseInductance.MinCurrentDeltaA = 0.01f;
pMotor->PhaseInductance.SweepPointCount = 5U;
pMotor->PhaseInductance.SamplesPerPoint = 128U;
pMotor->PhaseInductance.DiscardSamples = 1U;
```

### 5.3 ODrive 的电感算法

参考：

- `D:\foc\FOC\FOC\ODrive-master\Firmware\MotorControl\motor.cpp`
- `InductanceMeasurementControlLaw`
- `Motor::measure_phase_inductance()`

ODrive 的思路：

1. 在 alpha-beta 坐标下快速翻转测试电压：

```text
test_voltage = -test_voltage
```

2. 每次电流采样时，累加与电压符号解调后的电流变化：

```text
sign = test_voltage >= 0 ? +1 : -1
deltaI += -sign * (Ialpha - last_Ialpha)
```

3. 测量一段时间后：

```text
dt = last_input_timestamp - start_timestamp
L = abs(test_voltage) / (deltaI / dt)
```

4. ODrive 对结果做范围检查，典型限制：

```text
2 uH <= L <= 4000 uH
```

优点：

- 很快。
- 不需要转动电机。
- 对初次识别友好。

缺点：

- 假设采样和 PWM 输出有固定相位关系。
- 默认只有一个等效 `phase_inductance`，没有分 Ld/Lq。
- 对死区、延迟、电阻较高且电感较低的电机会偏差。

对当前工程的建议：

- 当前 `foc_phase_inductance_measurement_step()` 和 ODrive 本质一致，但更进一步做了多点拟合和 d/q 分轴。
- 保留 `DiscardSamples`，不要用翻转后的第一拍做斜率，避开 PWM 更新/ADC 采样相位误差。

### 5.4 VESC/bldc 的电感算法

参考：

- `D:\foc\FOC\FOC\bldc-master\bldc-master\motor\mcpwm_foc.c`
- `mcpwm_foc_measure_inductance()`
- `mcpwm_foc_measure_inductance_current()`

VESC/bldc 新版使用 HFI 方式测电感：

1. 临时切换到 HFI 模式。
2. 施加高频电压，电压由 duty 和母线电压换算：

```text
V_hfi = duty * Vbus * (2/3) * sqrt(3)/2
```

3. 读取 HFI buffer，对电流响应做 FFT。
4. `bin0` 表示平均 `1/L`，`bin2` 表示二次谐波幅值，也就是凸极性。
5. 计算：

```text
offset = bin0
amplitude = 2 * norm(bin2)
Ld = 1 / (offset + amplitude)
Lq = 1 / (offset - amplitude)
Lavg = (Ld + Lq) / 2
LdLqDiff = Lq - Ld
```

6. 结果乘以经验缩放系数：

```text
ind_scale_factor = 0.9
```

这个 0.9 的理由是：观测器使用时，低估电感通常比高估更稳定；硬件延迟、死区和较高电阻可能让测得电感偏大。

`mcpwm_foc_measure_inductance_current()` 会先从小 duty 开始试探，直到达到目标测量电流，再用这个 duty 做正式测量。

优点：

- 能识别 Ld/Lq 差异。
- 适合凸极电机和 HFI。
- 可以用于电感随电流饱和变化的曲线测量。

缺点：

- 实现复杂，需要 HFI buffer、同步采样、FFT 或等效解调。
- 对当前工程第一阶段来说成本较高。

对当前工程的建议：

- 第一阶段用现有短脉冲 d/q 分轴测 `Ld/Lq`。
- HFI 已经有基础模块，后续可以增加“VESC 式 HFI 电感测量模式”，用于验证短脉冲结果和提取凸极性。

## 6. 磁链识别

### 6.1 物理模型

PMSM dq 电压方程：

```text
Vd = Rs * Id + Ld * dId/dt - we * Lq * Iq
Vq = Rs * Iq + Lq * dIq/dt + we * (Ld * Id + psi_f)
```

稳态、`Id ~= 0`、`dIq/dt ~= 0` 时：

```text
psi_f ~= (Vq - Rs * Iq) / we
```

如果不是严格 `Id=0`，更完整的估算：

```text
psi_f ~= (Vq - Rs * Iq - Lq * dIq/dt) / we - Ld * Id
```

VESC/bldc 还用幅值近似：

```text
psi_f ~= (|Vdq| - Rs * |Idq|) / |we| - L * |Idq|
```

当前工程已有简化函数：

```c
void foc_identification_accumulate_flux(
    foc_identification_t *id,
    float electrical_speed_rad_s,
    float vq_v,
    float iq_a);
```

它使用：

```text
psi_f = (Vq - Rs * Iq) / we
```

### 6.2 推荐实现条件

磁链识别不要在静止时做。需要满足：

- Rs 已识别。
- Ld/Lq 已识别。
- 有稳定角度来源：Hall、编码器、或开环强拖。
- 电角速度足够高，建议 `abs(we) > 100 rad/s` 后再采样。
- 速度变化不大，`dIq/dt` 尽量小。
- 电压没有饱和，`Duty` 没碰到 `min_duty/max_duty`。

### 6.3 推荐流程

1. 先转子对齐。
2. 用开环 I/F 或 Hall 闭环把电机拉到一个低风险速度。
3. 设 `Id_ref = 0`，给一个小 `Iq_ref`。
4. 等待速度、电流、电压稳定。
5. 在 0.5 s ~ 2 s 内采样：

```text
we
Vq
Iq
Id
Vd
```

6. 每拍估算：

```text
psi_sample = (Vq - Rs * Iq) / we
```

7. 过滤掉异常样本：

- `abs(we)` 太低。
- `abs(Iq)` 太小。
- `Vq` 或 `Duty` 饱和。
- `psi_sample` 为 NaN/Inf。
- `psi_sample` 偏离中位数过大。

8. 对有效样本平均或中位数滤波。

### 6.4 ODrive 的磁链来源

ODrive 旧版通常不自动测磁链，而是要求用户根据电机 KV 设置 `pm_flux_linkage`。文档中常见公式：

```text
pm_flux_linkage = 5.51328895422 / (pole_pairs * KV_rpm_per_volt)
```

这个值来自反电动势常数和 RMS/峰值、线电压/相电压、机械 rpm/电角速度之间的换算。实际不同厂商 KV 定义可能有差异，所以它适合作为初值，不应当视为精密实测值。

ODrive 的 sensorless estimator 使用 `phase_resistance`、`phase_inductance` 和 `pm_flux_linkage`：

```text
y = -Rs * Ialpha_beta + Valpha_beta
flux_state += y * Ts
eta = flux_state - L * Ialpha_beta
```

然后用 `|eta|` 应接近 `pm_flux_linkage` 的约束做非线性观测器修正，再接 PLL。

这说明磁链值对无感观测器非常关键：太大或太小都会影响锁定速度、相位误差和低速稳定性。

### 6.5 VESC/bldc 的磁链算法

VESC/bldc 有两种典型方法。

第一种是 BLDC/sensorless spin-up 后测平均电压、电流、转速：

```text
avg_voltage = input_voltage * duty
avg_current = total_current
avg_rpm = rpm
avg_voltage -= avg_current * res * 2
lambda = avg_voltage / (sqrt(3) * RPM2RADPS(avg_rpm))
```

这个方法比较粗糙，但能快速估算。

第二种是 open-loop FOC 测量：

1. 使用已知 Rs/L 设置电流环 PI：

```text
bw = 1 / (tc * 1e-6)
kp = L * bw
ki = R * bw
```

2. 临时切到 FOC sensorless/open-loop 配置。
3. 先用开环电流锁定转子。
4. 按 `erpm_per_sec` 逐步升速，直到 duty 达到目标值。
5. 稳定后平均 `Vd/Vq/Id/Iq`。
6. 计算：

```text
rad_s = RPM2RADPS(rpm_now)
v_mag = sqrt(Vq^2 + Vd^2)
i_mag = sqrt(Iq^2 + Id^2)
lambda = (v_mag - Rs * i_mag) / rad_s - i_mag * L
```

7. 还会在断开驱动后利用自由转动期间的 `Vq / speed` 再估一次 undriven lambda。

对当前工程的建议：

- 第一阶段使用简化 `Vq` 法，前提是 Hall 或开环角度足够稳定。
- 后续增加 VESC 式幅值法作为交叉验证。
- 如果有编码器，优先用编码器真值角度做磁链识别，结果更可靠。

## 7. 输出电压校准是否要做

### 7.1 哪些误差会影响识别

FOC 里软件说“输出 0.5 V”，逆变器实际加到电机上的等效基波电压不一定是 0.5 V。误差来自：

- 死区时间。
- MOSFET/驱动传播延迟。
- 上下桥压降。
- Bootstrap/栅极驱动欠压。
- 最小脉宽限制。
- SVPWM `min_duty/max_duty` 裁剪。
- 母线电压测量误差。
- PWM 更新和 ADC 采样相位误差。

这些误差对不同识别项的影响：

| 项目 | 对电压误差敏感度 | 说明 |
|---|---:|---|
| Rs | 高 | 低压 DC 注入时，死区电压可能与电阻压降同量级 |
| Ld/Lq | 中到高 | 短脉冲幅值误差直接进入 `L = V / slope` |
| psi_f | 高 | 高速时相对好些，低速时电压误差会被 `1/we` 放大 |
| 电流环 PI | 中 | R/L 错了，PI 带宽和阻尼就偏 |
| 无感观测器 | 高 | Rs/L/psi_f 都进入模型 |

### 7.2 建议分级做

一级：必须做

- 电流零漂校准。
- 母线电压比例校准。
- 电流比例校准。

二级：强烈建议做

- 在 Rs/L 识别中拟合 `VoltageOffsetV`。
- 识别时避开太低电压点。
- 识别后检查正反电压脉冲的对称性。

三级：后续优化

- 死区补偿电压 `FOC_CFG_DEADTIME_COMP_VOLTAGE_V` 实测整定。
- 建立 `V_actual = gain * V_cmd + offset * sign(I)` 模型。
- 对不同母线电压、不同电流方向做表格补偿。

当前工程已经有 `FOC_CFG_DEADTIME_COMP_VOLTAGE_V`，但默认是 0。第一次上板不要急着打开。先把采样方向、电机相序、Hall offset、保护链路确认后，再打开死区补偿。

### 7.3 最小可行输出电压校准方法

不需要额外硬件的做法：

1. 固定电角度。
2. 对 d 轴做多点正向电压扫描。
3. 对 d 轴做多点反向电压扫描。
4. 分别拟合：

```text
Vcmd_pos = Rs * Ipos + Voffset_pos
Vcmd_neg = Rs * Ineg + Voffset_neg
```

5. 估计死区/偏置：

```text
Vdead ~= 0.5 * (abs(Voffset_pos) + abs(Voffset_neg))
```

6. 用它更新死区补偿，但限制上限，例如：

```text
0 <= Vdead <= 0.03 * Vbus
```

如果能接示波器/差分探头，更可靠的方法是直接测线电压基波或 PWM 占空比有效脉宽，但软件拟合已经足够作为第一版。

## 8. 如何接入当前代码

### 8.1 新增 API

建议在 `foc_motor.h` 增加：

```c
bool foc_motor_start_identification(foc_motor_t *motor,
                                    foc_identification_state_t first_state);

const foc_identification_result_t *
foc_motor_get_identification_result(const foc_motor_t *motor);
```

或者更简单：

```c
void foc_motor_enable_resistance_identification(foc_motor_t *motor);
void foc_motor_enable_ld_identification(foc_motor_t *motor);
void foc_motor_enable_lq_identification(foc_motor_t *motor);
void foc_motor_enable_flux_identification(foc_motor_t *motor);
```

### 8.2 在快环中接入电压覆盖

在 `foc_motor_on_current_sample()` 中，算完 `CurrentDQMeasA` 之后、普通 PI 之前，增加识别分支：

```c
if (pMotor->PhaseResistance.Enable) {
    foc_phase_resistance_step_input_t in;
    foc_phase_resistance_step_output_t out;

    in.sample_period_s = pMotor->current_ctrl.sample_period_s;
    in.voltage_limit_v = PiVoltageLimitV;
    in.id_meas_a = Frame->CurrentDQMeasA.d;
    in.iq_meas_a = Frame->CurrentDQMeasA.q;

    foc_phase_resistance_measurement_step(
        &pMotor->PhaseResistance,
        &pMotor->Identification,
        &in,
        &out);

    if (out.voltage_override) {
        Frame->ControlElectricalAngle.valid = true;
        Frame->ControlElectricalAngle.electrical_angle_rad = out.electrical_angle_rad;
        Frame->VoltageDQOutV.d = out.vd_ref_v;
        Frame->VoltageDQOutV.q = out.vq_ref_v;
        goto voltage_output;
    }
}
```

类似地接入 `PhaseInductance`。

实际代码里不要滥用 `goto` 也可以抽出公共函数：

```c
static void foc_motor_output_voltage_frame(...)
```

它负责：

```text
VoltageDQ -> inverse Park -> SVPWM -> pwm_write -> snapshot
```

### 8.3 识别完成后的参数应用

识别完成后不能只写 `Identification.result`。还要：

```c
pMotor->MotorParams.phase_resistance_ohm =
    pMotor->Identification.result.phase_resistance_ohm;
pMotor->MotorParams.ld_h =
    pMotor->Identification.result.ld_h;
pMotor->MotorParams.lq_h =
    pMotor->Identification.result.lq_h;
pMotor->MotorParams.pm_flux_linkage_wb =
    pMotor->Identification.result.flux_linkage_wb;
pMotor->MotorParams.torque_constant_nm_per_a =
    1.5f * pMotor->MotorParams.pole_pairs *
    pMotor->MotorParams.pm_flux_linkage_wb;
```

然后重建电流环和观测器参数：

```c
foc_current_controller_init(&pMotor->current_ctrl,
                            &pMotor->MotorParams,
                            &pMotor->limits,
                            sample_period_s);

pMotor->Observer.config.motor = pMotor->MotorParams;
foc_observer_reset(&pMotor->Observer);
```

最后保存 NVM。

### 8.4 FreeRTOS 放置建议

识别调度命令放 FreeRTOS task，识别 step 放 ADC 快环：

```text
UART/CAN/按键 task:
  接收 start_identification 命令
  设置识别 enable 标志

ADC injected ISR:
  每个 PWM 周期执行 measurement_step
  输出识别电压
  检查 fault/done

1 ms background task:
  发布状态
  如果 done，应用结果/保存/通知上位机
```

不要在 UART/CAN ISR 中直接开始识别，也不要在 1 ms task 中执行电压脉冲 step。电感识别必须和 PWM/ADC 同步。

## 9. 参数范围与验收

初始验收规则：

| 参数 | 建议范围 | 异常含义 |
|---|---:|---|
| Rs | `1 mOhm ~ 20 Ohm` | 线束断开、短路、电流比例错、电压比例错 |
| Ld/Lq | `1 uH ~ 20 mH` | 电压脉冲太小、采样相位错、电流方向错 |
| Lq/Ld | `0.5 ~ 3.0` | 凸极性异常或角度不准 |
| psi_f | `0.1 mWb ~ 500 mWb` | pole pairs/KV/速度单位/电压单位错 |
| `VoltageOffsetV` | 不应接近测试电压 | 死区太大或测试电压太小 |

识别完成后做三项检查：

1. 用新 R/L 重算 PI 后，给小电流阶跃，电流应快速收敛且不过冲严重。
2. Hall/编码器角度下低速转动，`Vq - Rs*Iq` 与速度基本成比例。
3. 若启用 flux observer，observer angle 与 Hall/encoder angle 的差值应稳定，不应随速度大幅漂移。

## 10. 实现优先级

第一阶段：

- 接入 `PhaseResistance` 到快环。
- 接入 `PhaseInductance` 到快环，先测等效 L，再分 Ld/Lq。
- 增加结果范围检查。
- 加入 `VoltageOffsetV` telemetry。

第二阶段：

- 实现磁链识别。
- 识别后自动更新 PI/observer。
- 保存到 NVM。

第三阶段：

- 双向电压偏置/死区补偿校准。
- VESC 式 HFI 电感识别。
- 在线温度 Rs 修正。
- 饱和电感曲线 `L(I)`。

## 11. 最容易踩的坑

- 电感识别不要在 1 ms task 做，必须跟 ADC/PWM 同步。
- 磁链识别不要低速做，低速时 `1/we` 会把电压误差放大。
- 电阻识别电压太小会被死区淹没，电压太大会过流发热。
- 识别期间不要让普通电流 PI 同时工作，否则你不知道输出电压来自谁。
- 识别结果写入 `MotorParams` 后必须重算 PI，否则新参数不会真正生效。
- `pm_flux_linkage` 单位是 Wb，也可理解成 `V / electrical_rad_per_sec`，不要和 line-line RMS 的 KV 直接混用。

