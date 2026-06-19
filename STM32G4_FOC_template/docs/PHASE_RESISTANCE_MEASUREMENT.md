# Phase Resistance Measurement Notes

本文记录当前工程的相电阻测量方法，并对比 ODrive 与 VESC/BLDC 的做法。重点不是“哪个公式更漂亮”，而是解释为什么低电压测量时 `V/I` 会随注入电压变化，以及工程上应该怎样把电机真实相电阻和逆变器/采样链路误差分开。

## 1. 当前现象

当前实测数据类似：

| Vd 指令电压 | Id 实测电流 | 单点 V/I |
|---:|---:|---:|
| 0.50 V | 1.031 A | 0.485 ohm |
| 0.55 V | 1.263 A | 0.436 ohm |
| 0.60 V | 1.497 A | 0.401 ohm |
| 0.65 V | 1.742 A | 0.373 ohm |
| 0.70 V | 1.984 A | 0.353 ohm |

如果电机只是理想电阻，`V/I` 应该基本恒定。现在电压越高，单点电阻越小，说明测量值里混入了近似固定的电压偏置。用这些点做线性拟合：

```text
Vcmd = Voffset + Rs * I
```

可以得到近似：

```text
Rs      ~= 0.21 ohm
Voffset ~= 0.285 V
```

这说明真正影响电流环模型的相电阻更接近斜率 `dV/dI`，而不是某一个低电压点的 `V/I`。

## 2. 偏置到底是什么

这里的“偏置”要分三类，不要混在一起：

1. 电流 ADC 零点偏置  
   PWM 未输出、相电流为 0 时，ADC 原始值不等于中点。当前工程通过 `CurrentSense.offset_raw[]` 做校准。

2. 相电压采样偏置  
   如果硬件采相电压，电压 ADC 本身也有偏置。VESC 对相电压有 driven/undriven 两套 offset。

3. 逆变器输出等效电压偏差  
   死区、MOS 管压降、二极管导通、低占空比非线性、PWM 到实际相电压的误差，都会让“命令电压”不等于“真正加到电机电阻上的电压”。当前看到的 `V/I` 随电压变化，主要是这一类。

多点拟合主要解决第 3 类中的“近似固定项”。它不能完全消除随电流方向、占空比、温度变化的非线性误差。

## 3. 当前工程的测量方法

当前工程在 `foc_phase_resistance_measurement_step()` 中实现扫压测量：

- 固定 `PhaseResistance.AngleRad`。
- 直接输出 `Vd`，`Vq = 0`，绕过电流 PI。
- 从 `VoltageStartV` 扫到 `VoltageV`。
- 每个点先用 `RampTimeS` 爬升，再用 `SampleTimeS` 采样平均。
- 每个有效点记录 `(Iavg, Vavg)`。
- 最后拟合：

```text
V = Voffset + Rs * I

Rs =
    (N * sum(I * V) - sum(I) * sum(V)) /
    (N * sum(I * I) - sum(I) * sum(I))
```

运行时只在以下条件成立时信任结果：

```text
PhaseResistance.Done == 1
PhaseResistance.Fault == 0
PhaseResistance.FitPointCount >= 2
Identification.result.valid_mask 包含 FOC_ID_RESULT_RESISTANCE
```

Keil Watch 推荐观察：

```text
PhaseResistance.VoltageRefV
PhaseResistance.CurrentAvgA
PhaseResistance.PointIndex
PhaseResistance.FitPointCount
PhaseResistance.VoltageOffsetV
Identification.result.phase_resistance_ohm
```

推荐起始参数：

```text
PhaseResistance.AngleRad = 对齐后的电角度
PhaseResistance.VoltageStartV = 0.5
PhaseResistance.VoltageV = 0.7
PhaseResistance.SweepPointCount = 5
PhaseResistance.RampTimeS = 0.05 ~ 0.1
PhaseResistance.SampleTimeS = 0.1 ~ 0.2
PhaseResistance.MinCurrentA = 0.2
PhaseResistance.MaxCurrentA = 根据电机和电源限流设置
PhaseResistance.Enable = 1
```

## 4. ODrive 怎么测

ODrive 的相电阻测量入口是 `Motor::measure_phase_resistance()`。核心控制律是 `ResistanceMeasurementControlLaw`：

```text
test_voltage += kI * dt * (target_current - actual_current)
phase_resistance = test_voltage / target_current
```

也就是说，ODrive 不是扫多个电压点，而是用一个简单积分器调节 alpha-beta 电压，让 `Ialpha` 跟踪目标校准电流。等系统运行一段时间后，把维持该电流所需的电压除以目标电流，得到 `phase_resistance`。

ODrive 的关键工程点：

- 默认校准电流比较大，例如 `calibration_current = 10 A`。
- 有最大校准电压 `resistance_calib_max_voltage`，默认约 `2 V`，超出则报 `ERROR_PHASE_RESISTANCE_OUT_OF_RANGE`。
- 测完后检查 `Ibeta`，如果横向电流过大，认为相不平衡或接线异常。
- 得到的 `phase_resistance` 是一个标量，后续用于电流环前馈、PI 参数整定、观测器模型。

ODrive 没有专门拟合 `Voffset`。它主要依靠较大的测试电流让固定电压误差占比变小。换句话说，如果测试电流足够大，`Voffset / I` 变小，单点 `V/I` 也能接近真实 `Rs`。

## 5. VESC/BLDC 怎么测

VESC 的基础测量函数是 `mcpwm_foc_measure_resistance()`。流程大致是：

```text
m_phase_override = true
m_phase_now_override = 0
control_mode = CONTROL_MODE_CURRENT
慢慢把电流目标 ramp 到 current
等待电流上升并锁住转子
采样 avg_current_tot 和 avg_voltage_tot
resistance = voltage_avg / current_avg
```

它测的是 dq 电压和 dq 电流幅值：

```text
current_avg = average(norm(id, iq))
voltage_avg = average(norm(vd, vq))
R = voltage_avg / current_avg
```

VESC 还有更高级的 `mcpwm_foc_measure_res_ind()`：

- 先临时设置较温和的电流环 `kp/ki`。
- 从较小电流开始逐步增大测试电流。
- 找到一个足够大的电流点，避免低电流下固定偏置占比太大。
- 最后用更多样本测一次电阻。
- 再用测得的电阻去做电感测量。

VESC 的偏置处理更完整：

- 有三相电流 offset。
- 有三相电压 offset。
- 相电压 offset 区分 driven 和 undriven。
- 有死区补偿参数 `foc_dt_us`，根据相电流方向修正调制量。
- 有温度补偿：电阻按铜温度系数随电机温度变化。
- 有在线电阻估计器，用于运行中估计电阻漂移。

因此 VESC 的单点 `V/I` 并不是孤立存在的，它背后依赖完整的 offset、死区、温度和自适应电流选择工程链路。

## 6. 当前方法和 ODrive/VESC 的关系

当前多点拟合法在低电压、低电流调试阶段更有解释力：

- 它能直接暴露 `VoltageOffsetV`。
- 它能解释“电压越高，单点电阻越小”的现象。
- 它比单点 `V/I` 更不容易把固定电压误差算进 `Rs`。

但不能简单说它全面强于 ODrive/VESC：

- 当前拟合用的是命令电压 `VoltageRefV`，不是真实相电压。
- 如果逆变器误差不是固定偏置，而是随电流方向、占空比、温度变化，线性拟合仍会偏。
- 当前还缺少 VESC 那种系统化的电压 offset、死区补偿、温度补偿和在线电阻估计。

因此当前工程推荐策略是：

```text
用多点拟合作为 Rs 标定基础；
后续补充三角度一致性检查、死区补偿、温度补偿；
如果硬件支持相电压采样，再增加实际相电压 offset 标定。
```

## 7. 测出来的是哪一相电阻

当前测得的不是 A/B/C 某一相的单独电阻，而是 FOC 模型里的等效定子相电阻 `Rs`。

FOC 电流环和观测器使用的是：

```text
vd = Rs * id - omega * Lq * iq
vq = Rs * iq + omega * (Ld * id + psi)
```

这里的 `Rs` 是一个标量。ODrive 的 `phase_resistance` 和 VESC 的 `foc_motor_r` 也是一个标量，不是三相分别存储。

如果用万用表量电机任意两根相线的线线电阻：

```text
Rs ~= R_line_line / 2
```

例如拟合得到 `Rs ~= 0.21 ohm`，则线线电阻应大约是：

```text
R_line_line ~= 0.42 ohm
```

## 8. 是否需要精确到三相

正常 FOC 控制不需要三相分别建模。平衡三相电机默认：

```text
Ra ~= Rb ~= Rc
```

控制器只需要一个等效 `Rs`。如果三相电阻差异明显，通常应当视为硬件或接线问题，而不是在控制器里给三相各自补偿。

推荐做三角度诊断：

```text
AngleRad = 0
AngleRad = 2.094395
AngleRad = 4.188790
```

分别测三次 `Rs`。如果三次差异在 5% 以内，可以认为三相和采样链路比较一致。若差异达到 10% 或更大，应优先检查：

- 相线和接插件接触。
- 电流采样三路增益。
- ADC offset 是否重新校准。
- PWM 三相输出是否一致。
- 死区补偿是否偏。
- 电机绕组是否存在异常。

## 9. 后续改进建议

短期：

- 保留当前多点拟合。
- 增加三角度一致性测试。
- 将 `VoltageOffsetV` 作为调试量，不直接写入电机参数。
- 测量前确保转子对齐并锁住，测量中确认机械没有明显移动。

中期：

- 增加 `Rs` 温度补偿：

```text
Rs(T) = Rs(T0) * (1 + 0.00386 * (T - T0))
```

- 增加死区补偿参数，并验证低电压区 `V/I` 是否变平。
- 如果硬件有相电压采样，增加 VESC 类似的 driven/undriven voltage offset 校准。

长期：

- 增加运行时电阻估计，用于低速无感、磁链观测器和发热补偿。
- 把电阻、电感、磁链、Hall/Observer offset、温度基准一起纳入 NVM 参数。

## 10. 源码参考

ODrive:

- `../ODrive-master/Firmware/MotorControl/motor.cpp`
  - `ResistanceMeasurementControlLaw`
  - `Motor::measure_phase_resistance()`
  - `ERROR_UNBALANCED_PHASES` 检查
- `../ODrive-master/Firmware/MotorControl/motor.hpp`
  - `calibration_current`
  - `resistance_calib_max_voltage`
  - `phase_resistance`

VESC/BLDC:

- `../bldc-master/bldc-master/motor/mcpwm_foc.c`
  - `mcpwm_foc_measure_resistance()`
  - `mcpwm_foc_measure_res_ind()`
  - `mcpwm_foc_dc_cal()`
  - `update_valpha_vbeta()`
  - dead-time compensation around `foc_dt_us`
  - temperature compensation and online resistance observer
- `../bldc-master/bldc-master/conf_general.c`
  - automatic resistance/inductance detection flow

当前工程:

- `App/FOC/Calibration/Src/foc_identification.c`
  - `foc_phase_resistance_measurement_step()`
  - `foc_phase_resistance_finish_fit()`
- `App/FOC/Runtime/Src/foc_motor.c`
  - `PhaseResistanceActive` 测量模式接入快环
- `App/FOC/Calibration/Inc/foc_identification.h`
  - `foc_phase_resistance_measurement_t`
