# Motor Control Accuracy Factors

本文档总结当前 STM32G4 ODrive 移植中，决定电机控制精度、平滑度和稳定性的主要因素。这里的“精度”不只指位置误差，还包括电流/力矩跟踪、速度稳定性、低速抖动、高速相位误差和 MIT 模式下的响应一致性。

## 1. 总体分层

电机控制精度由底向上分为几层：

```text
电流采样
  -> 电角度/编码器
    -> 电流环 FOC
      -> 力矩换算
        -> 速度/位置外环
          -> 输入模式/MIT/CAN
            -> 机械负载
```

越底层的问题，越会被上层放大。调试顺序应该从底层开始：

1. 先确认三相电流采样可信。
2. 再确认电角度/霍尔相位可信。
3. 再确认 `Iq_measured` 能跟住 `Iq_setpoint`。
4. 再调速度环和位置环。
5. 最后调 MIT 模式的 `kp/kd/tau_ff`。

## 2. 电流采样精度

FOC 的基础是三相电流采样。电流采样不准时，电流环和 Park/Clarke 变换都会失真。

主要影响因素：

```text
采样时刻是否在正确低侧导通窗口
ADC offset 是否稳定
三相电流比例是否一致
A/B/C 相映射是否对应真实相线
运放增益误差
shunt 电阻误差
ADC 参考电压误差
采样噪声
ADC 通道间采样延迟
```

当前 G4 板子是低侧采样，只有下管导通时采样才可信。当前已验证的配置是：

```c
#define ODRIVE_G4_REAL_CURRENT_ON_COUNTING_DOWN 1
#define ODRIVE_G4_USE_SECOND_ADC_SAMPLE_FOR_CURRENT 0
```

含义：

```text
sample0/counting down -> 真实电流
sample1/counting up   -> offset/零电流窗口
```

建议观察变量：

```cpp
odrv_dbg_current_ia
odrv_dbg_current_ib
odrv_dbg_current_ic
odrv_dbg_current_isum

odrv_dbg_sample0_ia
odrv_dbg_sample0_ib
odrv_dbg_sample0_ic
odrv_dbg_sample0_isum

odrv_dbg_sample1_ia
odrv_dbg_sample1_ib
odrv_dbg_sample1_ic
odrv_dbg_sample1_isum
```

判断标准：

```text
ia + ib + ic 应接近 0
offset 不应跟着电机相位呈正弦变化
sample0 应比 sample1 更像真实相电流
Iq_setpoint 为 0 时，Iq_measured 不应大幅跳动
```

如果 `current_isum` 明显不接近 0，优先查：

```text
某相 ADC 映射错
某相电流方向反
运放/电阻比例错
offset 校准污染
采样边沿错
```

## 3. 电角度精度

FOC 需要电角度将静止坐标系电流变换到 d/q 坐标系。如果电角度错了，q 轴力矩会混入 d 轴，表现为震动、噪声、发热和力矩不顺。

主要影响因素：

```text
编码器分辨率
霍尔状态顺序
hall_edge_phcnt 表
phase_offset
phase_offset_float
direction
pole_pairs
机械角到电角度换算
```

当前使用 Hall 编码器：

```c
#define ODRIVE_G4_MOTOR_POLE_PAIRS 2
#define ODRIVE_G4_HALL_ENCODER_CPR (6 * ODRIVE_G4_MOTOR_POLE_PAIRS)
```

也就是：

```text
6 个 Hall 状态 / 电周期
12 个 Hall 状态 / 机械圈
```

Hall 的位置分辨率很低，低速速度估计天然会阶梯化。它可以用于基础速度/位置控制，但不能期待高分辨率编码器级别的细腻度。

建议观察变量：

```cpp
encoders[0].phase_
encoders[0].phase_vel_
encoders[0].pos_estimate_
encoders[0].vel_estimate_
encoders[0].config_.direction
encoders[0].config_.phase_offset
encoders[0].config_.phase_offset_float
encoders[0].config_.hall_edge_phcnt
```

如果出现：

```text
小电流也震
Iq 给正值时力矩方向不顺
Id_measured 明显偏大
Hall 跳变时电机顿一下
低速速度环抖动明显
```

优先怀疑：

```text
霍尔相位表不准
direction 错
phase_offset 错
pole_pairs/CPR 错
```

## 4. PWM 和控制频率

频率直接影响控制带宽、延迟、噪声和电流纹波。

当前 G4 配置：

```text
PWM 频率：10 kHz
控制/电流采样频率：3.333 kHz
控制周期：300 us
```

原版 ODrive v3 约为：

```text
PWM 频率：24 kHz
控制/电流采样频率：8 kHz
控制周期：125 us
```

当前频率更低，影响：

```text
电流环相位裕度更小
高电角速度下相位外推误差更明显
电流纹波更大
可闻噪声更明显
外环增益需要更保守
```

当前建议保持：

```c
#define ODRIVE_G4_TIM_1_8_PERIOD_CLOCKS 8000UL
#define ODRIVE_G4_TIM_1_8_RCR           2UL
```

原因：

```text
RCR = 2 当前稳定
RCR = 0 虽能到 10 kHz 控制，但之前出现过 deadline missed
RCR = 1 会破坏当前采样边沿交替逻辑
```

## 5. 电流环 PI 参数

电流环决定力矩能否准确跟踪。

ODrive 根据电机 R/L 和目标带宽计算 PI：

```cpp
Kp = current_control_bandwidth * phase_inductance
Ki = current_control_bandwidth * phase_resistance
```

当前参数：

```c
#define ODRIVE_G4_MOTOR_PHASE_RESISTANCE_OHM (0.756f)
#define ODRIVE_G4_MOTOR_PHASE_INDUCTANCE_H   (0.00038f)
#define ODRIVE_G4_CURRENT_CONTROL_BANDWIDTH_RAD_S (600.0f)
```

估算：

```text
Kp = 600 * 0.00038 = 0.228 V/A
Ki = 600 * 0.756   = 453.6 V/(A*s)
600 rad/s ~= 95.5 Hz
```

对当前 3.33 kHz 控制频率来说，`600 rad/s` 是比较保守的 bring-up 参数。

带宽影响：

```text
带宽太低：力矩响应慢，跟随软
带宽太高：震动、啸叫、过冲、噪声放大
```

建议观察：

```cpp
motors[0].Idq_setpoint_
motors[0].current_control_.Id_measured_
motors[0].current_control_.Iq_measured_
```

判断：

```text
Iq_measured 能跟住 Iq_setpoint，Id_measured 接近 0 -> 电流环基本正常
Iq_measured 跟不上，且 Id_measured 很大 -> 相位/采样/PI 都要查
Iq_setpoint 很小但 Iq_measured 很大 -> 下层问题，不是外环问题
```

## 6. 电机参数和力矩换算

影响力矩精度的关键参数：

```text
phase_resistance
phase_inductance
pole_pairs
torque_constant
current_lim
requested_current_range
current sensor gain
```

其中 `torque_constant` 决定：

```text
torque_setpoint -> Iq_setpoint
```

如果 `torque_constant` 不准，力矩控制的绝对值就不准。比如 MIT 模式给 `tau_ff = 0.1 Nm`，最终对应多少 `Iq_setpoint` 完全依赖这个换算。

建议观察：

```cpp
axes[0].controller_.torque_output_
motors[0].torque_setpoint_
motors[0].Idq_setpoint_
motors[0].config_.torque_constant
```

如果 `torque_output_ = 0`，但 `Iq_setpoint` 不是 0，需要查 motor 层是否还有别的输入或残留状态。

## 7. 母线电压测量

FOC 最后会把电压命令转成调制比：

```text
modulation = voltage_command / vbus
```

如果 `vbus_voltage` 不准：

```text
电压前馈不准
电流环补偿不准
高负载时误差更明显
欠压/过压判断不准
```

bring-up 阶段曾经使用过 fake vbus 或放宽母线限制，正式使用前应恢复真实母线测量。

建议观察：

```cpp
vbus_voltage
odrive_board_adc_debug.vbus_voltage_v
odrive_board_adc_debug.vbus_raw
```

## 8. 速度/位置估计精度

速度环和位置环依赖：

```cpp
encoders[0].pos_estimate_
encoders[0].vel_estimate_
```

影响因素：

```text
编码器分辨率
PLL bandwidth
控制采样频率
霍尔跳变量化
滤波参数
机械噪声
```

Hall 编码器低速时速度估计会呈阶梯状，因此速度环增益不能太高。

建议从保守参数开始：

```cpp
pos_gain 小
vel_gain 小
vel_integrator_gain 小
vel_limit 低
```

如果速度环抖：

```text
先降 vel_gain
再降 vel_integrator_gain
必要时限制 vel_limit
```

## 9. 外环增益

外环包括：

```cpp
controller.config_.pos_gain
controller.config_.vel_gain
controller.config_.vel_integrator_gain
controller.config_.vel_limit
```

影响：

```text
pos_gain 太高 -> 位置环抖动、超调
vel_gain 太高 -> 速度环啸叫、震动
vel_integrator_gain 太高 -> 低速来回拉扯、积分累积
vel_limit 太高 -> 失控时速度更危险
```

MIT 模式通常应搭配：

```cpp
control_mode = CONTROL_MODE_TORQUE_CONTROL
input_mode = INPUT_MODE_MIT
```

否则如果 `control_mode` 是 velocity/position，MIT 算出的 torque 之后还会叠加 ODrive 的速度环/位置环。

## 10. MIT 模式精度因素

MIT 模式常见公式：

```text
tau_cmd = kp * (p_des - p_meas)
        + kd * (v_des - v_meas)
        + tau_ff
```

当前建议内部单位保持 ODrive 原生单位：

```text
position: turns
velocity: turn/s
torque: Nm
kp: Nm/turn
kd: Nm/(turn/s)
```

如果外部 MIT 协议使用 rad/rad/s，需要在 CAN 解包时转换：

```cpp
input_pos_ = p_rad / (2.0f * M_PI);
input_vel_ = v_rad_s / (2.0f * M_PI);
input_kp_ = kp_nm_per_rad * (2.0f * M_PI);
input_kd_ = kd_nm_per_rad_s * (2.0f * M_PI);
input_torque_ = tau_nm;
```

MIT 模式还受这些因素影响：

```text
CAN 发送频率
命令延迟
丢包
上位机控制周期
kp/kd/tau 限幅
量纲转换
编码器分辨率
电流环带宽
```

如果所有 MIT 输入为 0 仍震动，应按顺序看：

```cpp
axes[0].controller_.torque_output_
motors[0].Idq_setpoint_
motors[0].current_control_.Id_measured_
motors[0].current_control_.Iq_measured_
```

判断：

```text
torque_output 非 0 -> controller/MIT 仍在输出
Iq_setpoint 非 0 -> motor 层仍有力矩/电流目标
Iq_setpoint 为 0 但 Iq_measured 抖 -> 电流采样/电角度/电流环问题
```

## 11. 机械系统因素

实际位置/速度控制还受机械系统限制：

```text
齿槽转矩
摩擦
负载惯量
减速器间隙
轴承阻力
安装偏心
电机不平衡
线缆和结构共振
```

即使电流环准确，机械共振也会导致某些增益下震动。MIT 的 `kp/kd` 特别容易激发机械共振，需要逐步提高。

## 12. 当前系统优先级

结合当前 bring-up 状态，后续应按这个优先级排查和提升精度：

1. 确认 `ia + ib + ic` 接近 0。
2. 确认 offset 不随电机相位变化。
3. 确认 `Iq_measured` 能跟住 `Iq_setpoint`。
4. 确认 `Id_measured` 在正常 torque 控制下接近 0。
5. 确认 Hall 相位表、direction、phase_offset 正确。
6. 确认 `torque_constant` 和 MIT 单位转换正确。
7. 再调速度环/位置环/MIT `kp/kd`。
8. 最后考虑提高控制频率或 PWM 频率。

## 13. 一句话总结

```text
电流采样决定力矩测量；
电角度决定力矩方向；
电流环决定力矩跟随；
编码器决定速度/位置精度；
频率和参数决定响应质量；
机械系统决定最终可实现的控制上限。
```
