# ODrive G4 Bring-up Change Log - 2026-06-29

本文记录 2026-06-29 这轮 ODrive STM32G4 移植调试中已经落到代码里的改动、改动原因、验证结果和后续注意事项。目标是保留 ODrive 主体控制流程，只把硬件相关配置和 bring-up 参数集中到 G4 适配层。

## 总体结论

今天已经验证通过的链路：

- 电压开环可以平滑转动。
- 低侧电流采样时序已对齐，J-Scope 能看到三相电流波形。
- 电流闭环 + 开环电角度可以转动。
- 电机参数识别稳定，得到 `R ~= 0.756 ohm`，`L ~= 0.00038 H`。
- Hall 极性和相位校准可以完成。
- Hall + 电流环闭环可运行。
- 速度环通过降低增益后可以运行。

当前仍需谨慎处理：

- Hall 分辨率很低，速度/位置环必须使用较软参数。
- `RCR` 不能随意设成奇数，否则 center-aligned PWM 的采样边沿会错。
- `RCR=0` 时控制频率约 10 kHz，当前移植版 ODrive 偶发 `ERROR_CONTROL_DEADLINE_MISSED`；bring-up 默认先使用 `RCR=2`，控制频率约 3.33 kHz。

## 配置集中化

新增/扩展文件：

- `Odriver/Port/Configuration/odrive_g4_config.h`

目的：

- 把 G4 板级 bring-up 参数集中管理，避免散落在 ODrive 主逻辑里。
- 临时测试参数都通过宏开关隔离，后续正式版本可以统一关闭或收紧。

关键宏：

```c
#define ODRIVE_G4_BRINGUP_MODE 1
#define ODRIVE_G4_CURRENT_LSB_TO_AMP            (0.02197f)
#define ODRIVE_G4_MOTOR_PHASE_RESISTANCE_OHM   (0.756f)
#define ODRIVE_G4_MOTOR_PHASE_INDUCTANCE_H     (0.00038f)
#define ODRIVE_G4_MOTOR_POLE_PAIRS             (2)
#define ODRIVE_G4_TIM_1_8_PERIOD_CLOCKS         8000UL
```

原因：

- `CURRENT_LSB_TO_AMP` 来自原 App 工程的硬件电流采样比例。
- `phase_resistance / phase_inductance / pole_pairs` 是当前电机的实测/已知参数，用于 bring-up 预校准。
- `TIM_1_8_PERIOD_CLOCKS = 8000` 对应 160 MHz 定时器时钟下 center-aligned PWM 载波约 10 kHz。

## TIM1/PWM 硬件时序统一

修改文件：

- `Odriver/Port/Configuration/odrive_g4_config.h`
- `Odriver/Port/Board/board.h`
- `Core/Src/tim.c`

已做修改：

```c
#define ODRIVE_G4_TIM_1_8_PERIOD_CLOCKS 8000UL
```

`board.h` 中：

```c
#define TIM_1_8_PERIOD_CLOCKS ODRIVE_G4_TIM_1_8_PERIOD_CLOCKS
```

`tim.c` 中：

```c
htim1.Init.Period = ODRIVE_G4_TIM_1_8_PERIOD_CLOCKS - 1U;
sConfigOC.Pulse = ODRIVE_G4_TIM_1_8_PERIOD_CLOCKS - 2U;
htim1.Init.RepetitionCounter = ODRIVE_G4_TIM_1_8_RCR;
```

原因：

- 原来 `tim.c` 中 `7999 / 7998` 是硬编码，软件侧 `board.h` 又写死 `8000`。现在虽然数值一致，但以后改 PWM 频率很容易漏改。
- 统一后，TIM1 ARR、CH4 触发点、软件中的 `current_meas_period` 和控制周期计算都来自同一套宏。

验证：

- 编译通过。
- 当前配置下 PWM 载波仍约 10 kHz。

## RCR 约束和控制频率

修改文件：

- `Odriver/Port/Configuration/odrive_g4_config.h`

当前 bring-up 配置：

```c
#define ODRIVE_G4_TIM_1_8_RCR 2UL
```

增加编译期检查：

```c
#if ((ODRIVE_G4_TIM_1_8_RCR % 2UL) != 0UL)
#error "ODRIVE_G4_TIM_1_8_RCR must be even so TIM1 update events keep alternating overflow/underflow sampling edges."
#endif
```

原因：

- TIM1 使用 center-aligned 模式。
- 低侧电流采样依赖 update 事件在上溢/下溢边沿之间交替。
- 只有 `RCR` 为偶数时，`RCR + 1` 为奇数，实际 update 边沿才会交替。
- `RCR=1` 虽然能得到约 5 kHz 控制频率，但会让 update 总落在同一类边沿，破坏采样时序。

频率关系：

```text
TIM clock = 160 MHz
ARR clocks = 8000
PWM carrier = 160 MHz / (2 * 8000) = 10 kHz

RCR=0 -> control/sample ~= 10 kHz, edge alternates, OK
RCR=1 -> control/sample ~= 5 kHz, edge does not alternate, not OK
RCR=2 -> control/sample ~= 3.33 kHz, edge alternates, OK
RCR=4 -> control/sample ~= 2 kHz, edge alternates, OK
```

验证/现象：

- `RCR=0` 时闭环可以运行，但长时间运行可能偶发 `ERROR_CONTROL_DEADLINE_MISSED`。
- `RCR=2` 先作为 bring-up 稳定配置，给 ODrive C++ 控制链路留出更多执行裕量。

## 低侧采样窗口方向

修改文件：

- `Odriver/Port/Configuration/odrive_g4_config.h`
- `Odriver/Port/Board/board.cpp`

当前配置：

```c
#define ODRIVE_G4_REAL_CURRENT_ON_COUNTING_DOWN 1
```

原因：

- 当前硬件使用低侧采样，只有下管导通窗口内采样才正确。
- 本板 TIM1 CH1/CH2/CH3 保持 `PWM1`，这和 ODrive v3 使用 `PWM2` 的有效采样半周期相反。
- 实测 J-Scope 中 `sample0` 更像真实三相电流，`sample1` 更像偏置/近零，因此真实电流采样选择 `counting_down` 半周期。

验证：

- 电压开环时三相采样出现正确马鞍/相电流波形。
- 反向采样会导致电流异常、闭环报错或抖动。

## Hall 编码器配置

修改文件：

- `Odriver/Port/Configuration/odrive_g4_config.h`
- `Odriver/Port/Application/product_main.cpp`

当前宏：

```c
#define ODRIVE_G4_USE_HALL_ENCODER              1
#define ODRIVE_G4_HALL_ENCODER_CPR              (6 * ODRIVE_G4_MOTOR_POLE_PAIRS)
#define ODRIVE_G4_HALL_CALIB_RANGE              (0.05f)
#define ODRIVE_G4_HALL_CALIBRATION_CURRENT_A    (0.5f)
#define ODRIVE_G4_HALL_CALIBRATION_VEL_RAD_S    (20.0f)
#define ODRIVE_G4_HALL_CALIBRATION_ACCEL_RAD_S2 (40.0f)
```

`config_clear_all()` 中写入：

```c++
encoders[i].config_.mode = Encoder::MODE_HALL;
encoders[i].config_.cpr = ODRIVE_G4_HALL_ENCODER_CPR;
encoders[i].config_.calib_range = ODRIVE_G4_HALL_CALIB_RANGE;
encoders[i].config_.use_index = false;
encoders[i].config_.pre_calibrated = false;
encoders[i].config_.hall_polarity_calibrated = false;
encoders[i].config_.direction = 0;
```

原因：

- ODrive 代码中的 `encoder.config_.cpr` 是机械一圈计数，不是电角一圈计数。
- Hall 每个电周期 6 个状态，当前电机 2 对极，因此机械一圈 Hall CPR 应为 `6 * 2 = 12`。
- 如果写成 6，会导致电角度换算和 offset calibration 期望值错误。

`calib_range = 0.05f` 的原因：

- `AXIS_STATE_ENCODER_OFFSET_CALIBRATION` 中实际得到 `calib_scan_response_ = 47`。
- 理论值约为 48。
- 默认 `calib_range = 0.02` 只允许 2% 误差，`1/48 = 2.08%` 刚好超限。
- Hall 低分辨率下一格量化误差正常，因此 bring-up 阶段放宽到 5%。

验证：

- Hall polarity calibration 后 `hall_polarity_calibrated = 1`。
- `hall_edge_phcnt` 约为 `0, 1.025, 1.941, 2.995, 4.040, 4.948`，分布合理。
- Offset calibration 使用 `calib_range = 0.05` 后应能通过。

## Hall 闭环控制器 bring-up 参数

修改文件：

- `Odriver/Port/Configuration/odrive_g4_config.h`
- `Odriver/Port/Application/product_main.cpp`

当前宏：

```c
#define ODRIVE_G4_HALL_BRINGUP_POS_GAIN         (1.0f)
#define ODRIVE_G4_HALL_BRINGUP_VEL_GAIN         (0.02f)
#define ODRIVE_G4_HALL_BRINGUP_VEL_INTEGRATOR_GAIN (0.05f)
#define ODRIVE_G4_HALL_BRINGUP_VEL_LIMIT_TURNS_PER_SEC (5.0f)
#define ODRIVE_G4_HALL_BRINGUP_DISABLE_OVERSPEED_ERROR 1
```

`config_clear_all()` 中写入：

```c++
axes[i].controller_.config_.pos_gain = ODRIVE_G4_HALL_BRINGUP_POS_GAIN;
axes[i].controller_.config_.vel_gain = ODRIVE_G4_HALL_BRINGUP_VEL_GAIN;
axes[i].controller_.config_.vel_integrator_gain = ODRIVE_G4_HALL_BRINGUP_VEL_INTEGRATOR_GAIN;
axes[i].controller_.config_.vel_limit = ODRIVE_G4_HALL_BRINGUP_VEL_LIMIT_TURNS_PER_SEC;
axes[i].controller_.config_.enable_overspeed_error =
    !ODRIVE_G4_HALL_BRINGUP_DISABLE_OVERSPEED_ERROR;
axes[i].controller_.config_.enable_torque_mode_vel_limit = false;
```

原因：

- Hall 速度估计分辨率低，默认 ODrive 速度环参数过硬，容易触发 overspeed 或速度环抖动。
- 初期调试时临时关闭 overspeed error，避免 Hall 速度估计瞬时跳变导致无法继续 bring-up。
- torque/current 模式下关闭 `enable_torque_mode_vel_limit`，避免转矩模式被粗糙速度估计限住。

实测结果：

- 速度环原始参数会抖动或不动。
- 用户运行时把速度环增益降到约：

```c++
vel_gain = 0.001f;
vel_integrator_gain = 0.005f;
pos_gain = 1.0f;
vel_limit = 5.0f;
```

- 降低后速度控制可以正常运行。

注意：

- 当前代码中的宏仍是 `vel_gain = 0.02f`、`vel_integrator_gain = 0.05f`。
- 如果要把实测稳定参数固化，建议后续把宏同步为 `0.001f / 0.005f`。

## 电机参数预配置

修改文件：

- `Odriver/Port/Configuration/odrive_g4_config.h`
- `Odriver/Port/Application/product_main.cpp`

当前宏：

```c
#define ODRIVE_G4_MOTOR_PHASE_RESISTANCE_OHM   (0.756f)
#define ODRIVE_G4_MOTOR_PHASE_INDUCTANCE_H     (0.00038f)
#define ODRIVE_G4_MOTOR_POLE_PAIRS             (2)
#define ODRIVE_G4_CURRENT_CONTROL_BANDWIDTH_RAD_S (600.0f)
```

`config_clear_all()` 中写入：

```c++
motors[i].config_.pre_calibrated = true;
motors[i].config_.pole_pairs = ODRIVE_G4_MOTOR_POLE_PAIRS;
motors[i].config_.phase_resistance = ODRIVE_G4_MOTOR_PHASE_RESISTANCE_OHM;
motors[i].config_.phase_inductance = ODRIVE_G4_MOTOR_PHASE_INDUCTANCE_H;
motors[i].config_.calibration_current = ODRIVE_G4_OPEN_LOOP_CURRENT_A;
motors[i].config_.current_lim = 5.0f;
motors[i].config_.requested_current_range = 30.0f;
motors[i].config_.current_control_bandwidth = ODRIVE_G4_CURRENT_CONTROL_BANDWIDTH_RAD_S;
```

原因：

- 电机参数识别已经稳定，可以在 bring-up 阶段预配置，减少每次调试重复校准。
- 电流环带宽先设为较保守的 `600 rad/s`，降低采样频率变化、低侧采样噪声、Hall 低分辨率对闭环稳定性的压力。

验证：

- 电流闭环开环角度可以转动。
- 电流模式进入闭环后可以给转矩并转动。

## VBUS 和母线保护 bring-up 放宽

修改文件：

- `Odriver/Port/Configuration/odrive_g4_config.h`
- `Odriver/Port/Application/product_main.cpp`

当前宏：

```c
#define ODRIVE_G4_MIN_DC_VOLTAGE                (0.0f)
#define ODRIVE_G4_RELAX_BUS_LIMITS_FOR_BRINGUP  1
#define ODRIVE_G4_FORCE_DEBUG_VBUS              0
```

`apply_g4_bringup_overrides()` 中：

```c++
odrv.config_.dc_bus_undervoltage_trip_level = 0.0f;
odrv.config_.dc_bus_overvoltage_trip_level = 100.0f;
odrv.config_.dc_max_positive_current = 1000.0f;
odrv.config_.dc_max_negative_current = -1000.0f;
odrv.config_.max_regen_current = 1000.0f;
```

原因：

- 初期测试时可能未接母线，或者只想观察 PWM/采样/控制变量。
- 放宽母线限制避免无关 undervoltage/regen 限制阻塞调试。

注意：

- 这是 bring-up 临时配置，正式运行必须恢复合理母线欠压、过压和回灌电流限制。

## Lock-in/open-loop 测试配置

修改文件：

- `Odriver/Port/Configuration/odrive_g4_config.h`
- `Odriver/Port/Application/product_main.cpp`

当前宏：

```c
#define ODRIVE_G4_TEST_OPEN_LOOP_CURRENT_CONTROL 0
#define ODRIVE_G4_OPEN_LOOP_CURRENT_A           (0.5f)
#define ODRIVE_G4_OPEN_LOOP_VOLTAGE_V           (0.8f)
#define ODRIVE_G4_OPEN_LOOP_VEL_RAD_S           (20.0f)
#define ODRIVE_G4_OPEN_LOOP_ACCEL_RAD_S2        (40.0f)
#define ODRIVE_G4_USE_BRINGUP_LOCKIN_CONFIG     1
#define ODRIVE_G4_ALLOW_LOCKIN_WITHOUT_ENCODER  1
#define ODRIVE_G4_LOCKIN_VOLTAGE_MODE           (!ODRIVE_G4_TEST_OPEN_LOOP_CURRENT_CONTROL)
```

原因：

- bring-up 阶段需要先绕过 encoder，确认 PWM、电流采样、电流环和开环旋转逻辑。
- 支持两种测试：
  - 电压开环：确认 PWM 极性、三相输出、母线和驱动硬件。
  - 电流闭环 + 开环角度：确认电流采样、电流 PI、SVPWM。

验证：

- 电压开环平滑、无明显异响。
- 电流闭环可以转，但电流过小时转不起来，增加电流后可转。

## 调试变量和 J-Scope

修改文件：

- `Odriver/Port/Configuration/odrive_g4_config.h`
- `Odriver/Port/Board/board.h`
- `Odriver/Port/Board/board.cpp`
- `Odriver/MotorControl/motor.cpp`

当前宏：

```c
#define ODRIVE_G4_ENABLE_JSCOPE_DEBUG ODRIVE_G4_BRINGUP_MODE
```

目的：

- 导出独立全局变量给 J-Scope，避免展开复杂 C++ 对象失败或干扰观察。
- 用于比较 `sample0/sample1`、校准后电流、DC offset、三相电流和电流和。

调试结论：

- `sample0` 更像真实三相电流。
- `sample1` 接近零/偏置。
- 因此真实电流选取第一组采样，且 `ODRIVE_G4_USE_SECOND_ADC_SAMPLE_FOR_CURRENT = 0`。

注意：

- J-Scope 和调试器 Watch 会占用 SWD 带宽，并可能影响实时性。
- 测控制频率极限时，应尽量减少展开对象和高频采样变量。

## 已遇到的错误和根因

### ERROR_UNKNOWN_PHASE_ESTIMATE

现象：

- 一进闭环就报 `ERROR_UNKNOWN_PHASE_ESTIMATE`。

根因：

- FOC 已经 arm，但 `encoder.phase_ / phase_vel_` 没有有效输出。
- 只做 Hall polarity/phase calibration 不等于 encoder ready。
- 闭环前还需要 offset calibration 或确保 encoder `is_ready_ = true`。

处理：

- 跑 `AXIS_STATE_ENCODER_OFFSET_CALIBRATION`。
- 确认：

```c++
encoders[0].is_ready_ == true
encoders[0].config_.direction != 0
```

### ERROR_CPR_POLEPAIRS_MISMATCH

现象：

- Offset calibration 中报 `ERROR_CPR_POLEPAIRS_MISMATCH`。

根因：

- Hall 低分辨率下实测 `calib_scan_response_ = 47`，理论约 48。
- 默认 2% 容差太紧。

处理：

- 修正 Hall CPR 为机械一圈 `6 * pole_pairs`。
- 将 Hall bring-up `calib_range` 放宽到 5%。

### ERROR_CONTROL_DEADLINE_MISSED

现象：

- 闭环可以运行，但长时间后偶发 `ERROR_CONTROL_DEADLINE_MISSED`。

根因：

- `RCR=0` 时控制频率约 10 kHz，当前移植版 ODrive 控制链路在 Debug/J-Scope 环境下裕量不足。
- 软件中断控制环还要执行 encoder/controller/motor/current controller/pwm update，偶发一拍超时就会触发保护。

处理：

- bring-up 阶段改用 `RCR=2`，控制频率约 3.33 kHz。
- 保留编译期检查，禁止用奇数 RCR。

后续优化方向：

- 裁剪未用模块。
- 减少控制环中的调试写变量。
- 避免在控制环中处理不必要轴。
- 检查编译优化等级。
- 如果需要 5 kHz，不能简单设 `RCR=1`，需要重新设计触发/采样调度。

## 当前推荐测试顺序

1. 清错误。
2. 确认电机和 Hall 配置：

```c++
motors[0].is_calibrated_ == 1
encoders[0].config_.mode == Encoder::MODE_HALL
encoders[0].config_.cpr == 12
encoders[0].config_.hall_polarity_calibrated == 1
encoders[0].config_.direction != 0
```

3. 跑 offset calibration：

```c++
axes[0].requested_state_ = Axis::AXIS_STATE_ENCODER_OFFSET_CALIBRATION;
```

4. 确认：

```c++
encoders[0].is_ready_ == 1
```

5. 先测电流/转矩模式：

```c++
axes[0].controller_.config_.control_mode = Controller::CONTROL_MODE_TORQUE_CONTROL;
axes[0].controller_.config_.input_mode = Controller::INPUT_MODE_PASSTHROUGH;
axes[0].controller_.input_torque_ = 0.02f;
axes[0].requested_state_ = Axis::AXIS_STATE_CLOSED_LOOP_CONTROL;
```

6. 再测速度模式，使用较低增益：

```c++
axes[0].controller_.config_.control_mode = Controller::CONTROL_MODE_VELOCITY_CONTROL;
axes[0].controller_.config_.input_mode = Controller::INPUT_MODE_PASSTHROUGH;
axes[0].controller_.config_.vel_gain = 0.001f;
axes[0].controller_.config_.vel_integrator_gain = 0.005f;
axes[0].controller_.input_vel_ = 0.3f;
```

7. 最后测位置模式：

```c++
axes[0].controller_.config_.control_mode = Controller::CONTROL_MODE_POSITION_CONTROL;
axes[0].controller_.config_.input_mode = Controller::INPUT_MODE_PASSTHROUGH;
axes[0].controller_.config_.pos_gain = 0.5f;
axes[0].controller_.input_pos_ = encoders[0].pos_estimate_.any().value_or(0.0f);
axes[0].controller_.input_pos_updated();
```

然后小步改变：

```c++
axes[0].controller_.input_pos_ += 0.1f;
axes[0].controller_.input_pos_updated();
```

## 后续待办

- 将实测稳定速度环参数固化到 `ODRIVE_G4_HALL_BRINGUP_VEL_GAIN` 和 `ODRIVE_G4_HALL_BRINGUP_VEL_INTEGRATOR_GAIN`。
- 如果要恢复 10 kHz 控制频率，需要先做控制环耗时拆分和裁剪。
- 重新评估正式版的母线电压、电流限制、overspeed、torque mode velocity limit 等保护参数。
- 当前 Hall 位置控制只能作为低分辨率控制使用；若需要低速平滑位置控制，后续应接入更高分辨率编码器。
