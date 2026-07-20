# 当前错误码参考

本文档只记录当前源码中存在实际置位或返回路径的错误。错误码按模块保存为位掩码，同一模块可以同时存在多个错误。

## 1. 读取与清除

公共定义：[`odrive_types.hpp`](../Odriver/MotorControl/odrive_types.hpp:22)。

```text
ODrive.error_
  └─ Axis.error_
       ├─ Motor.error
       ├─ Encoder.error
       ├─ Controller.error
       └─ SensorlessEstimator.error
```

- `ODrive::any_error()` 汇总所有模块错误：[`application.cpp:497`](../Odriver/Platform/application.cpp:497)。
- `ODrive::clear_errors()` 清除运行时错误：[`application.cpp:518`](../Odriver/Platform/application.cpp:518)。
- 电机严重错误通过 `Motor::disarm_with_error()` 关闭电机并置位轴级 `ERROR_MOTOR_FAILED`：[`motor.cpp:489`](../Odriver/MotorControl/motor.cpp:489)。
- 系统级错误通过 `ODrive::disarm_with_error()` 关闭所有电机和制动电阻：[`application.cpp:583`](../Odriver/Platform/application.cpp:583)。
- 控制器 `ERROR_INVALID_ESTIMATE` 在控制器更新成功后清除：[`controller.cpp:484`](../Odriver/MotorControl/controller.cpp:484)。
- CANopen 错误对象 `0x2141` 的同步位置：[`canopen.cpp:161`](../Odriver/Platform/CANopen/canopen.cpp:161)。

## 2. 系统级错误

定义：[`odrive_types.hpp:158`](../Odriver/MotorControl/odrive_types.hpp:158)。

| 错误码 | 值 | 触发原因和位置 |
|---|---:|---|
| `ERROR_DC_BUS_UNDER_VOLTAGE` | `0x00000002` | 母线低于欠压阈值；[`application.cpp:572`](../Odriver/Platform/application.cpp:572) |
| `ERROR_DC_BUS_OVER_VOLTAGE` | `0x00000004` | 母线高于过压阈值；[`application.cpp:574`](../Odriver/Platform/application.cpp:574) |
| `ERROR_DC_BUS_OVER_REGEN_CURRENT` | `0x00000008` | 回馈电流超过负向限制；[`stm32g431.cpp:222`](../Odriver/Platform/stm32g431.cpp:222) |
| `ERROR_DC_BUS_OVER_CURRENT` | `0x00000010` | 母线正向电流超限；[`stm32g431.cpp:220`](../Odriver/Platform/stm32g431.cpp:220) |
| `ERROR_INVALID_BRAKE_RESISTANCE` | `0x00000080` | 制动电阻配置小于等于 0；[`stm32g431.cpp:209`](../Odriver/Platform/stm32g431.cpp:209) |

## 3. 轴级错误

定义：[`odrive_types.hpp:22`](../Odriver/MotorControl/odrive_types.hpp:22)。组件失败会同时置位对应的轴级汇总错误。

| 错误码 | 值 | 触发原因和位置 |
|---|---:|---|
| `ERROR_INVALID_STATE` | `0x00000001` | GPIO 订阅失败或状态机进入非法状态；[`axis.cpp:133`](../Odriver/MotorControl/axis.cpp:133)、[`axis.cpp:709`](../Odriver/MotorControl/axis.cpp:709) |
| `ERROR_MOTOR_FAILED` | `0x00000040` | 电机模块通过 `Motor::disarm_with_error()` 上报失败；[`motor.cpp:491`](../Odriver/MotorControl/motor.cpp:491) |
| `ERROR_SENSORLESS_ESTIMATOR_FAILED` | `0x00000080` | 无感估算器增益不稳定或缺少电流测量；[`sensorless_estimator.cpp:34`](../Odriver/MotorControl/sensorless_estimator.cpp:34)、[`sensorless_estimator.cpp:49`](../Odriver/MotorControl/sensorless_estimator.cpp:49) |
| `ERROR_ENCODER_FAILED` | `0x00000100` | 编码器模块设置错误；[`encoder.cpp:58`](../Odriver/MotorControl/encoder.cpp:58) |
| `ERROR_CONTROLLER_FAILED` | `0x00000200` | 控制器更新返回失败；[`application.cpp:668`](../Odriver/Platform/application.cpp:668) |
| `ERROR_WATCHDOG_TIMER_EXPIRED` | `0x00000800` | 看门狗未及时喂狗；[`axis.cpp:217`](../Odriver/MotorControl/axis.cpp:217) |
| `ERROR_MIN_ENDSTOP_PRESSED` | `0x00001000` | 非回零状态下触发下限位；[`axis.cpp:193`](../Odriver/MotorControl/axis.cpp:193) |
| `ERROR_MAX_ENDSTOP_PRESSED` | `0x00002000` | 非回零状态下触发上限位；[`axis.cpp:196`](../Odriver/MotorControl/axis.cpp:196) |
| `ERROR_HOMING_WITHOUT_ENDSTOP` | `0x00020000` | 回零时未启用下限位；[`axis.cpp:388`](../Odriver/MotorControl/axis.cpp:388) |
| `ERROR_UNKNOWN_POSITION` | `0x00080000` | 回零后无法获得有效位置；[`axis.cpp:424`](../Odriver/MotorControl/axis.cpp:424) |

## 4. 电机与控制链错误

定义：[`odrive_types.hpp:55`](../Odriver/MotorControl/odrive_types.hpp:55)。下表合并了电机测量、硬件保护、控制时序和 FOC 数据不可用等相近故障。

| 错误码 | 值 | 触发原因和位置 |
|---|---:|---|
| `ERROR_PHASE_RESISTANCE_OUT_OF_RANGE` | `0x00000001` | 相电阻测量为 NaN 或越界；[`motor.cpp:69`](../Odriver/MotorControl/motor.cpp:69)、[`motor.cpp:556`](../Odriver/MotorControl/motor.cpp:556) |
| `ERROR_PHASE_INDUCTANCE_OUT_OF_RANGE` | `0x00000002` | 相电感不在 `2 uH` 到 `4000 uH`；[`motor.cpp:599`](../Odriver/MotorControl/motor.cpp:599) |
| `ERROR_DRV_FAULT` | `0x00000008` | 栅极驱动器未就绪或 TIM1 Break 触发；[`motor.cpp:442`](../Odriver/MotorControl/motor.cpp:442)、[`stm32g431.cpp:945`](../Odriver/Platform/stm32g431.cpp:945) |
| `ERROR_CONTROL_DEADLINE_MISSED` | `0x00000010` | 控制循环未在规定时间内完成；[`stm32g431.cpp:889`](../Odriver/Platform/stm32g431.cpp:889) |
| `ERROR_MODULATION_MAGNITUDE` | `0x00000080` | SVPWM 调制矢量超出范围；[`foc.cpp:39`](../Odriver/MotorControl/foc.cpp:39) |
| `ERROR_CURRENT_SENSE_SATURATION` | `0x00000400` | ADC 电流采样接近硬件极限；[`motor.cpp:478`](../Odriver/MotorControl/motor.cpp:478) |
| `ERROR_CURRENT_LIMIT_VIOLATION` | `0x00001000` | 相电流超过有效限制；[`motor.cpp:784`](../Odriver/MotorControl/motor.cpp:784) |
| `ERROR_MODULATION_IS_NAN` | `0x00010000` | 调制量为 NaN；[`foc.cpp:34`](../Odriver/MotorControl/foc.cpp:34) |
| `ERROR_MOTOR_THERMISTOR_OVER_TEMP` | `0x00020000` | 电机热敏电阻检测过温；[`motor.cpp:420`](../Odriver/MotorControl/motor.cpp:420) |
| `ERROR_FET_THERMISTOR_OVER_TEMP` | `0x00040000` | FET 热敏电阻检测过温；[`motor.cpp:424`](../Odriver/MotorControl/motor.cpp:424) |
| `ERROR_TIMER_UPDATE_MISSED` | `0x00080000` | TIM1 更新事件未按预期交替；[`stm32g431.cpp:806`](../Odriver/Platform/stm32g431.cpp:806) |
| `ERROR_CONTROLLER_FAILED` | `0x00200000` | 没有有效控制律，或控制律返回失败；[`motor.cpp:837`](../Odriver/MotorControl/motor.cpp:837)、[`motor.cpp:859`](../Odriver/MotorControl/motor.cpp:859) |
| `ERROR_I_BUS_OUT_OF_RANGE` | `0x00400000` | 母线电流超出硬限制；[`motor.cpp:875`](../Odriver/MotorControl/motor.cpp:875) |
| `ERROR_BRAKE_RESISTOR_DISARMED` | `0x00800000` | 制动电阻未使能时运行电机；[`motor.cpp:309`](../Odriver/MotorControl/motor.cpp:309)、[`motor.cpp:329`](../Odriver/MotorControl/motor.cpp:329) |
| `ERROR_SYSTEM_LEVEL` | `0x01000000` | 系统级故障导致电机停机；[`application.cpp:586`](../Odriver/Platform/application.cpp:586) |
| `ERROR_BAD_TIMING` | `0x02000000` | ADC 启动/读取或控制数据时序异常；[`foc.cpp:78`](../Odriver/MotorControl/foc.cpp:78)、[`stm32g431.cpp:749`](../Odriver/Platform/stm32g431.cpp:749) |
| `ERROR_UNKNOWN_PHASE_ESTIMATE` | `0x04000000` | 相位估计不存在；[`foc.cpp:88`](../Odriver/MotorControl/foc.cpp:88) |
| `ERROR_UNKNOWN_PHASE_VEL` | `0x08000000` | 电角速度估计不存在；[`motor.cpp:823`](../Odriver/MotorControl/motor.cpp:823) |
| `ERROR_UNKNOWN_TORQUE` | `0x10000000` | 扭矩设定值不可用；[`motor.cpp:792`](../Odriver/MotorControl/motor.cpp:792) |
| `ERROR_UNKNOWN_CURRENT_COMMAND` | `0x20000000` | 电流设定值不存在；[`foc.cpp:131`](../Odriver/MotorControl/foc.cpp:131) |
| `ERROR_UNKNOWN_CURRENT_MEASUREMENT` | `0x40000000` | 电流测量不存在；[`foc.cpp:129`](../Odriver/MotorControl/foc.cpp:129)、[`motor.cpp:904`](../Odriver/MotorControl/motor.cpp:904) |
| `ERROR_UNKNOWN_VBUS_VOLTAGE` | `0x80000000` | 母线电压不存在；[`foc.cpp:90`](../Odriver/MotorControl/foc.cpp:90) |
| `ERROR_UNKNOWN_VOLTAGE_COMMAND` | `0x100000000` | 电压指令不存在；[`foc.cpp:86`](../Odriver/MotorControl/foc.cpp:86) |
| `ERROR_UNKNOWN_GAINS` | `0x200000000` | PI 参数未配置；[`foc.cpp:127`](../Odriver/MotorControl/foc.cpp:127) |
| `ERROR_CONTROLLER_INITIALIZING` | `0x400000000` | 控制器尚未获得有效采样；[`foc.cpp:74`](../Odriver/MotorControl/foc.cpp:74) |
| `ERROR_UNBALANCED_PHASES` | `0x800000000` | 三相电流不平衡；[`motor.cpp:566`](../Odriver/MotorControl/motor.cpp:566) |

`ERROR_CONTROLLER_INITIALIZING` 在 PWM 尚未真正使能时会被容忍；其他控制律错误会进入电机停机路径：[`motor.cpp:854`](../Odriver/MotorControl/motor.cpp:854)。

## 5. 编码器与无感估算

编码器定义：[`odrive_types.hpp:123`](../Odriver/MotorControl/odrive_types.hpp:123)。

| 错误码 | 值 | 触发原因和位置 |
|---|---:|---|
| `ERROR_UNSTABLE_GAIN` | `0x01` | 编码器 PLL 增益不满足离散稳定条件；[`encoder.cpp:111`](../Odriver/MotorControl/encoder.cpp:111) |
| `ERROR_CPR_POLEPAIRS_MISMATCH` | `0x02` | CPR 与电机极对数不匹配；[`encoder.cpp:409`](../Odriver/MotorControl/encoder.cpp:409) |
| `ERROR_NO_RESPONSE` | `0x04` | 电机转动时编码器无有效响应；[`encoder.cpp:399`](../Odriver/MotorControl/encoder.cpp:399) |
| `ERROR_UNSUPPORTED_ENCODER_MODE` | `0x08` | 编码器模式不支持；[`encoder.cpp:497`](../Odriver/MotorControl/encoder.cpp:497)、[`encoder.cpp:739`](../Odriver/MotorControl/encoder.cpp:739) |
| `ERROR_ILLEGAL_HALL_STATE` | `0x10` | Hall 状态非法或转换异常；[`encoder.cpp:221`](../Odriver/MotorControl/encoder.cpp:221)、[`encoder.cpp:681`](../Odriver/MotorControl/encoder.cpp:681) |
| `ERROR_INDEX_NOT_FOUND_YET` | `0x20` | 未找到编码器 Index；[`encoder.cpp:98`](../Odriver/MotorControl/encoder.cpp:98)、[`encoder.cpp:315`](../Odriver/MotorControl/encoder.cpp:315) |
| `ERROR_ABS_SPI_COM_FAIL` | `0x80` | 绝对值 SPI 丢包率超过 5%；[`encoder.cpp:709`](../Odriver/MotorControl/encoder.cpp:709) |
| `ERROR_HALL_NOT_CALIBRATED_YET` | `0x200` | Hall 极性尚未校准；[`encoder.cpp:320`](../Odriver/MotorControl/encoder.cpp:320)、[`axis.cpp:627`](../Odriver/MotorControl/axis.cpp:627) |

无感估算器定义：[`odrive_types.hpp:150`](../Odriver/MotorControl/odrive_types.hpp:150)。

| 错误码 | 值 | 触发原因和位置 |
|---|---:|---|
| `ERROR_UNSTABLE_GAIN` | `0x01` | PLL 离散化增益不稳定；[`sensorless_estimator.cpp:33`](../Odriver/MotorControl/sensorless_estimator.cpp:33) |
| `ERROR_UNKNOWN_CURRENT_MEASUREMENT` | `0x02` | 没有有效电流测量；[`sensorless_estimator.cpp:48`](../Odriver/MotorControl/sensorless_estimator.cpp:48) |

无感估算器错误会同时置位轴级 `ERROR_SENSORLESS_ESTIMATOR_FAILED`。启动阶段等待电流测量完成后会清除该模块的初始电流测量错误：[`application.cpp:728`](../Odriver/Platform/application.cpp:728)。

## 6. CANopen 和底层失败值

`0x2141` 当前输出：

| 字段 | 来源 |
|---|---|
| `systemError` | `ODrive.error_` |
| `axisError` | `Axis.error_` |
| `motorErrorLow` / `motorErrorHigh` | `Motor.error_` 低/高 32 位 |
| `encoderError` | `Encoder.error_` |
| `controllerError` | `Controller.error_` |
| `CANopenError` | `odrv_canopen_last_error` |

CANopen 初始化错误编码在 [`canopen.cpp:317`](../Odriver/Platform/CANopen/canopen.cpp:317)：`1` 表示内存分配失败，`0x1000 | err` 表示 CAN 初始化失败，`0x20000000`、`0x20800000` 和 `0x21000000` 分别表示 CANopen 栈、Bridge 和 PDO 初始化失败；运行时复位命令使用 `0x30000000 | reset`。

以下是独立的底层返回值，不属于统一 ODrive 错误位：

- HAL 初始化失败进入 [`Error_Handler()`](../Core/Src/main.c:165)，当前实现关闭中断后死循环。
- Flash 擦写失败返回 `HAL_FLASH_GetError()` 或 `-1`：[`stm32_nvm.c:153`](../Odriver/Drivers/STM32/stm32_nvm.c:153)。
- SPI DMA 忙或启动失败返回 `false`：[`stm32_spi_arbiter.cpp:56`](../Odriver/Drivers/STM32/stm32_spi_arbiter.cpp:56)。
- DRV8301 读状态寄存器失败返回 `false` 或 `0xffffffff`：[`drv8301.cpp:129`](../Odriver/Drivers/DRV8301/drv8301.cpp:129)。

## 7. 说明

公共定义中仍存在部分 ODrive 兼容保留码，但当前源码未找到实际置位路径，因此不列入本交付清单。需要新增故障时，应同时补充：定义、首次置位位置、停机/恢复策略、对外诊断字段和验证用例。
