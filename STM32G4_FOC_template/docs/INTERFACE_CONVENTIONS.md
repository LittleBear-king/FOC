# 当前模块接口约定

本文档描述当前 STM32G4 固件的接口边界。源码中的类、函数签名和数据结构是最终契约。

## 1. 模块职责

| 模块 | 负责内容 | 不应负责 |
|---|---|---|
| `Odriver/MotorControl` | Axis、Motor、Encoder、Controller、FOC、轨迹和估算 | CubeMX 句柄、CANopen 对象字典、Flash 地址 |
| `Odriver/Platform` | 产品对象、板级初始化、ADC/PWM 中断、保护和运行调度 | 复制一份控制算法 |
| `Odriver/Platform/CANopen` | CANopenNode 调度、FDCAN 适配、对象到控制状态的映射 | 直接实现电流环 |
| `Odriver/Platform/Storage` | Flash 擦除、写入、双槽提交和读取 | 修改 MotorControl 运行状态 |
| `Odriver/Drivers` | STM32 GPIO、SPI、NVM 和芯片驱动 | 决定产品级控制模式 |
| `Core/Src` | CubeMX/HAL 外设初始化和中断底层支持 | 维护 ODrive 领域状态 |

## 2. 数据流

```text
ADC / Encoder / CANopen / GPIO
              |
              v
Platform  -> MotorControl objects -> Platform PWM / diagnostic state
              |
              v
        error_ bitmasks
```

- 外部硬件数据在平台边界完成单位、范围和有效性检查。
- 进入可信的 MotorControl 内部后，不重复进行相同的边界检查。
- 控制器、编码器和估算器通过对象成员和 `std::optional` 表达数据是否可用。
- 错误使用各模块定义的位掩码；错误码和置位位置见 [`ERROR_CODE_REFERENCE_CN.md`](ERROR_CODE_REFERENCE_CN.md)。

## 3. 实时约定

- TIM1 update 和 `ControlLoop_IRQHandler()` 属于硬实时链路。
- 快速中断不得执行阻塞 I/O、Flash 操作、动态内存分配或普通日志输出。
- CANopen、NVM 和后台诊断只能修改控制命令/配置或读取状态，不能替代快速控制环。
- 进入 PWM 输出前必须确认母线、电流测量、编码器估计和硬件 Break 状态有效。

## 4. 错误处理约定

- 能恢复的外部失败由边界函数返回 `false` 或明确的错误码。
- 影响功率级安全的错误必须关闭 PWM，并通过模块 `error_` 保留诊断信息。
- `Motor::disarm_with_error()` 用于电机级故障；`ODrive::disarm_with_error()` 用于系统级故障。
- 不使用默认值、空对象或静默成功隐藏硬件/通信失败。
- 错误只在最有上下文的边界记录或导出一次，CANopen `0x2141` 是当前主要诊断出口。

## 5. 配置与持久化

- 产品配置集中在 `Odriver/Platform/product_config.h`。
- 配置存储必须经过 `ODrive::save_configuration()`，不得从快速控制中断直接擦写 Flash。
- 修改序列化结构时要递增格式版本，并保持旧 slot 的失败恢复路径。
- 新增 CANopen 对象时先修改对象字典源文件，再重新生成 `Tools/CANopenOD/generated/OD.c/.h`。

## 6. 修改接口前检查

1. 搜索所有调用者和实现者，确认数据的所有者只有一个。
2. 确认修改不会把 HAL、RTOS 或 CANopen 依赖带入控制算法。
3. 确认错误、单位、线程上下文和生命周期语义保持不变。
4. 对跨模块接口修改，执行构建并验证启动、校准、闭环、故障停机和 CANopen 诊断。
