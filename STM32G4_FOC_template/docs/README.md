# STM32G4 FOC 文档

本文档目录只保留当前工程的交付资料。源码是最终事实来源；文档中的状态、路径和参数以当前源码为准。

## 当前固件

- 目标 MCU：STM32G431，单轴控制。
- 控制核心：`Odriver/MotorControl`。
- 平台与板级实现：`Odriver/Platform`。
- 主入口：`Odriver/Platform/application.cpp` 中的 `main()`。
- CANopen 对象字典：`Tools/CANopenOD/generated/OD.h/.c`。
- 外部参考资料：[`VESC_Tool_Reference/`](VESC_Tool_Reference/README.md)。

## 交付文档

| 文档 | 用途 |
|---|---|
| [ARCHITECTURE_AND_RUNTIME_CN.md](ARCHITECTURE_AND_RUNTIME_CN.md) | 硬件、软件边界、启动流程、实时采样和控制环 |
| [BRINGUP_DEBUG_AND_RISKS_CN.md](BRINGUP_DEBUG_AND_RISKS_CN.md) | 上板顺序、观察变量、故障定位、当前风险和验收 |
| [CANOPEN_GUIDE_CN.md](CANOPEN_GUIDE_CN.md) | 当前 CANopen 映射、对象字典、命令和测试流程 |
| [PORTING_GUIDE_CN.md](PORTING_GUIDE_CN.md) | 新 MCU、功率板或编码器硬件的移植流程 |
| [ERROR_CODE_REFERENCE_CN.md](ERROR_CODE_REFERENCE_CN.md) | 当前源码实际可触发的错误码和处理位置 |
| [NVM_FLASH_STORAGE_CN.md](NVM_FLASH_STORAGE_CN.md) | Flash 双槽配置存储和验证方法 |
| [INTERFACE_CONVENTIONS.md](INTERFACE_CONVENTIONS.md) | 模块接口、命名和错误处理约定 |
| [PHASE_RESISTANCE_MEASUREMENT.md](PHASE_RESISTANCE_MEASUREMENT.md) | 相电阻测量原理和当前实现说明 |

## 文档边界

- 交付文档描述当前代码，不描述尚未启用的 Fibre、ASCII、USB 或 I2C 功能。
- 历史变更记录、恢复计划和重复教程不作为交付入口。
- `VESC_Tool_Reference` 是外部工具参考资料，不代表本固件已经实现对应功能。
