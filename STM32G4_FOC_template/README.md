# STM32G4 FOC Template

这是基于 STM32G431 的单轴 FOC 电机控制固件。当前控制核心位于 `Odriver/MotorControl`，板级和产品运行编排位于 `Odriver/Platform`，CANopen 对象字典位于 `Tools/CANopenOD/generated`。

## 文档入口

完整文档索引见 [`docs/README.md`](docs/README.md)。主要交付文档包括：

- [系统架构与运行流程](docs/ARCHITECTURE_AND_RUNTIME_CN.md)
- [上板调试、故障定位与风险](docs/BRINGUP_DEBUG_AND_RISKS_CN.md)
- [CANopen 当前实现与测试指南](docs/CANOPEN_GUIDE_CN.md)
- [新硬件与新平台移植指南](docs/PORTING_GUIDE_CN.md)
- [错误码参考](docs/ERROR_CODE_REFERENCE_CN.md)
- [Flash 配置存储](docs/NVM_FLASH_STORAGE_CN.md)
- [接口设计约定](docs/INTERFACE_CONVENTIONS.md)
- [相电阻测量说明](docs/PHASE_RESISTANCE_MEASUREMENT.md)

`docs/VESC_Tool_Reference` 是外部工具参考资料，不代表当前固件已经实现对应功能。

## 构建

```powershell
cmake --preset Debug
cmake --build Build/Debug --parallel
```

主机侧测试（如果测试环境可用）：

```powershell
.\Tests\host\run_tests.ps1
```

## 当前运行路径

产品入口为 `Odriver/Platform/application.cpp` 中的 `main()`。CubeMX 生成的 HAL 外设初始化位于 `Core/Src`；TIM1/PWM、ADC、板级保护和后台任务位于 `Odriver/Platform/stm32g431.cpp`。

首次上板请遵循 [上板调试文档](docs/BRINGUP_DEBUG_AND_RISKS_CN.md)，先验证时基、ADC 和硬件保护，再连接电机并进入闭环。
