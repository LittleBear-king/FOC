# ODrive STM32G4 Porting Notes

本目录记录当前 STM32G4 工程按 ODrive 架构移植后的底层软件状态。重点是硬件外设、采样方法、控制时序、启动路径和调试入口。

当前主路径是 `Odriver/Port/Application/product_main.cpp` 的 ODrive full main，旧的 `Core/Src/main.c` FOC 运行逻辑大部分已经被 `#if 0` 保留，不是当前主控制路径。

## 文档索引

- [hardware_inventory.md](hardware_inventory.md): 当前用到的硬件外设、GPIO、ADC 通道、定时器、保护和通信资源。
- [sampling_and_control_timing.md](sampling_and_control_timing.md): 三相电流采样、母线采样、PWM 更新和控制环中断时序。
- [startup_and_runtime_flow.md](startup_and_runtime_flow.md): 启动流程、FreeRTOS 任务、通信、NVM、故障处理和当前 stub 状态。
- [debug_checklist.md](debug_checklist.md): 上板逐步调试顺序和建议观察变量。
- [known_risks.md](known_risks.md): 当前移植风险、待验证项和后续恢复建议。

## 当前总体状态

- MCU: STM32G431, 128KB Flash, 32KB RAM。
- 应用 Flash 链接长度: 112KB，最后 16KB 保留给 ODrive NVM。
- FreeRTOS heap: 12KB。
- 单轴: `AXIS_COUNT = 1`。
- PWM: TIM1 三相互补 PWM。
- 控制主时基: TIM1 update interrupt。
- 控制环 IRQ: 复用 `TIM8_UP_IRQHandler` 作为软件触发控制环中断。
- 三相电流: ADC1/ADC2 injected conversion，由 TIM1 CC4 外部触发。
- 母线电压和命令输入: ADC regular polling，在 1ms background 中软件轮询。
- 编码器/Hall: TIM4 Hall sensor mode。
- 保护: COMP1 输出接 TIM1 break，DAC3_CH1 给比较器阈值。
- 通信: USART3/USB CDC 外设存在，但 ODrive Fibre/ASCII server 当前仍是简化 stub。
- NVM: STM32G4 内部 Flash 双槽后端已实现。

## 首要调试原则

1. 先不接电机功率，确认 FreeRTOS、控制时基、ADC injected 和调试变量都在更新。
2. 未接母线时 `ERROR_DC_BUS_UNDER_VOLTAGE` 是预期现象。
3. 先看 `odrive_board_adc_debug`，再尝试清错和进入校准。
4. 在确认 TIM1 break、MOE、三相 ADC 偏置和母线电压都可信之前，不要让电机真正闭环运行。

## New / Frequently Used Notes

- [ODrive_Code_Learning_Guide_CN.md](ODrive_Code_Learning_Guide_CN.md): 从 `main()` 开始，按实际执行顺序学习启动、RTOS、电机控制和通信代码。
- [New_Hardware_Migration_Guide_CN.md](New_Hardware_Migration_Guide_CN.md): 将当前 MotorControl 核心算法移植到新 MCU、功率板和编码器硬件的分阶段实施指南。
- [Porting_Tutorial_Step_by_Step_CN.md](Porting_Tutorial_Step_by_Step_CN.md): 面向实际操作的逐步移植教程，覆盖PWM、ADC、编码器、CANopen、NVM、Bootloader和验收流程。

- [control_accuracy_factors.md](control_accuracy_factors.md): 控制精度因素总结，包含电流采样、电角度、PWM/控制频率、电流环 PI、速度/位置环、MIT 模式和机械负载对精度与震动的影响。
