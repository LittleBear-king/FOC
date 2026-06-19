# STM32G4 FOC Template

参数辨识调试说明见 [docs/PHASE_RESISTANCE_MEASUREMENT.md](docs/PHASE_RESISTANCE_MEASUREMENT.md)。

本工程是基于 STM32G431 的 FOC 电机控制模板，当前已按“算法层、运行编排层、平台适配层、CubeMX 外设层”拆分，目标是作为工业级固件的可验证基础工程。

## 快速入口

- 详细工程说明、上板步骤和调试方法见 [docs/FOC_PROJECT_GUIDE.md](docs/FOC_PROJECT_GUIDE.md)。
- 首次上板逐步验证清单见 [docs/BOARD_BRINGUP_VALIDATION.md](docs/BOARD_BRINGUP_VALIDATION.md)。
- FOC 模块目录说明见 [App/FOC/README.md](App/FOC/README.md)。
- 快环数据流和控制流见 [App/FOC/FLOW.md](App/FOC/FLOW.md)。
- 工业化改造清单见 [App/FOC/INDUSTRIALIZATION_PLAN.md](App/FOC/INDUSTRIALIZATION_PLAN.md)。
- 当前能力审计见 [App/FOC/BUILD_STATUS.md](App/FOC/BUILD_STATUS.md)。
- 主机侧单元测试见 [Tests/host/README.md](Tests/host/README.md)。
- 架构决策记录 (ADR) 见 [docs/decisions/](docs/decisions/)。
- 接口设计约定见 [docs/INTERFACE_CONVENTIONS.md](docs/INTERFACE_CONVENTIONS.md)。
- 机器人 FOC 规格说明见 [docs/SPEC_ROBOT_FOC.md](docs/SPEC_ROBOT_FOC.md)。

## 最常用命令

在 PowerShell 中运行主机侧算法测试：

```powershell
.\Tests\host\run_tests.ps1
```

用 Keil MDK 打开工程：

```text
MDK-ARM\STM32G4_GPIO.uvprojx
```

串口运行命令：

```text
S/s: 请求运行
P/p: 停机
R/r: 停机后清除故障
```

## 上板提醒

首次上电请先不要接高压母线或负载电机直接运行。建议按“主机测试 -> Keil 编译 -> 低压限流电源 -> 空载/小电流 -> 示波器确认 PWM 与 ADC 采样点 -> 再逐步闭环整定”的顺序推进。
