# STM32G4 FOC 工程说明、测试、部署与调试指南

本文面向后续接手、测试、上板和调试本工程的人。它说明当前工程做了什么、代码怎么分层、关键参数在哪里、如何在 PC 上先验证算法、如何下载到开发板，以及首次带电调试时应该按什么顺序排查问题。

## 1. 工程定位

`STM32G4_FOC_template` 是一个 STM32G431 FOC 电机控制固件模板。当前版本已经从单文件/示例式控制逐步改造成模块化结构：

- `Common` 提供平台无关的数学、PI、滤波和斜坡工具。
- `App/FOC` 提供平台无关的 FOC 算法、状态机、安全保护和顶层运行编排。
- `App/Platform/STM32G4` 是 STM32G4 HAL 与通用 FOC 端口之间的适配层。
- `Core`、`Drivers`、`Middlewares` 保持 CubeMX/Keil 工程结构。
- `Tests/host` 提供 PC 端可重复运行的算法单元测试和故障注入测试。

当前工程适合作为首板 bring-up、FOC 架构验证、有感闭环调通和后续工业化开发基础。它还不是完整量产固件，因为 NVM 参数管理、编码器驱动、CANopen/CiA402、看门狗喂狗策略、POST、故障日志、完整 SIL 模型和生产测试工具仍需补齐。

## 2. 代码目录

```text
STM32G4_FOC_template/
├─ App/
│  ├─ Common/                 通用数学、PI、滤波、斜坡
│  ├─ FOC/                    FOC 算法、运行编排、启动、安全、观测器
│  └─ Platform/STM32G4/       STM32G4 平台适配层
├─ Core/                      CubeMX 生成的 main、外设初始化和中断
├─ Drivers/                   STM32 HAL 与 CMSIS
├─ Middlewares/               CMSIS-DSP 等中间件
├─ MDK-ARM/                   Keil MDK 工程
├─ Tests/host/                PC 端算法单元测试
├─ STM32G4_GPIO.ioc           CubeMX 配置文件
└─ docs/                      工程使用文档
```

推荐阅读顺序：

1. 本文档。
2. [App/FOC/README.md](../App/FOC/README.md)。
3. [App/FOC/FLOW.md](../App/FOC/FLOW.md)。
4. [App/FOC/INDUSTRIALIZATION_PLAN.md](../App/FOC/INDUSTRIALIZATION_PLAN.md)。
5. [App/FOC/BUILD_STATUS.md](../App/FOC/BUILD_STATUS.md)。

## 3. 分层架构

工程依赖方向是：

```text
Core/main.c
  -> App/Platform/STM32G4
      -> foc_port_t
          -> App/FOC/Runtime
              -> CurrentSense / Startup / Safety / Observer / Control / Sensor
                  -> Common
```

关键原则：

- `App/FOC` 不直接包含 HAL 头文件。
- 所有 PWM、ADC、霍尔、Break、温度、LED 等硬件访问都通过 `foc_port_t` 回调进入平台层。
- `Runtime` 只负责编排，不关心 ADC 寄存器、GPIO 引脚或 TIM 通道。
- 换 MCU 时优先保留 `Common` 和 `App/FOC`，替换 `App/Platform/<MCU>` 与 `Core`。

## 4. 当前控制链路

主入口在 [Core/Src/main.c](../Core/Src/main.c)：

1. `HAL_Init()` 和 `SystemClock_Config()` 初始化系统。
2. `MX_GPIO/ADC/OPAMP/TIM/COMP/DAC/FDCAN/USART_Init()` 初始化外设。
3. `foc_platform_stm32g4_init_port()` 填充平台端口。
4. `foc_motor_init()` 初始化 FOC 顶层对象和各子模块。
5. `foc_platform_stm32g4_start()` 按安全顺序启动 OPAMP、ADC、COMP、TIM 和 Hall。
6. 后台 `while(1)` 每约 1 ms 轮询规则 ADC，并调用 `foc_motor_background()`。
7. ADC 注入转换完成中断进入 `foc_motor_on_current_sample()`，执行一拍 FOC 快环。

一拍快环顺序：

```text
ADC raw sample
 -> CurrentSense 零漂/电流重构/诊断
 -> Hall/Observer 反馈
 -> Safety 故障检查和锁存
 -> Startup 状态机
 -> Park
 -> 速度环/转矩策略
 -> dq 电流环
 -> 反 Park
 -> SVPWM/DPWM 调制
 -> TIM1 PWM 输出
```

任何阶段发现故障、数值异常或电流样本无效，都会进入统一安全出口：禁止 PWM、复位 PI/轨迹动态状态、更新遥测并锁存故障。

## 5. 默认硬件映射

当前工程的硬件映射来自 CubeMX 配置和 `App/Platform/STM32G4`：

| 功能 | 外设/引脚 | 说明 |
|---|---|---|
| 三相主 PWM | `TIM1_CH1/2/3`: `PA8/PA9/PA10` | 中心对齐 PWM |
| 三相互补 PWM | `TIM1_CH1N/2N/3N`: `PB13/PB14/PB15` | 带死区 |
| ADC 触发 | `TIM1_CH4` | `TRGO_OC4REF` 触发 ADC 注入组 |
| A 相电流 raw | `ADC1 JDR1`, `ADC1_IN3`, `PA2` | 平台层映射为 `phase_raw[0]` |
| B 相电流 raw | `ADC2 JDR1`, `ADC2_IN3`, `PA6` | 平台层映射为 `phase_raw[1]` |
| C 相电流 raw | `ADC1 JDR2`, `ADC1_IN12`, `PB1` | 平台层映射为 `phase_raw[2]` |
| 命令输入 | `ADC1_IN11`, `PB12` | 规则 ADC，归一化为 `[0,1]` |
| 母线电压 | `ADC2_IN1`, `PA0` | 规则 ADC |
| 霍尔输入 | `TIM4_CH1/2/3`, `PB6/PB7/PB8` | 当前仅接入 Hall |
| 硬件过流 | `COMP1 -> TIM1 Break` | 比较器高电平触发 Break |
| COMP1 输入 | `PB1` 与 `DAC3_CH1` | `DAC3` 当前启动值为 `3000` |
| 串口 | `USART3`, `PB10/PB11` | `115200 8N1` |
| 按键 | `PC13` | 切换运行请求 |
| LED | `PC6/PC4` | 运行状态指示 |

注意：`PB1` 同时出现在 `ADC1_IN12`、`OPAMP3_VOUT` 和 `COMP1_INP` 相关路径中，实际板级电路应确认该节点确实是预期的电流/比较器信号链路。

## 6. 默认 FOC 参数

主要配置入口：

- [App/FOC/Config/Inc/foc_config.h](../App/FOC/Config/Inc/foc_config.h)
- [App/FOC/Config/Src/foc_parameters.c](../App/FOC/Config/Src/foc_parameters.c)

当前关键默认值：

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `FOC_CFG_SAMPLE_PERIOD_S` | `0.0001` | 10 kHz 电流快环 |
| `FOC_CFG_FEEDBACK_SOURCE` | `HALL` | 默认用霍尔闭环 |
| `FOC_CFG_OBSERVER_TYPE` | `FLUX_PLL` | Flux+PLL 在线运行，便于后续对比 |
| `FOC_CFG_CURRENT_SENSE_TOPOLOGY` | `3_SHUNT` | 默认三电阻采样 |
| `FOC_CFG_MODULATION_TYPE` | `SVPWM` | 默认 SVPWM |
| `FOC_CFG_CURRENT_LSB_TO_AMP` | `0.02197` | 电流 ADC 到 A 的换算 |
| `FOC_CFG_VBUS_LSB_TO_VOLT` | `0.020947265625` | 母线 ADC 到 V 的换算 |
| `FOC_CFG_OFFSET_CALIB_SAMPLES` | `256` | 零漂校准采样数 |
| `max_phase_current_a` | `8 A` | 软件相电流跳闸 |
| `max_iq_current_a` | `5 A` | q 轴电流限幅 |
| `bus_voltage_min_v` | `12 V` | 欠压阈值 |
| `bus_voltage_max_v` | `60 V` | 过压阈值 |
| `pole_pairs` | `7` | 模板电机极对数 |

上板前必须根据实际电机和硬件重新核对：

- 采样电阻、OPAMP 增益和 ADC 参考电压。
- 电机极对数、相电阻、d/q 电感、磁链。
- 霍尔状态序列和 `FOC_CFG_HALL_OFFSET_RAD`。
- 母线分压比和保护阈值。
- `max_phase_current_a`、`max_iq_current_a` 和 I2t 参数。

## 7. PC 端测试

主机测试位于 [Tests/host](../Tests/host)。它编译平台无关的 FOC 模块，覆盖：

- 角度归一化。
- Clarke/Park/反 Park。
- PI 限幅和退饱和。
- SVPWM/DPWM 占空比边界。
- 2/3 电阻电流重构。
- ADC 饱和、offset 异常、相电流不平衡。
- 母线欠压/过压去抖。
- 反馈丢失、过流、Break/STO、I2t、NaN/Inf 故障。

运行方法：

```powershell
.\Tests\host\run_tests.ps1
```

成功时输出类似：

```text
PASS: 147 checks
```

脚本使用：

- 编译器：`C:\Program Files\Webots\msys64\mingw64\bin\gcc.exe`
- 运行时 DLL：`C:\Program Files\Git\mingw64\bin`
- 编译参数：`-std=c99 -Wall -Wextra -Werror -pedantic -O2`
- 临时产物目录：`.codex-build\host-tests`

如果提示找不到 `libwinpthread-1.dll` 或编译器启动无输出，请确认 Git for Windows 的 `mingw64\bin` 已存在，脚本会把它加入本进程 `PATH`。

## 8. Keil 编译

Keil 工程文件：

```text
MDK-ARM\STM32G4_GPIO.uvprojx
```

工程目标：

```text
Target: STM32G4_GPIO
Device define: STM32G431xx
Compiler: ARMCC 5.06 update 7
Output: MDK-ARM\STM32G4_GPIO\
Hex: enabled
```

推荐编译步骤：

1. 用 Keil MDK 打开 `MDK-ARM\STM32G4_GPIO.uvprojx`。
2. 确认 Pack 中 STM32G4xx Device 支持正常。
3. 选择 `STM32G4_GPIO` target。
4. 执行 `Rebuild all target files`。
5. 确认无 Error；Warning 需要逐条评估，不建议忽略新增 Warning。
6. 生成的 `.hex`/`.axf` 在 `MDK-ARM\STM32G4_GPIO\`。

命令行直接构建完整 Keil 工程会受本机 Keil/UV4 配置影响。如果只想快速确认生产源码是否兼容 ARMCC，可参考本工程最近使用过的方式：对 `Core/Src/main.c` 和 `App/**/*.c` 逐个调用 ARMCC 5.06 编译检查。

## 9. 下载到开发板

推荐工具：

- Keil MDK + ST-LINK/J-LINK。
- 或 STM32CubeProgrammer 下载 Keil 生成的 `.hex`。

Keil 下载流程：

1. 连接 ST-LINK/J-LINK 和目标板。
2. 目标板先只接逻辑电源，不接高压母线。
3. Keil 中打开 `Options for Target`。
4. 在 `Debug` 选择对应调试器。
5. 在 `Utilities` 勾选下载算法并确认 Flash 地址为 `0x08000000`。
6. `Download` 写入固件。
7. 复位运行。

STM32CubeProgrammer 下载流程：

1. 打开 STM32CubeProgrammer。
2. 通过 SWD 连接芯片。
3. 选择 Keil 生成的 `STM32G4_GPIO.hex`。
4. 起始地址保持 hex 文件内地址，通常为 `0x08000000`。
5. 点击 Download。
6. 下载后复位。

首次下载后，PWM 默认不会主动输出。只有串口发送 `S` 或按 `PC13` 按键后，启动状态机才会请求进入运行。

## 10. 首次上板 bring-up 顺序

请按低风险顺序推进，别一上来就接满压满电流。电机控制这玩意很像驯龙，先牵绳，再放飞。

### 10.1 不接功率母线

1. 下载固件。
2. 只接 MCU/调试器逻辑电源。
3. 连接串口 `USART3`，参数 `115200 8N1`。
4. 确认板子不复位、不进入 HardFault。
5. 确认 `PC4/PC6` LED 有状态变化。
6. 发送 `P`，确认停机命令不会异常。
7. 发送 `R`，确认清故障路径不会异常。

### 10.2 接低压限流母线但不运行

1. 使用限流电源，电压从低于目标母线开始。
2. 限流设置为安全小电流。
3. 不发送 `S`，确认三相 PWM 无输出。
4. 用示波器看 TIM1 PWM 引脚，确认未使能状态下没有异常脉冲。
5. 读取/观察母线 ADC 是否随输入电压变化。

### 10.3 低压运行请求

1. 确认电机空载固定牢靠。
2. 电流限幅保守设置。
3. 发送 `S` 或按 `PC13`。
4. 观察启动状态：应经历 WAIT_BUS、ADC_CALIB、ALIGNMENT、CLOSED_LOOP 等阶段。
5. 如果立即停机，先查故障位、母线电压、Break 标志和电流 offset。
6. 发送 `P` 停机；排除故障后发送 `R` 清故障。

### 10.4 逐步提高功率

1. 确认三相电流方向和相序正确。
2. 确认霍尔角度方向正确。
3. 逐步增加 `max_iq_current_a` 和母线电压。
4. 调整速度环、电流环和启动参数。
5. 再考虑启用死区补偿、弱磁、无感切换等高级功能。

## 11. 串口与按键调试

串口：

```text
USART3: PB10 TX, PB11 RX, 115200 8N1
```

命令：

| 命令 | 行为 |
|---|---|
| `S` 或 `s` | 请求运行 |
| `P` 或 `p` | 撤销运行请求，立即关闭 PWM 并复位动态控制状态 |
| `R` 或 `r` | 停机且故障条件解除后清除锁存故障 |

按键：

| 按键 | 行为 |
|---|---|
| `PC13 / Button3` | 切换运行请求 |

当前串口没有完整 CLI 和遥测打印协议。若需要调试变量，建议先用 Keil Watch/Live Watch 查看 `g_foc_motor.telemetry`，或后续补一个低频 UART telemetry 输出，不要在 10 kHz ADC ISR 中直接 `printf`。

## 12. Keil 调试观察变量

推荐加入 Watch 的变量：

```text
g_foc_motor.run_request
g_foc_motor.fault_flags
g_foc_motor.startup.state
g_foc_motor.current_sense.status
g_foc_motor.current_sense.fault_flags
g_foc_motor.current_sense.offset_ready
g_foc_motor.current_sense.bus_voltage_v
g_foc_motor.current_sense.i_abc
g_foc_motor.telemetry.i_dq
g_foc_motor.telemetry.i_dq_ref
g_foc_motor.telemetry.v_dq
g_foc_motor.telemetry.duty
g_foc_motor.safety.latched_faults
g_foc_motor.safety.active_faults
g_foc_motor.safety.i2t_load
g_foc_motor.observer.output
g_foc_motor.last_v_ab
g_platform_ctx.control_timing
```

常见状态判断：

- `run_request=false`：不会启动。
- `fault_flags!=0`：PWM 保持禁止，需要先停机并解除故障再 `R`。
- `current_sense.offset_ready=false`：仍在零漂校准，PWM 不应输出。
- `startup.state=WAIT_BUS`：母线电压未达到 `bus_voltage_min_v`。
- `startup.state=FAULT`：启动状态机检测到失败或外部故障。
- `safety.latched_faults!=0`：故障已经锁存，不能自动恢复。

## 13. 示波器检查点

首次上板必须用示波器确认时序：

1. `TIM1_CH1/2/3`：中心对齐 PWM 是否对称，频率是否符合预期。
2. `TIM1_CH1N/2N/3N`：互补输出和死区是否正确。
3. `TIM1_CH4` 或 ADC 触发相关内部信号：采样点是否避开开关尖峰。
4. 三相电流运放输出：零电流时是否接近 ADC 中点。
5. `COMP1` 输入与 `DAC3` 阈值：过流比较器是否会正确触发 Break。
6. 霍尔 `PB6/PB7/PB8`：状态序列是否为当前映射期望的 `101 -> 100 -> 110 -> 010 -> 011 -> 001`。

当前 `TIM1` 配置：

- Prescaler `0`。
- Center-aligned mode 1。
- Period `7999`。
- RepetitionCounter `1`。
- DeadTime `120`。
- Break enabled，source 为 `COMP1`。

若修改 PWM 频率或采样点，请同步检查：

- `FOC_CFG_SAMPLE_PERIOD_S`
- `TIM1->ARR`
- `TIM1->CCR4`
- ADC 注入触发边沿
- 快环执行预算 `FOC_CFG_CONTROL_EXECUTION_BUDGET_RATIO`

## 14. 故障位速查

故障位定义在 [App/FOC/Inc/foc_types.h](../App/FOC/Inc/foc_types.h)。

常见故障：

| 故障位 | 可能原因 | 排查方向 |
|---|---|---|
| `FOC_FAULT_BUS_UNDERVOLTAGE` | 母线低于启动阈值 | 查母线分压、ADC2 规则通道、限流电源 |
| `FOC_FAULT_BUS_OVERVOLTAGE` | 母线过高或 ADC 换算错误 | 查分压比和 `FOC_CFG_VBUS_LSB_TO_VOLT` |
| `FOC_FAULT_OVERCURRENT` | 软件检测相电流超限 | 查电流采样方向、负载、PI 参数 |
| `FOC_FAULT_CURRENT_NOT_READY` | 零漂未完成就处理运行电流 | 查启动状态机和 offset_ready |
| `FOC_FAULT_CURRENT_OFFSET_INVALID` | 零漂偏离 ADC 中点太大 | 查 OPAMP、采样电阻、电机是否通电 |
| `FOC_FAULT_CURRENT_SATURATION` | ADC raw 接近 0 或满量程 | 查运放饱和、接线、采样窗口 |
| `FOC_FAULT_PHASE_CURRENT_IMBALANCE` | 三相和不接近 0 | 查相序、增益、同步采样 |
| `FOC_FAULT_SENSOR_INVALID` | 霍尔/反馈无效 | 查 Hall 供电、状态序列、线序 |
| `FOC_FAULT_OBSERVER_INVALID` | 无感观测器数值异常 | 查电机参数、低速条件、last_v_ab |
| `FOC_FAULT_HARDWARE_BREAK` | TIM1 Break 被 COMP 触发 | 查比较器输入、DAC 阈值、真实过流 |
| `FOC_FAULT_I2T_OVERLOAD` | 热模型过载 | 降低电流或等待冷却 |
| `FOC_FAULT_CONTROL_TIMEOUT` | 快环执行超时或周期丢拍 | 查中断优先级、阻塞代码、调试断点 |
| `FOC_FAULT_NUMERIC_INVALID` | NaN/Inf 或非法数值 | 查输入换算、参数和除零路径 |

故障清除要求：

1. 先发送 `P` 或撤销运行请求。
2. 确认硬件 Break、过压、过温、I2t 等条件已经解除。
3. 发送 `R`。
4. 再发送 `S` 重新启动。

## 15. 修改配置的推荐流程

修改电机或板卡参数时：

1. 先改 `foc_parameters_load_defaults()` 中的 `foc_motor_config_t`。
2. 若是全局编译选项或板级常量，再改 `foc_config.h`。
3. 跑 `.\Tests\host\run_tests.ps1`。
4. Keil 全量编译。
5. 低压限流上板。
6. 示波器确认 PWM/ADC/电流方向。
7. 最后逐步提高电压、电流和速度。

不建议直接在控制流程里散落常量。后续量产版本应把这些参数迁移到带版本号和 CRC 的 NVM 参数块。

## 16. 当前已知限制

- 编码器 ABZ/SPI 绝对值驱动尚未实现。
- CANopen/CiA402 只保留 FDCAN 外设初始化和示例收发骨架。
- NTC 温度 ADC 未接入，平台温度接口当前返回无效。
- IWDG 尚未启用。
- Flash/NVM 参数管理未实现。
- 无感 SMO/MRAS/HFI 仍是扩展骨架，不能作为量产无感控制直接使用。
- PMSM SIL 闭环模型尚未完成。
- 单电阻电流重构明确不支持，配置为 1-shunt 会报 unsupported。

## 17. 建议后续开发路线

优先级建议：

1. 完成编码器或更完整 Hall 校准，建立可信有感真值。
2. 建立 PMSM SIL 模型，覆盖电流环、速度环、启动切换和母线扰动。
3. 接入 NTC、POST、IWDG 和故障日志。
4. 实现 NVM 参数块、CRC、版本迁移和掉电保护。
5. 增加 UART/CAN 遥测与故障读取协议。
6. 完成 CANopen/CiA402。
7. 用编码器真值验证 Flux+PLL、SMO、弱磁和 HFI。

## 18. 交付前检查清单

每次准备下载或交付前，建议至少完成：

- `.\Tests\host\run_tests.ps1` 通过。
- Keil `Rebuild all` 无 Error。
- `FOC_CFG_SAMPLE_PERIOD_S` 与 TIM1/ADC 触发频率一致。
- `FOC_CFG_CURRENT_LSB_TO_AMP` 与硬件一致。
- `FOC_CFG_VBUS_LSB_TO_VOLT` 与分压电路一致。
- 电机极对数与霍尔 offset 已确认。
- `max_phase_current_a` 和电源限流设置保守。
- PWM 默认关闭，只有启动状态机允许时才输出。
- 示波器确认采样点、死区和 Break。
- 故障复位流程经过实测。

完成以上检查后，再进入更高电压、更高速度和负载测试。
