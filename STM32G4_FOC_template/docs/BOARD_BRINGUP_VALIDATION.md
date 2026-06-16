# STM32G4 FOC 上板逐步验证清单

本文按当前工程代码编写，目标是把第一次上板验证拆成可执行的阶段门。每一阶段都必须满足通过标准后再进入下一阶段；如果失败，先停在当前阶段排查，不要带着未知问题继续加电流、加母线或接负载。

## 0. 当前代码状态

创建本文档时已完成的本地检查：

- `.\Tests\host\run_tests.ps1` 通过：96 个测试，290 个检查。
- `.\Tests\sil\run_sil.ps1` 通过：电流环和速度环 SIL 仿真均通过。
- 本机未完成嵌入式固件命令行编译：`make`、`arm-none-eabi-gcc`、Keil `UV4/UV5` 未在 PATH 中找到。上板前必须在 Keil MDK 中执行一次 `Rebuild all target files`。

当前代码可以进入低压限流 bring-up，但还不是“直接接满功率运行”的状态。主要风险如下：

| 风险点 | 当前代码位置 | 影响 | 上板前动作 |
|---|---|---|---|
| 电机参数仍是模板值 | `App/FOC/Config/Src/foc_parameters.c` | PI、观测器、速度换算和保护阈值可能不匹配实际电机 | 至少确认极对数、最大电流、母线范围；后续再辨识 Rs/Ld/Lq/磁链 |
| 电流换算系数是模板值 | `FOC_CFG_CURRENT_LSB_TO_AMP = 0.02197f` | 电流限幅和 PI 反馈可能偏差很大 | 按采样电阻、OPAMP 增益、ADC 参考重算，并用小电流注入验证 |
| 母线换算系数是模板值 | `FOC_CFG_VBUS_LSB_TO_VOLT = 0.020947265625f` | 欠压/过压判断和电压前馈可能错误 | 用可调电源和万用表对比 `bus_voltage_v` |
| ADC 相电流映射待实测 | `phase_raw[0..2] = ADC1 JDR1 / ADC2 JDR1 / ADC1 JDR2` | 相序或电流方向错误会导致转矩方向异常 | 示波器或注入小电流确认 A/B/C 对应关系和符号 |
| 霍尔状态序列和角度偏置写死 | `sector_by_state[]`, `FOC_CFG_HALL_OFFSET_RAD` | 闭环角度错会抖动、反转或过流 | 手转电机确认序列和方向，再低流对齐验证 offset |
| 有 Hall 时默认允许对齐后直接闭环 | `allow_direct_closed_loop = true` | Hall offset 未确认时，首次运行可能直接进入闭环 | 首次运行必须低压限流；若方向不确定，先把该值临时改为 `false` 做开环强拖观察 |
| 过流比较器阈值硬编码 | `HAL_DAC_SetValue(..., 3000U)` | 硬件 Break 阈值可能过高或过低 | 计算 DAC 阈值对应电流，并做可控触发验证 |
| ADC 触发点需示波器确认 | `TIM1->CCR4 = ARR - 1` | 采样点可能落在开关噪声或不可观测区 | 看 PWM、OPAMP 输出和 ADC raw 抖动，必要时移动 CCR4 |
| PWM CCR 预装载未启用 | `TIM1 AutoReloadPreload DISABLE`, CCR 直接写 | 占空比更新可能不是严格周期边界同步 | 首板先示波器确认无毛刺；稳定后建议改为预装载更新 |
| 温度保护未接入 | `get_temperature_c()` 返回 `false` | 无 NTC 过温跳闸 | 低功率短时间测试，不能依赖软件温度保护 |
| 串口只有 S/P/R 命令 | `Core/Src/main.c` | 没有完整遥测打印 | 用 Keil Watch/Live Watch 观察变量 |
| FDCAN 尚未接入运行链路 | `FDCAN_Config()` 被注释 | CANopen 不能作为当前上板控制入口 | 首次验证只用串口命令或按键 |
| NVM/Flash 参数未接平台驱动 | `App/FOC/NVM` 仍未接 STM32G4 HAL Flash | 上板参数不能掉电保存 | 当前每次启动使用默认参数 |

## 1. 安全原则

1. 首次运行只用限流电源，电机空载固定，旁边保留物理断电手段。
2. 每次只改一个变量：电压、电流、相序、Hall 映射、PI 参数不要同时改。
3. 禁止在 10 kHz ADC ISR 内 `printf`，也不要在运行请求为 true 时长时间断点停住快环。
4. 任何一次出现异常声音、反转、过流、母线跌落、PWM 异常，立即发送 `P` 或断电。
5. 故障清除顺序固定为：先 `P` 停机，确认硬件条件解除，再 `R` 清故障，最后才允许重新 `S`。

## 2. 上板前软件门槛

### 2.1 跑 PC 测试

操作：

```powershell
.\Tests\host\run_tests.ps1
.\Tests\sil\run_sil.ps1
```

通过标准：

- host tests 显示 `PASS`。
- SIL 显示 `ALL SIL simulations PASSED`。

失败处理：

- 不上板。
- 先修复算法层或测试环境问题。

### 2.2 Keil 全量编译

操作：

1. 打开 `MDK-ARM\STM32G4_GPIO.uvprojx`。
2. 选择 `STM32G4_GPIO` target。
3. 执行 `Rebuild all target files`。
4. 确认生成 `.axf` 或 `.hex`。

通过标准：

- 0 Error。
- 新增 Warning 必须逐条确认原因。

失败处理：

- 不下载。
- 先修复编译错误、缺失文件、include 路径或 Pack 配置。

## 3. 参数和硬件静态核对

先不接母线，按表逐项核对。

| 项目 | 当前默认值 | 必须确认 |
|---|---:|---|
| 电流环周期 | `FOC_CFG_SAMPLE_PERIOD_S = 0.0001f` | TIM1/ADC 注入触发确实为 10 kHz |
| TIM1 PWM | ARR `7999`, center-aligned, repetition `1` | PWM 频率、死区、互补输出符合驱动器要求 |
| 启动最小母线 | `12 V` | 低压测试电源必须高于此值才会离开 WAIT_BUS |
| 最大母线 | `60 V` | 不超过功率板、MOSFET、电容额定值 |
| 最大相电流 | `8 A` | 首次建议按电机和电源能力改得更小 |
| 最大 Iq | `5 A` | 首次建议小电机用更保守值 |
| 对齐电流 | `0.8 A` | 电源限流必须覆盖对齐电流，且电机可承受 |
| 开环 Iq | `0.6 A` | 仅在不直接闭环时使用 |
| 极对数 | `7` | 必须等于实际电机极对数 |
| Hall offset | `2.09439510239 rad` | 必须上板确认 |
| 过流 DAC | `3000 / 4095 * Vref` | 必须换算到实际电流阈值 |

通过标准：

- 所有和实际硬件不一致的项目已经改正，或者明确记录为“待低压验证”。

## 4. 推荐 Watch 变量

Keil 调试建议使用 Debug 低优化配置，至少把下面变量加入 Watch：

```text
g_foc_motor.run_request
g_foc_motor.fault_flags
g_foc_motor.startup.state
g_foc_motor.current_sense.status
g_foc_motor.current_sense.fault_flags
g_foc_motor.current_sense.offset_ready
g_foc_motor.current_sense.offset_raw
g_foc_motor.current_sense.bus_voltage_v
g_foc_motor.current_sense.i_abc
g_foc_motor.current_sense.phase_sum_error_a
g_foc_motor.safety.active_faults
g_foc_motor.safety.latched_faults
g_foc_motor.telemetry.startup_state
g_foc_motor.telemetry.phase_source
g_foc_motor.telemetry.duty
g_foc_motor.telemetry.i_dq
g_foc_motor.telemetry.i_dq_ref
g_foc_motor.telemetry.speed_ref_mech_rad_s
g_foc_motor.telemetry.speed_fb_mech_rad_s
g_foc_motor.observer.output
g_platform_ctx.hall.state
g_platform_ctx.hall.sector
g_platform_ctx.hall.valid
g_platform_ctx.hall.speed_rad_s
g_platform_ctx.control_timing
```

如果 `g_platform_ctx` 因 static 或优化不可见，可直接观察 GPIOB IDR 的 PB6/PB7/PB8，或临时增加低频调试导出。

## 5. 阶段 A：只接逻辑电源，不接母线

目的：确认固件能启动，外设初始化不失败，PWM 功率输出保持关闭。

操作：

1. 断开高压/功率母线。
2. 连接 SWD 和 MCU 逻辑电源。
3. 下载固件并复位运行。
4. 串口连接 `USART3 115200 8N1`。
5. 发送 `P` 和 `R`，确认程序不异常。
6. 不发送 `S`。

通过标准：

- 不进入 HardFault 或 `Error_Handler()`。
- `g_foc_motor.run_request == false`。
- `g_foc_motor.fault_flags == 0`，或故障原因明确且可解释。
- `g_foc_motor.current_sense.offset_ready` 最终变为 true。
- TIM1 CH1/CH1N、CH2/CH2N、CH3/CH3N 没有被使能输出。

失败处理：

- 如果卡在 `Error_Handler()`，优先检查 OPAMP 自校准、ADC 校准、COMP 输出是否高电平。
- 如果上电即 Break，检查 `COMP1` 输入、`DAC3` 阈值和功率板比较器输入是否浮空。
- 如果 offset 无法 ready，检查三相电流 ADC raw 是否贴近 0 或 4095。

## 6. 阶段 B：低压限流母线，不请求运行

目的：验证母线采样、电流零漂和硬件保护链路的静态状态。

操作：

1. 连接限流电源，电压先从低值开始。
2. 不接负载或保持电机不运行。
3. 不发送 `S`。
4. 缓慢升高母线到计划测试电压。
5. 用万用表记录真实母线电压。
6. Watch `g_foc_motor.current_sense.bus_voltage_v`。

通过标准：

- `bus_voltage_v` 与万用表误差在可接受范围内。
- 三相 offset 接近 ADC 中点，且不超过 `FOC_CFG_CURRENT_OFFSET_MAX_DEVIATION_LSB`。
- `fault_flags == 0`，或在母线低于 12 V 时只处于可解释的等待状态。
- 主 PWM 仍不输出。

失败处理：

- 母线读数比例错误：修正 `FOC_CFG_VBUS_LSB_TO_VOLT`。
- offset 偏移过大：检查 OPAMP、采样电阻、ADC 通道、模拟地和电机是否有电流。
- ADC raw 贴边：检查运放输出是否饱和、采样点是否错误。

## 7. 阶段 C：霍尔手转验证

目的：确认 Hall 供电、线序、状态表和速度方向。

操作：

1. 保持 `run_request == false`。
2. 手动缓慢转动电机。
3. 观察 PB6/PB7/PB8 或 `g_platform_ctx.hall.state`。
4. 记录正转一圈的状态序列。

当前代码期望正转序列：

```text
101 -> 100 -> 110 -> 010 -> 011 -> 001
```

通过标准：

- 只出现 6 个合法 Hall 状态，不出现 `000` 或 `111`。
- 正转序列与代码映射一致，或已按实际接线修正 `sector_by_state[]`。
- 正转时 `g_platform_ctx.hall.speed_rad_s` 符号符合预期。

失败处理：

- 出现 `000/111`：查 Hall 供电、上拉、接插件。
- 序列反向：调整 Hall 映射或相线定义，不要靠速度环参数硬扛。
- 角度 offset 未确认前，不要进入高电流闭环。

## 8. 阶段 D：硬件 Break 验证

目的：确认比较器到 TIM1 Break 的硬件关断路径真实有效。

操作：

1. 保持低压限流。
2. 在安全条件下制造一次可控比较器触发，例如用已知小信号越过 COMP 阈值，或临时降低 DAC 阈值做实验。
3. 观察 `TIM1` Break 标志、`g_foc_motor.fault_flags`、PWM 输出。
4. 解除触发条件后，按 `P` -> `R` 清故障。

通过标准：

- COMP 触发后 TIM1 主/互补 PWM 立即关闭。
- `FOC_FAULT_HARDWARE_BREAK` 被锁存。
- 触发条件仍存在时 `R` 不能清除故障。
- 触发条件解除后，`P` -> `R` 可以清除故障。

失败处理：

- Break 不动作：检查 `COMP1 -> TIM1 BRK` 路由、极性、滤波、BKIN 配置。
- 阈值不合理：把 `3000U` 换成有物理意义的配置常量，并重新计算电流阈值。

## 9. 阶段 E：PWM 波形空载验证

目的：确认 PWM 频率、互补、死区和 ADC 触发点。

操作：

1. 若有独立栅极驱动 EN，保持功率级禁止；否则只在低压限流下进行。
2. 确认母线读数高于 `bus_voltage_min_v`。
3. 发送 `S`。
4. 用示波器看 TIM1 CH1/CH1N、CH2/CH2N、CH3/CH3N。
5. 发送 `P` 停止。

通过标准：

- PWM 频率与 10 kHz 控制节拍匹配。
- 上下桥互补关系正确，死区存在。
- 使能瞬间没有异常窄脉冲或满占空比脉冲。
- `g_platform_ctx.control_timing.last_period_cycles` 接近 `SystemCoreClock * 100 us`。
- `max_execution_cycles` 明显低于预算。

失败处理：

- 周期不对：核对 TIM1 ARR、center-aligned、repetition counter 和 `FOC_CFG_SAMPLE_PERIOD_S`。
- 互补或死区不对：先修 TIM1 配置，不接电机。
- ADC raw 噪声很大：调整 `TIM1->CCR4` 采样点。

## 10. 阶段 F：首次带电机低流运行

目的：验证启动状态机、对齐电流、Hall 闭环和基础电流控制。

建议初值：

- 电机空载，机械固定。
- 母线刚高于启动阈值，例如 12 V 到 24 V，按硬件能力选择。
- 电源限流略高于对齐电流和损耗电流。
- 如果 Hall offset 没把握，先把 `allow_direct_closed_loop` 临时设为 `false`，让启动走开环强拖再切换。

操作：

1. 复位运行，确认无故障。
2. `P` 停机，`R` 清故障。
3. 发送 `S`。
4. 观察启动状态。
5. 电机异常时立即 `P`。

期望状态路径：

```text
IDLE -> WAIT_BUS -> ADC_CALIB -> ALIGNMENT -> CLOSED_LOOP
```

如果禁用了 direct closed loop，或反馈条件未满足，可能出现：

```text
IDLE -> WAIT_BUS -> ADC_CALIB -> ALIGNMENT -> OPEN_LOOP -> TRANSITION -> CLOSED_LOOP
```

通过标准：

- `offset_ready == true` 后才进入对齐或运行输出。
- 对齐阶段电流平滑上升，没有电源限流剧烈抖动。
- `fault_flags == 0`。
- `telemetry.duty` 在 0 到 1 内，且不会长时间贴近 `min_duty` 或 `max_duty`。
- `i_dq.q` 能跟随 `i_dq_ref.q`，符号符合预期。
- `speed_fb_mech_rad_s` 方向和实际转动方向一致。

失败处理：

- 一使能就过流：先查相电流符号、相序、Hall offset、PWM 互补和采样点。
- 抖动不转：查 Hall 序列、极对数、对齐角度、相线顺序。
- 进入 WAIT_BUS 不动：母线电压低于 12 V，或母线 ADC 系数错误。
- 进入 FAULT：按故障位表排查，不要反复直接 `S`。

## 11. 阶段 G：闭环低速验证

目的：确认速度命令、速度反馈和电流限幅能稳定工作。

操作：

1. 保持低压限流。
2. 电位器或命令输入从 0 缓慢增加。
3. 观察 `speed_ref_mech_rad_s` 和 `speed_fb_mech_rad_s`。
4. 观察 `i_dq_ref.q` 是否被 `max_iq_current_a` 限制。
5. 多次 `S`、`P`、`R` 验证起停。

通过标准：

- 低速闭环平稳，无明显反向拉扯。
- 停机后 PWM 关闭，PI 和轨迹状态复位。
- 故障清除流程可重复。
- `control_timing.max_execution_cycles` 不持续增长到预算附近。

失败处理：

- 速度反馈符号反：优先修 Hall 方向或相序。
- 速度环振荡：先降低速度环带宽和 `max_iq_current_a`，确认电流环正常后再整定。
- 快环超时：检查中断优先级、断点、后台阻塞和串口打印。

## 12. 阶段 H：逐步提高电压、电流和速度

只有阶段 A 到 G 全部通过后再进行。

推进顺序：

1. 小幅提高母线电压，验证母线读数和 PWM 占空比裕量。
2. 小幅提高 `max_iq_current_a`，验证电流环跟随。
3. 小幅提高速度命令，验证 Hall 速度估算和速度环。
4. 长一点时间运行，观察温升。当前没有 NTC 保护，必须人工测温。
5. 最后再考虑死区补偿、弱磁、SMO/HFI、CANopen 和 NVM。

通过标准：

- 全程无不可解释故障。
- 电机、MOSFET、采样电阻、驱动器温升可控。
- 电流、电压和速度遥测与外部仪器趋势一致。

## 13. 故障位速查

| 故障位 | 常见原因 | 优先排查 |
|---|---|---|
| `FOC_FAULT_BUS_UNDERVOLTAGE` | 母线低或系数错误 | 电源、电压分压、`FOC_CFG_VBUS_LSB_TO_VOLT` |
| `FOC_FAULT_BUS_OVERVOLTAGE` | 母线高或系数错误 | 电源设置、分压比 |
| `FOC_FAULT_OVERCURRENT` | 电流真实过大或采样符号错 | 相序、采样映射、PI 参数 |
| `FOC_FAULT_CURRENT_OFFSET_INVALID` | 零漂偏离中点 | OPAMP、ADC、采样电阻、校准期间是否有电流 |
| `FOC_FAULT_CURRENT_SATURATION` | ADC raw 贴边 | 运放饱和、线束、触发点 |
| `FOC_FAULT_PHASE_CURRENT_IMBALANCE` | 三相和异常 | 三相 ADC 映射、增益、同步采样 |
| `FOC_FAULT_SENSOR_INVALID` | Hall 无效或丢失 | Hall 供电、序列、接线 |
| `FOC_FAULT_HARDWARE_BREAK` | COMP 触发 Break | 比较器输入、DAC 阈值、真实过流 |
| `FOC_FAULT_CONTROL_TIMEOUT` | 快环超时或丢拍 | 断点、ISR 阻塞、中断优先级 |
| `FOC_FAULT_NUMERIC_INVALID` | NaN/Inf | 参数、除零路径、异常 ADC 值 |

## 14. 完成首轮上板的验收标准

首轮 bring-up 可认为通过，当且仅当：

- PC host tests 和 SIL 通过。
- Keil 全量编译 0 Error。
- 不请求运行时主 PWM 始终关闭。
- 母线 ADC 与万用表一致。
- 三相电流 offset 合理，raw 不贴边。
- Hall 6 状态合法，方向和 offset 已确认。
- COMP/TIM1 Break 可触发并锁存故障。
- PWM 频率、互补、死区、采样点经示波器确认。
- 低压限流下能完成启动并进入闭环。
- `S/P/R` 起停和故障清除流程稳定可重复。

达到这些条件后，再开始正常整定电流环、速度环、观测器和高级功能。
