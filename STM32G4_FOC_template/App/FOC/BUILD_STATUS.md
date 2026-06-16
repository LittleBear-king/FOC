# FOC 文档能力审计

本表依据 `foc-industrial-series/D-搭建` 对当前 `STM32G4_FOC_template` 做静态审计。

状态定义：

- **已实现**：主算法和固件调用链已经存在，可进入上板整定。
- **部分实现**：已有可复用算法或接口，但缺少文档要求的完整状态机、驱动或验证。
- **骨架**：仅保留接口/示例，不应作为量产能力使用。
- **缺失**：当前工程没有对应模块。

| 文档主题 | 状态 | 当前落点 | 仍需完成 |
|---|---|---|---|
| D01 数学基础库 | 已实现 | `Common`、`foc_math`、PC 单元测试、CRC32 | 可选的 CORDIC 硬件加速桩 |
| D02 电流环与 SIL | 已实现 | `Control`、`CurrentSense`、SIL 电流环+速度环 | 与 MATLAB 对比的 SIL 频响/延迟验证 |
| D03 速度环 | 已实现 | 速度 PI、斜坡、轨迹 | 编码器速度估算器、增益调度 |
| D03/D04 位置与轨迹 | 已实现 | 位置环、RAMP/DIRECT/TRAPEZOID 轨迹 | S 曲线轨迹 |
| D04/D05 磁链观测器 | 已实现 | Flux+PLL + SMO + HFI 已接入 | 参数鲁棒性 SIL 验证 |
| SMO | 已实现 | `Observer/foc_observer_smo.c` — 电流观测器+滑模律+LPF+PLL | 上板编码器真值对比验证 |
| MRAS | 骨架 | 统一观测器接口 | 参考/可调模型、自适应律和稳定性验证 |
| D05/D08 HFI | 已实现 | `Observer/foc_observer_hfi.c` — BPF+同步解调+PLL | NS 极性辨识、HFI→SMO 切换 |
| D06 编码器 | 已实现 | `Sensor/foc_encoder.c` — ABZ 增量+SPI 绝对值 | 上板 TIM 编码器模式和 SPI 驱动层 |
| D06 MTPA/弱磁 | 已实现 | 解析 MTPA、速度型弱磁、电流圆限幅 | 电压闭环弱磁、平滑切换、MTPV |
| D07 CANopen/CiA402 | 已实现 | `Protocol/CANopen/co_core.c` — NMT+SDO+PDO+EMCY+Heartbeat | CiA402 驱动子协议完整映射、EDS 生成 |
| D08 安全保护 | 已实现 | `Safety`、TIM1 Break、采样诊断、I²t、数值异常锁存 | STO 双通道、NTC 驱动、动态降额、看门狗、故障日志 |
| D09 STM32G4 硬件适配 | 部分实现 | TIM1/ADC/COMP/OPAMP/霍尔、DWT 快环监控 | CORDIC、FMAC、编码器 TIM/SPI 上板实测、DMA |
| D10 产品化与测试 | 已实现 | Unity+SIL 测试框架, 92 tests/272 checks, GCC Makefile | 生产标定工具、自动测试 CI |
| D-S1 启动与校准 | 已实现 | 母线等待、零漂、对齐、IF 强拖、平滑切换、编码器校准 | 预充、POST、失败回退重试 |
| D-S2 参数辨识 | 部分实现 | `Calibration` 数值估算函数 | 安全注入调度、完整辨识状态机、结果校验和 NVM 保存 |
| D-S3 电流采样 | 部分实现 | 2/3 电阻、零漂和一致性诊断；1-shunt 明确拒绝运行 | 单电阻扇区重构、过采样、温漂补偿 |
| D-S4 RTOS 协同 | 部分实现 | 裸机 ADC ISR、DWT 执行时间/周期超期监控 | ISR/任务分层、环形缓冲和 IWDG 喂狗策略 |
| D-S5 Flash 参数 | 已实现 | `NVM/foc_nvm.c` — CRC32、双页、版本迁移、出厂恢复 | 上板 STM32G4 HAL Flash 驱动集成 |
| D-S7 双电机同步 | 骨架 | `MultiAxis` 同步 PI | 双轴 ISR 调度、双 ADC/PWM |
| D-S8 在线自整定 | 骨架 | 继电反馈数值算法 | 专用安全状态机、激励调度 |

## 本轮已纠正

- 电流采样失败产生的故障现在无条件汇入顶层锁存，不会只关闭单个 PWM 周期。
- 新增平台无关的安全管理器，接入 Break、过流、母线、温度接口和 I²t 热模型。
- 停机与故障复位已经分离，UART `R/r` 仅在故障条件解除后执行显式复位。
- 增加最终 `Id/Iq` 电流圆，避免 MTPA 与弱磁叠加后总电流超限。
- 霍尔状态/方向/速度算法移入 `Sensor`，无边沿超时后速度归零。
- PWM 周期从 TIM1 实际 ARR 读取，不再在适配层写死 `7999`。
- 电机、板卡、启动和保护参数集中到 `foc_motor_config_t`，支持其他产品显式传参。
- 根 `Inc` 只保留稳定公共 API；数学、配置和运行编排分别归入 `Math/Config/Runtime`。
- STM32G4 HAL 适配移入 `App/Platform/STM32G4`；辨识、自整定和双轴同步按职责分目录。
- 电流采样的母线电压和外部命令刷新收敛到 `CurrentSense` 内部，零漂阶段也能给 WAIT_BUS/遥测提供最新输入。
- 1-shunt/非法电流采样拓扑现在在零漂和运行阶段都明确置位 `FOC_FAULT_CURRENT_TOPOLOGY_UNSUPPORTED`。
- Flux+PLL 观测器补充 PLL 稳定性钳位和连续稳定样本门限，`valid` 与 `locked` 不再同拍等价。
- FOC 外设启动改为逐项检查 HAL 返回值，比较器保护和霍尔反馈先于 ADC/TIM 触发就绪。
- DWT 周期计数器监控快环执行时间和入口抖动，超期锁存 `FOC_FAULT_CONTROL_TIMEOUT`。
- 采样、反馈、观测器、控制输出和 PWM 平台边界增加 NaN/Inf 防护。
- 新增主机侧严格告警单元测试，覆盖坐标变换、PI 退饱和、调制、电流采样和安全锁存；同时消除角度归一化的非确定循环。

## 本轮已完成 (2026-06-13)

- Unity 测试框架集成 + 模块化拆分：10 个 test_*.c 文件, 92 个测试, 272 条检查
- SIL 闭环仿真：PMSM 电机模型 + 逆变器模型 + 电流环/速度环仿真
- 编码器驱动：ABZ 增量 (M/T 法速度、Z 脉冲、超时) + SPI 绝对值 + 校准 + Hall 一致性
- Flash 参数管理：foc_nvm 双区管理、CRC32、版本迁移、出厂恢复、Python 参数工具
- SMO 滑模观测器：电流观测器 + 滑模律 + LPF + PLL + 稳定性检测
- HFI 高频注入：旋转电压注入 + BPF + 同步解调 + PLL + NS 极性辨识桩
- CANopen/CiA402 核心：NMT + SDO 加速传输 + PDO 映射 + Heartbeat + EMCY
- GCC 构建系统：Makefile + 链接脚本 + startup (CMSIS GCC)

## 推荐后续顺序

1. 上板编码器 TIM/SPI 驱动层（`foc_platform_stm32g4.c`），建立有感闭环真值基准。
2. 上板 SMO/HFI 与编码器真值全速域对比，整定观测器参数。
3. 完成 CiA402 驱动子协议完整映射（控制字/状态字/操作模式）和 EDS 生成工具。
4. 上板 Flash HAL 驱动（STM32G4 内部 Flash 解锁/擦除/写入）。
5. 接入 IWDG、NTC、故障日志、RTOS 调度和双轴同步。
6. 生产标定工具和自动测试 CI (GitHub Actions)。
