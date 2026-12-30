# FOC NextGen 工业级工程契约与里程碑

目标：独立纯 C11 算法库、无动态分配、无硬件依赖、可替换算法与同输入双路旁跑，实时性优先。历史分支仅是需求参考，不复制依赖。当前尚非通过硬件安全鉴定的驱动固件。

```mermaid
flowchart LR
    ADC["同步采样与时间戳"] --> AX["独占轴状态与安全门"]
    AX --> OBS["主观测器 / 旁路观测器"]
    OBS --> CTRL["电流控制器"]
    CTRL --> MOD["调制器"]
    MOD --> HW["PWM 预装载及硬件禁能"]
    HW --> ADC
    AX --> Q["有界 SPSC 快照"]
    Q --> RPC["低优先级 UART DMA / RPC"]
    RPC --> GUI["Python SDK / Studio"]
```

| 层 | 典型周期 | 责任与红线 |
|---|---|---|
| L0 | 硬件异步 | TIM break/比较器独立封锁；软件标志不等价 |
| L1 | 20–40 kHz 设计目标 | ADC/PWM 定时器同步，独占轴；禁止 malloc、printf、等待、自旋或 RTOS API |
| L2 | 1–4 kHz 设计目标 | 运动外环、命令校验与辨识阶段管理；通过低优先级桥接 IRQ 唤醒线程 |
| L3 | 按带宽预算 | 解析 COBS+CRC，RPC 回复优先；录波抽取或触发缓冲 |
| L4 | 10–50 Hz | 温度、版本、持久化与维护，不在 L1 写 Flash |

不可使用在 C11 普通对象上一读一写的 seqlock/memcpy：即使计数器读两次一致，数据竞争仍是未定义行为。此版用严格 SPSC 所有权转移；生产者满时返回失败并递增拒绝次数；主环绝不等待。命令与遥测分离。热切换默认仅在输出禁用时进行，旁路观测器不能控制 PWM；连续切换需后续相位、状态和置信度门禁。硬件高优先级中断不得直接从 ISR 调用 FreeRTOS TaskNotify。

## 里程碑
- M1：宿主 C11 基础库、协议、静态内存队列、数值和故障注入测试。
- M2：轴状态机、PI/调制、SIL 离散闭环、观测器策略、基准及日志。
- M3：UART 交叉语言协议、自描述参数、Python SDK、离线调试软件。
- M4：辨识、全速域无感（IPD、HFI、SMO、磁链、EKF、MRAS）、融合与对照；逐算法测量残差、可观/不可观域。
- M5：STM32G4 实际板卡端口，时钟/ADC/PWM/保护验证、实时 WCET、HIL 与限流台架。不得在未知板型上直接写入或使能。

参考：[STM32G4 RM0440](https://www.st.com/resource/en/reference_manual/rm0440-stm32g4-series-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)，[ST CORDIC 应用笔记](https://www.st.com/resource/en/application_note/dm00614795.pdf)，[FreeRTOS 中断优先级](https://learn.freertos.org/Documentation/02-Kernel/03-Supported-devices/02-Customization)。CORDIC/FMAC 为后续可选平台优化，需与浮点基线等价和实测时延，不能直接宣称加速倍数。

## UART 预算
8N1，每字节 10 bit；2 Mbaud 峰值 200 kB/s，4 Mbaud 峰值 400 kB/s，均未扣帧开销和设备吞吐限制。四路 float32 + tick/序号等开销时，20 kHz 连续遥测可能超过预算；可用抽取、定点或触发缓冲、批量采样并测 P99.9。流量满不能阻断电流环，丢帧显式可见。

### L1 采集事件契约
`foc_sample.tick` 是控制事件编号，`capture_tick` 必须由同步 ADC 采集事件真实产生，不允许在投递阶段抄当前 tick；`angle_tick` 由角度源或可信的同步插值器独立产生。当外部角度有效，要求与电流采集事件同拍（不同事件即拒绝）。跨时钟换算、角度外推误差上界及开机纪元隔离由平台另行保证。两者任一不一致触发 FOC_FAULT_TIME、锁存并禁能。不能把仅提供当前 tick 的旧端口直接接入新 ABI。若记录者将陈旧数据和全部身份字段一起伪造，门禁无法辨认；必须用独立硬件证据。
