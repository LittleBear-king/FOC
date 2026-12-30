# STM32G4 端口验收契约（尚未实机绑定）

纯 C 静态库 Cortex-M4F 交叉构建入口：`cmake -S . -B build-g4 -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-g4.cmake -DCMAKE_BUILD_TYPE=Release`。这是库的构建，不是可刷写固件；没有确定具体芯片、原理图、时钟、PWM 极性、采样拓扑、驱动器保护与电流标定之前不生成可上电的固件。

1. TIM1/8 或实际高级定时器中心对齐、死区与硬件 break，比较器/驱动器故障直接进入硬件保护。验证关断路径优先于控制 IRQ。
2. ADC injected 由定时器确定采样窗，DMA/预装载实际寄存器的生效相位与电压重建对应；`read_synchronous_sample` 提供同一采样周期 tick 和前周期实加电压，不允许 ISR 偷读未同步任务变量。
3. `foc_port_adc_irq` 被 ADC ISR 调用，`stage_pwm` 必须是有界的硬件写与预装载更新操作；真实门控 enable 由板端安全层实现而非任务/协议直接操纵。
4. L1 高于 RTOS API 中断阈值时绝不直接 TaskNotify；若需要 RTOS 唤醒，低优先级桥接 IRQ 或任务轮询。
5. CORDIC sin/cos 可通过 `foc_sincos_fn` 替换，预先初始化，硬件独占、检查输入输出单位、标定延时和所有极值。不能在实时路径等待另一线程占用外设。
6. 确认 32 位原子指令无锁；反汇编检查无 `__atomic_*` 锁库调用；DWT CYCCNT 和外部逻辑分析仪同时测 ADC–PWM 延迟、最大执行时间和抢占下延迟。20kHz 设计假设 50 µs 周期，不在未测时宣称 20kHz 实机通过。
7. UART DMA 环形 RX、空闲触发和 TX 双缓冲，ISR 仅做有界排队，低优先级解析；SPSC 不能多任务生产。实测波特率误码、流量与故障恢复。RPC 目前只读，不得绕过运动命令安全门。

必须先做硬件禁能和低压限流、空载、温度与故障注入验收。本仓库的 mock 回调只证明软件路径，不证明板级急停。

采集接口 ABI 更新：ADC 触发事件和 DMA 数据必须绑定独立 `capture_tick`，外部角度对应时刻给 `angle_tick`；两者必须与 `tick` 同一事件。不可在 IRQ 读取旧缓冲时用当前 tick 重新标注。捕获不到同一事件证据时标 sample_valid=false 或保留真实来源使轴进入 FOC_FAULT_TIME。同步传感器延迟与实际采样相位需示波器/逻辑分析仪验证；当前仅 mock 反例通过。
