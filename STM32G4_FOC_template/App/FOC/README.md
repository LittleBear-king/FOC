# FOC 固件目录说明

本目录按“通用算法层、FOC 功能模块、顶层编排、平台适配”拆分。FOC 算法代码不直接包含 STM32 HAL，迁移到其他芯片时只需要替换 `App/Platform` 适配层并提供产品参数。

## 目录结构

```text
App/
├─ Common/
│  ├─ Inc/                         通用数学、PI、滤波器、斜坡
│  └─ Src/
├─ FOC/
│  ├─ Inc/                         稳定公共 API：foc.h、motor、types、port
│  ├─ Config/                      编译配置、产品参数对象和模板默认值
│  ├─ Math/                        Clarke/Park/反 Park 等 FOC 专用数学
│  ├─ Runtime/                     单轴顶层控制流程编排
│  ├─ Control/
│  │  ├─ Inc/
│  │  └─ Src/                      电流/速度/位置环、轨迹、调制、转矩策略
│  ├─ Observer/
│  │  ├─ Inc/
│  │  └─ Src/                      Flux+PLL、SMO/MRAS/HFI 统一接口
│  ├─ Startup/
│  │  ├─ Inc/
│  │  └─ Src/                      校准、对齐、强拖、平滑切换状态机
│  ├─ CurrentSense/
│  │  ├─ Inc/
│  │  └─ Src/                      ADC 零漂、2/3 电阻重构、有效性检测
│  ├─ Sensor/
│  │  ├─ Inc/
│  │  └─ Src/                      霍尔状态、方向、速度和超时处理
│  ├─ Safety/
│  │  ├─ Inc/
│  │  └─ Src/                      故障去抖/锁存、I²t、温度保护接口
│  ├─ Calibration/                 参数辨识和在线整定数值算法
│  └─ MultiAxis/                   双轴同步修正算法
└─ Platform/
   └─ STM32G4/
      ├─ Inc/
      └─ Src/                      ADC/PWM/COMP/霍尔捕获等 HAL 适配
```

应用层优先包含 `Inc/foc.h`。需要独立使用某个算法时，直接包含对应模块头文件，
例如 `foc_control.h`、`foc_observer.h`、`foc_startup.h` 或 `foc_current_sense.h`。
根 `Inc` 不再保存相对路径跳转头，避免同名头文件和 include 顺序产生隐式依赖。

## 已吸纳算法

- 电流控制：Clarke/Park、dq PI、交叉耦合前馈、电压矢量限幅、抗积分饱和。
- 级联控制：速度 PI、位置 PI/P、速度斜坡、梯形位置轨迹。
- 调制：正弦 PWM、SVPWM、DPWM_MIN、DPWM_MAX、基于相电流符号的死区补偿。
- 转矩策略：`Id=0`、MTPA、弱磁、MTPA + 弱磁组合。
- 观测器：开环、磁链 + PLL、SMO、MRAS 扩展骨架、HFI 注入输出框架。
- 稳定启动：母线等待、ADC 零漂校准、对齐电流软爬升、IF 强拖、观测器锁定确认、最短角度路径平滑切换。
- 电流采样：2/3 电阻拓扑、ADC 饱和检测、零漂合理性检查、三相电流和检查、可选低通滤波；1-shunt 会明确报 unsupported。
- 传感器：霍尔状态映射、相邻扇区方向判定、边沿测速和陈旧速度清零。
- 安全：硬件 Break 汇入、软件过流、母线去抖、温度接口、I²t 热模型和统一故障锁存。
- 工具算法：参数辨识骨架、继电反馈 PID 自整定、双电机主从同步控制。

## 算法选择

主要选择项集中在 `Inc/foc_config.h`：

- `FOC_CFG_FEEDBACK_SOURCE`：霍尔、编码器或无感。
- `FOC_CFG_OBSERVER_TYPE`：Flux+PLL、SMO、MRAS、HFI 等。
- `FOC_CFG_CURRENT_SENSE_TOPOLOGY`：1/2/3 电阻采样。
- `FOC_CFG_TORQUE_STRATEGY`：Iq-only、MTPA、弱磁或组合。
- `FOC_CFG_MODULATION_TYPE`：正弦 PWM、SVPWM 或 DPWM。
- `FOC_CFG_DEADTIME_COMP_VOLTAGE_V`：死区补偿电压，0 表示关闭。

## 成熟度说明

- 可作为首板调试基础：霍尔反馈、三电阻采样、SVPWM、电流环、速度环、对齐和带霍尔闭环。
- 需要结合电机参数和示波器实测整定：磁链观测器、SMO、MTPA、弱磁、死区补偿。
- 当前为扩展骨架，不能直接作为量产无感算法/采样算法：MRAS 自适应律、HFI 解调和极性辨识、单电阻扇区重构。
- 尚未形成完整产品链：编码器驱动、Flash/NVM、CANopen、RTOS 调度、POST/故障日志、SIL/单元测试。

## 迁移原则

迁移到其他 MCU 时保留整个 `Common` 和 `FOC`。重新实现 `foc_port_t` 回调及 `Platform/<MCU>`，再提供该产品的 `foc_motor_config_t` 即可。依赖方向必须保持为 `Common -> FOC 功能模块 -> Runtime -> Platform/Application`，禁止 FOC 功能模块直接包含 HAL 头文件。

完整建设状态见 [BUILD_STATUS.md](BUILD_STATUS.md)。

运行时数据流和控制流见 [FLOW.md](FLOW.md)。

调制层 `SVPWM = min-max 零序注入` 的公式推导见 [SVPWM_DERIVATION.md](SVPWM_DERIVATION.md)。
