# 02 实战 — ST MCSDK 架构与开发流程

## 1. ST MCSDK 是什么

ST Motor Control Software Development Kit（当前版本 6.x）是 ST 官方提供的完整电机控制软件开发套件，包含：

- **MC SDK 库**：FOC 核心算法 + HAL 驱动 + 中间件
- **Motor Control Workbench**：图形化配置工具（生成工程代码）
- **Motor Pilot**：实时调参工具（虚拟示波器）
- **Motor Profiler**：自动测量电机参数工具

> 你资料里的 `Foc/7.STM32 FOC/` 包含 V3.2 和 V4.0 的培训材料和 SDK，`elur/基础入门篇ST MCSDK代码/` 是 V5.Y.4 的示例工程。当前最新版已经是 6.x，架构有了重大升级，但核心原理一致。

---

## 2. MCSDK 软件架构详解

### 2.1 分层结构

```
┌────────────────────────────────────────────────┐
│          用户应用层                              │
│  - 自定义通信协议                                │
│  - 故障处理与系统管理                            │
│  - 应用逻辑                                     │
├────────────────────────────────────────────────┤
│         Motor Control API (MC API)              │
│  MC_StartMotor(), MC_StopMotor()               │
│  MC_ProgramSpeedRamp(), MC_SetCurrentReference()│
│  MC_GetSpeed(), MC_GetCurrent(), MCI_GetFault() │
├────────────────────────────────────────────────┤
│        Motor Control Protocol (MCP)             │
│  - 串口/USB/CAN 通信协议                        │
│  - 寄存器访问（类似 Modbus）                     │
├────────────────────────────────────────────────┤
│        Motor Control Core (MC Core)             │
│  ├─ PWM Generation (6-step/SVPWM)              │
│  ├─ Current Loop (PI + decoupling)             │
│  ├─ Speed/Position Loop (PI + feedforward)     │
│  ├─ Observer (SMO, HFI, Encoder)               │
│  ├─ MTPA / Field Weakening                     │
│  └─ Protections (Overcurrent, Overvoltage, …)   │
├────────────────────────────────────────────────┤
│    Hardware Abstraction Layer (电机驱动)         │
│  R3_1_PWMCurrFdbk （电流检测+ PWM 驱动）       │
│  R3_1_EncoderAlign （编码器校准）               │
│  BusVoltageSensor, TemperatureSensor ...        │
├────────────────────────────────────────────────┤
│        STM32 HAL / LL Drivers                   │
└────────────────────────────────────────────────┘
```

### 2.2 核心数据结构

MC API 面向**多电机**设计。每个电机由一个 `MCI_Handle_t` 句柄管理：

```c
typedef struct {
    p_Handle_t       _p_RAW;       // PWM + 电流采样驱动
    p_Handle_t       _p_SPD;       // 速度/位置反馈
    Ramp_Handle_t    ramp;         // 速度斜坡发生器
    PID_Handle_t     PIDIq, PIDId; // 电流环 PI
    PID_Handle_t     PIDSpeed;     // 速度环 PI
    PID_Handle_t     PIDFlux;      // 弱磁环 PI
    Observer_Handle_t observer;    // 观测器
    MCI_State_t      state;        // IDLE, START, RUN, STOP, FAULT
    MCI_Fault_t      fault;        // 故障码
} MCI_Handle_t;
```

### 2.3 关键文件结构（MCSDK 生成的工程）

```
Project/
├── Core/
│   ├── Inc/
│   │   ├── main.h
│   │   ├── mc_config.h           ← FOC 参数配置（自动生成）
│   │   ├── parameters_conversion.h ← 参数定标
│   │   └── pmsm_motor_parameters.h ← 电机参数
│   └── Src/
│       ├── main.c                 ← 用户主程序入口
│       └── stm32g4xx_mc_it.c     ← 电机控制中断
├── MCSDK/                         ← MCSDK 库文件（只读，不修改）
│   └── MotorControl/
│       ├── mc_api.c              ← 用户 API 实现
│       ├── mc_tasks.c            ← 控制循环任务
│       ├── mc_math.c             ← 数学运算（含 CORDIC）
│       ├── pwm_curr_fdbk.c       ← PWM + 电流反馈驱动
│       ├── speed_pos_fdbk.c      ← 速度/位置反馈
│       └── r3_1_fault.c          ← 故障检测
└── Drivers/                       ← HAL 库
```

---

## 3. 开发流程

### Step 1：用 Motor Profiler 自动测量电机参数

```
连接 ST-LINK → 打开 Motor Profiler → 选择评估板型号
→ 输入电机极对数 → 点击"Profile" → 自动测量
→ 输出参数：Rs, Ld, Lq, BEMF constant (Ke), 惯量 J, 摩擦系数，额定电流/速度
```

Motor Profiler 的工作过程：
1. 注入高频信号测 Rs、Ld、Lq
2. 开环旋转电机测 BEMF 常数
3. 加速/减速测试惯量和摩擦
4. 自动保存为 `.json` 参数文件

### Step 2：用 Motor Control Workbench 配置工程

```
新建工程 → 选择 MCU（STM32G474）→ 选择评估板或自定义板
→ 导入 Motor Profiler 的 JSON 参数文件
→ 配置控制模式（转矩/速度/位置）
→ 配置反馈方式（编码器/霍尔/无传感器）
→ 配置保护阈值（过流、过压、过温）
→ 点击"Generate Code"生成完整工程
```

Workbench 的关键配置项：

| 类别 | 配置项 | 典型值 |
|------|--------|--------|
| 控制 | PWM 频率 | 16 kHz（默认）/ 20 kHz（高性能） |
| 控制 | 电流环带宽 | 1000~2000 rad/s |
| 控制 | 速度环带宽 | 100~300 rad/s |
| 反馈 | 编码器线数 | 2500 PPR（典型） |
| 反馈 | 速度计算方式 | M/T 法 |
| 保护 | 过流阈值 | 额定电流 × 2 |
| 保护 | 过压阈值 | 母线额定电压 × 1.3 |
| 保护 | 过温阈值 | 100°C |

### Step 3：编译和烧录

```bash
# STM32CubeIDE (GCC)
make -j8

# Keil MDK
# 直接打开 .uvprojx 编译
```

### Step 4：用 Motor Pilot 调参

```
连接 ST-LINK → 打开 Motor Pilot → 连接设备
→ 发送 Start Motor 命令 → 观察电流/速度/位置波形
→ 实时修改 PI 参数 → 观察阶跃响应
→ 保存最佳参数 → 回写到 Workbench 工程
```

---

## 4. 如何在 MCSDK 基础上扩展功能

### 4.1 添加自定义通信协议

在 `main.c` 的主循环中添加：

```c
while (1) {
    // MCSDK 自带通信处理
    MCP_ProcessCommand();

    // 你的自定义 CANopen 协议（使用 FDCAN）
    canopen_process();

    // 你的自定义 Modbus 协议（使用 UART）
    modbus_poll();
}
```

### 4.2 添加自定义控制功能

在 MCSDK 的**控制任务回调**中插入：

```c
// 在 mc_tasks.c 的电流环执行之后：
void MC_RunMotorControlTasks(void) {
    // MCSDK 自带 FOC
    FOC_CurrController();   // 电流环
    FOC_FluxController();   // 弱磁

    // === 你的扩展 ===
    my_notch_filter_apply();      // 陷波滤波器
    my_cogging_compensation();    // 齿槽转矩补偿
    my_torque_observer_update();  // 力矩观测器
    // === 扩展结束 ===
}
```

### 4.3 读取内部变量

MCSDK 通过 Motor Control Protocol (MCP) 暴露了大量的内部寄存器，你可以直接读取：

```c
// 读速度
int16_t speed_rpm = MCI_GetAverageSpeedMotor01();

// 读电流
int16_t iq = MCI_GetIqMotor01();
int16_t id = MCI_GetIdMotor01();

// 读母线电压
int16_t vbus = MCI_GetBusVoltage();

// 读故障码
uint16_t fault = MCI_GetFaultMotor01();
```

### 4.4 添加编码器

MCSDK 已内置正交编码器、Hall 传感器支持。对于**绝对式编码器**（BiSS/SSI/SPI），需要：

1. 自己写 SPI 通信驱动，读取编码器位置
2. 实现 `GetAngle()` 回调函数，将绝对位置填入 MCSDK 的反馈结构
3. 在 Workbench 中将反馈方式设为"External"或通过 API 覆盖

---

## 5. 参考你的资料

| 资料 | 内容 | 用途 |
|------|------|------|
| `elur/基础入门篇ST MCSDK代码/` | 8 个完整的 MCSDK 5.Y.4 示例工程 | **最直接的入门参考** |
| `Foc/7.STM32 FOC/基于STM32的PMSM_FOC软件库培训_1~4.pdf` | ST 官方培训 PPT（4 套） | MCSDK 架构与使用 |
| `Foc/7.STM32 FOC/stsw-stm32100(FOC V4.0).zip` | ST FOC SDK 4.0 完整库 | 参考旧版 API |
| `elur/FOC相关书记及论文/MC_SDK_5_4Training_201911.pdf` | MCSDK 5.4 培训（12 MB） | 培训教材 |
| `elur/STM32G4电机开发套件用户手册/` | G4 开发套件手册 | 全流程指导 |
