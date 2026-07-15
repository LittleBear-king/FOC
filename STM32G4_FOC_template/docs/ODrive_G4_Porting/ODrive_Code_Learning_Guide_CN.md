# ODrive STM32G4 代码学习指南

## 1. 学习目标与路线

本文按照固件的实际执行顺序，帮助初次接触本工程的开发者理解代码。

推荐路线：

```text
1. main()：系统如何启动
2. rtos_main()：控制模块如何初始化
3. TIM1/ADC 中断：控制周期如何产生
4. ODrive::control_loop_cb()：一拍控制环做什么
5. Axis：状态机如何进入闭环
6. Controller：位置、速度、转矩控制
7. Motor：转矩如何转换为 Id/Iq
8. FOC：Id/Iq 如何转换为三相 PWM
9. Encoder：KTH7824 如何生成电角度
10. CANopen：控制字如何触发 Axis
```

需要始终区分三种执行上下文：

```text
启动上下文：main()、rtos_main()
线程上下文：Axis 状态机线程、CANopen 线程
中断上下文：TIM1、ADC、ControlLoop_IRQHandler
```

---

## 2. STM32 如何进入 main

MCU 上电后不会直接执行 C++ 的 `main()`，基本过程为：

```text
上电或复位
    ↓
startup_stm32g431xx.s
    ↓
Reset_Handler
    ↓
SystemInit()
    ↓
复制 .data 到 RAM
清零 .bss
执行 C++ 全局对象构造
    ↓
main()
```

启动文件：

```text
startup_stm32g431xx.s
```

进入 `main()` 前，下面这些全局对象已经构造：

```cpp
ODrive odrv{};
ConfigManager config_manager;

Motor motors[AXIS_COUNT];
Encoder encoders[AXIS_COUNT];
std::array<Axis, AXIS_COUNT> axes;
```

它们不是在 `main()` 中通过 `new` 创建的。

---

## 3. 当前真正运行的 main

`Core/Src/main.c` 当前主要保留：

```cpp
SystemClock_Config();
HAL_TIM_PeriodElapsedCallback();
Error_Handler();
```

完整固件真正使用的入口位于：

```text
Odriver/Port/Application/product_main.cpp
```

文件开头：

```cpp
#ifndef ODRIVE_USE_FULL_MAIN
#define ODRIVE_USE_FULL_MAIN 1
#endif
```

因为 `ODRIVE_USE_FULL_MAIN` 为 `1`，实际使用的是完整 ODrive 启动分支。

入口声明：

```cpp
extern "C" int main(void)
```

`extern "C"` 禁止 C++ 名字修饰，让启动代码能通过符号 `main` 找到它。函数内部仍然可以使用 C++。

---

## 4. main 总体流程

```text
main()
 ├─ 读取 MCU UID，生成设备序列号
 ├─ system_init()
 ├─ 从 Flash NVM 加载配置
 ├─ 应用配置或恢复默认配置
 ├─ board_init()
 ├─ 根据产品配置重新初始化 GPIO
 ├─ 创建 rtos_main 线程
 └─ osKernelStart()
```

电机、编码器和 CANopen 的主要初始化在 RTOS 启动后的 `rtos_main()` 中进行。

---

## 5. 读取 MCU UID

```cpp
uint32_t uuid0 = *(uint32_t *)(UID_BASE + 0);
uint32_t uuid1 = *(uint32_t *)(UID_BASE + 4);
uint32_t uuid2 = *(uint32_t *)(UID_BASE + 8);
```

三个 UID 字段被组合为：

```cpp
serial_number
serial_number_str
```

它们可用于：

- CANopen 设备身份；
- Bootloader 设备识别；
- 上位机区分多个设备；
- 产品追踪。

调试器中可观察：

```cpp
serial_number
serial_number_str
```

---

## 6. system_init

`main()` 调用：

```cpp
system_init();
```

定义于：

```text
Odriver/Port/Board/board.cpp
```

主要内容：

```cpp
void system_init(void)
{
    HAL_Init();
    SystemClock_Config();
    enable_cycle_counter();
}
```

### 6.1 HAL_Init

负责建立 HAL 基础环境、中断优先级分组和 HAL 时间基准。后续 `HAL_GetTick()` 依赖该初始化。

### 6.2 SystemClock_Config

定义于：

```text
Core/Src/main.c
```

负责配置 HSI、PLL、CPU、AHB、APB、ADC、FDCAN 和 UART 等时钟。

控制算法的时间常数必须与真实定时器频率一致，否则会影响：

- 电流环 PI；
- 编码器 PLL；
- 速度估计；
- 开环扫描速度；
- 控制周期超时检测。

### 6.3 enable_cycle_counter

启用 Cortex-M4 的 DWT 周期计数器：

```cpp
DWT->CYCCNT
```

可用于测量控制环、SPI 和其他关键函数的执行周期。

---

## 7. NVM 配置加载

首先尝试当前 v2 配置：

```cpp
bool success = config_manager.start_load()
        && config_read_all()
        && config_manager.finish_load(&config_size);
```

三个步骤分别负责：

```text
start_load()
    初始化 NVM 读取状态和 CRC

config_read_all()
    按固定顺序读取系统、编码器、控制器、电机和 Axis 配置

finish_load()
    读取末尾 CRC，验证整个配置块
```

这是短路与表达式。只要前一步失败，后一步就不会执行。

### 7.1 旧版 v1 兼容

如果 v2 加载失败，程序尝试：

```cpp
config_manager.start_load(legacy_config_version)
config_read_legacy_v1(&legacy_board)
config_manager.finish_load(&config_size)
```

成功后恢复旧配置，并尝试保存为 v2。

### 7.2 配置状态变量

调试器中观察：

```cpp
odrive_config_load_status
```

含义：

```text
1：v2 配置加载成功
2：v1 配置加载成功并迁移为 v2
3：v1 配置加载成功，但迁移保存失败
4：没有有效配置，使用默认值
```

---

## 8. config_apply_all

读取配置后还必须执行：

```cpp
config_apply_all();
```

配置读取只是恢复结构体数据；配置应用会执行运行时处理：

```text
Encoder
    更新 PLL 增益和校准状态

Controller
    检查控制模式和输入模式

Motor
    更新电流环 PI 增益和预校准状态

Thermistor
    将逻辑 GPIO 转换为 ADC 通道

Axis
    更新 GPIO 和看门狗配置
```

配置无效时执行：

```cpp
config_clear_all();
config_apply_all();
```

默认 KTH7824 配置包括：

```cpp
encoders[0].config_.mode = Encoder::MODE_SPI_ABS_KTH7824;
encoders[0].config_.cpr = 65536;
encoders[0].config_.direction = 0;
encoders[0].config_.pre_calibrated = false;
```

因此 NVM 丢失后需要重新进行编码器偏置校准。

---

## 9. board_init

配置完成后调用：

```cpp
if (!board_init()) {
    for (;;);
}
```

定义于：

```text
Odriver/Port/Board/board.cpp
```

主要初始化：

| 外设 | 当前用途 |
|---|---|
| ADC1/ADC2 | 三相电流和母线电压采样 |
| OPAMP1/2/3 | 低侧电流采样放大 |
| TIM1 | 三相互补 PWM 和控制时序 |
| TIM4 | Hall 或增量编码器相关功能 |
| SPI3 | KTH7824 绝对编码器 |
| FDCAN1 | CANopen |
| COMP1 | 硬件比较保护 |
| DAC1/DAC3 | 比较器阈值或保护参考 |
| USART3 | 调试输出 |

随后还会执行 OPAMP 自校准、OPAMP 启动和 ADC 校准。

任意关键初始化失败都会让系统进入永久安全停机循环。

---

## 10. GPIO 二次配置

`board_init()` 先执行 CubeMX 生成的 `MX_GPIO_Init()`，随后 `main()` 根据 ODrive 产品配置重新设置逻辑 GPIO。

支持模式包括：

```text
DIGITAL、ANALOG_IN、UART、CAN、I2C、PWM、ENC、MECH_BRAKE、STATUS
```

流程：

```text
CubeMX 基础初始化
        ↓
ODrive 按产品配置重新分配 GPIO 功能
```

对于引脚固定的最终产品，这套动态配置能力未来可以继续评估和裁剪。

---

## 11. 创建 RTOS 启动线程

硬件初始化完成后创建：

```cpp
const osThreadDef_t default_task_definition = {
    const_cast<char*>("defaultTask"),
    rtos_main,
    osPriorityNormal,
    0,
    stack_size_default_task / sizeof(StackType_t)
};

defaultTaskHandle =
    osThreadCreate(&default_task_definition, nullptr);
```

当前启动线程栈大小为 2048 字节。

然后调用：

```cpp
osKernelStart();
```

FreeRTOS 调度器启动后，`rtos_main()` 开始执行。正常情况下 `osKernelStart()` 不会返回。

---

## 12. rtos_main 总体流程

```text
rtos_main()
 ├─ 初始化绝对编码器片选
 ├─ Motor::setup()
 ├─ Encoder::setup()
 ├─ 连接控制模块数据端口
 ├─ start_adc_pwm()
 ├─ 等待电流采样和零偏校准稳定
 ├─ 启动 Axis 状态机线程
 ├─ 标记 fully_booted
 ├─ 启动 CANopen
 └─ 删除启动线程自身
```

---

## 13. Motor::setup

```cpp
axis.motor_.setup();
```

负责：

- 更新热敏电阻；
- 配置电流采样等效增益；
- 计算 ADC 到安培的比例；
- 计算最大允许相电流；
- 初始化栅极驱动状态。

它只完成运行准备，不会让电机开始转动。

---

## 14. Encoder::setup

```cpp
axis.encoder_.setup();
```

负责：

- 将配置模式写入运行时 `mode_`；
- 启动增量编码器定时器；
- 配置绝对编码器 SPI；
- 初始化 KTH7824；
- 初始化片选和 Index 功能。

当前正常状态：

```cpp
encoders[0].mode_ == Encoder::MODE_SPI_ABS_KTH7824
encoders[0].kth7824_initialized_ == true
```

---

## 15. start_adc_pwm

定义于：

```text
Odriver/Port/Board/motor_control_peripherals_stm32g4.cpp
```

主要步骤：

```text
1. 确保所有 Motor 处于 disarm
2. 三相 PWM 比较值设置到周期中点
3. 启动 TIM1 CH1/CH2/CH3
4. 启动 TIM1 CH1N/CH2N/CH3N
5. 等待外设稳定
6. 启动 ADC 注入转换
7. 启动 TIM1 更新中断
8. 根据配置启动制动电阻
```

从此处开始，ADC、TIM1 和控制中断持续运行。即使 Axis 处于 IDLE，控制时序也在工作，只是功率输出未 armed。

---

## 16. 等待电流采样稳定

`rtos_main()` 最多等待约两秒，直到：

```cpp
motor.current_meas_.has_value()
```

变为 `true`。

这通常说明：

- ADC 注入采样正在运行；
- 电流零偏校准已经稳定；
- 电流数据可用于控制和保护。

---

## 17. 启动 Axis 状态机线程

```cpp
axes[i].start_thread();
```

每个 Axis 拥有一个状态机线程，负责：

```text
IDLE
MOTOR_CALIBRATION
ENCODER_OFFSET_CALIBRATION
CLOSED_LOOP_CONTROL
LOCKIN_SPIN
HOMING
```

外部通常只写：

```cpp
axis.requested_state_
```

Axis 线程消费请求并执行实际状态转换。

---

## 18. 启动 CANopen

```cpp
odrive_canopen_node_start();
```

CANopen 线程开始处理：

- NMT 和心跳；
- RPDO、TPDO 和 SDO；
- CiA 402 控制字；
- 目标位置、速度和转矩；
- 实际位置、速度和状态反馈。

CANopen 不直接计算 PWM，它只更新控制目标和 Axis 状态请求。

---

## 19. 删除启动线程

初始化完成后：

```cpp
vTaskDelete((TaskHandle_t)defaultTaskHandle);
```

`rtos_main()` 只负责启动系统，不需要永久运行。删除后可释放其线程栈。

系统主要剩下：

```text
Axis 状态机线程
CANopen 线程
FreeRTOS 内部线程
TIM1/ADC 硬件中断
```

---

## 20. 启动后的三条执行线

### 20.1 TIM1/ADC 中断

高频执行 ADC 采样、编码器采样、FOC、PWM 更新和实时保护。

### 20.2 Axis 状态机线程

执行 IDLE、校准、闭环、Homing 和 Lock-in Spin 等状态管理。

### 20.3 CANopen 线程

接收控制命令、更新目标值、请求 Axis 状态并发送反馈。

三者关系：

```text
CANopen 线程
    ↓ 写 requested_state_ 和目标值
Axis 状态机线程
    ↓ arm Motor，连接控制数据流
TIM1 控制中断
    ↓ 高频执行 FOC
TIM1 PWM
    ↓
功率级和电机
```

---

## 21. 第一次断点调试建议

建议断点：

```text
main
system_init
board_init
rtos_main
start_adc_pwm
Axis::start_thread
```

暂时不要在以下高频函数设置普通断点：

```text
odrive_tim1_update_irqhandler
ControlLoop_IRQHandler
ODrive::control_loop_cb
Motor::current_meas_cb
Motor::pwm_update_cb
```

这些函数每秒执行数千次，断点会破坏控制时序，并可能触发：

```cpp
ERROR_CONTROL_DEADLINE_MISSED
ERROR_TIMER_UPDATE_MISSED
ERROR_BAD_TIMING
```

### main 阶段

```cpp
odrive_config_load_status
odrv.user_config_loaded_
odrv.config_
```

### rtos_main 阶段

```cpp
motors[0].is_calibrated_
encoders[0].mode_
encoders[0].kth7824_initialized_
motors[0].current_meas_
```

### 启动完成后

```cpp
odrv.system_stats_.fully_booted
axes[0].thread_id_valid_
axes[0].current_state_
odrv_canopen_status
```

正常结果：

```text
fully_booted        = true
thread_id_valid_    = true
current_state_      = AXIS_STATE_IDLE
odrv_canopen_status = RUNNING
```

---

## 22. 下一章：控制中断链

下一步从 `start_adc_pwm()` 继续追踪：

```text
start_adc_pwm()
    ↓
start_timers()
    ↓
TIM1 更新中断
    ↓
ODrive::sampling_cb()
    ↓
ControlLoop_IRQHandler
    ↓
Motor::current_meas_cb()
    ↓
ODrive::control_loop_cb()
    ↓
Motor::pwm_update_cb()
```

下一章将解释：

- 中心对齐 PWM 的工作方式；
- ADC 为什么需要两个采样时刻；
- 电流在 PWM 周期的哪个位置采样；
- 一拍 FOC 从哪里开始、在哪里结束；
- `ERROR_CONTROL_DEADLINE_MISSED` 如何产生；
- 三相 CCR 最终在哪里写入 TIM1。

