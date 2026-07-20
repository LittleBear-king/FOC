# 新硬件与新平台移植指南

## 1. 移植边界

可直接复用的核心代码位于 `Odriver/MotorControl`。新平台需要重新确认：

- PWM 和栅极驱动
- 三相电流 ADC 和模拟增益
- 母线/温度/普通模拟量
- 编码器、Hall、Index 和绝对值 SPI
- GPIO、时间、临界区和线程
- Flash NVM 和链接脚本
- CANopen FDCAN 适配

不要把 HAL、FreeRTOS、CANopen 或具体外设句柄引入 MotorControl。

## 2. 实施顺序

### 阶段 A：建立最小系统

确认时钟、HAL、FreeRTOS、GPIO、调试输出和链接脚本。先能启动，不连接功率级。

### 阶段 B：接入功率级

实现 PWM 输出、互补输出、死区、Break、栅极使能和安全停机。验证软件 `is_armed_` 与真实硬件输出一致。

### 阶段 C：接入电流采样

确认 ADC 触发点、注入序列、OPAMP 增益、采样中点和三相顺序。无母线时记录 raw offset，已知小电流下验证比例和方向。

### 阶段 D：闭合采样控制链

把 PWM 更新、ADC injected、TIM update、控制 IRQ 和 CCR 更新串起来。确认每个周期的时间预算，验证 `ERROR_BAD_TIMING`、`ERROR_TIMER_UPDATE_MISSED` 和 `ERROR_CONTROL_DEADLINE_MISSED` 路径。

### 阶段 E：接入编码器

依次验证原始计数、方向、Index、Hall 状态、绝对值 SPI、位置 PLL 和速度估计。校准失败时优先查看 `ERROR_NO_RESPONSE`、`ERROR_ILLEGAL_HALL_STATE` 和 `ERROR_CPR_POLEPAIRS_MISMATCH`。

### 阶段 F：电机校准与闭环

低电流完成相电阻、相电感、编码器方向/偏置校准；先开环和电流环，再启用速度/位置环。控制器增益必须结合实际控制频率和机械负载重新验证。

### 阶段 G：存储与通信

完成 Flash 双槽保存/加载验证后，再接入 CANopen。通信任务只修改命令和读取状态，不进入快速电流环。

## 3. 平台实现清单

| 模块 | 必须提供的能力 |
|---|---|
| PWM/电机 | 设置 CCR、启动/停止 PWM、栅极初始化、故障读取 |
| 电流采样 | ADC 原始值、有效范围、零偏、单位换算 |
| 编码器 | 增量/Hall/Index/绝对值读数和异步回调 |
| 时间/RTOS | 单调时间、延时、线程、信号、临界区 |
| GPIO | 输入、输出、边沿订阅和复用配置 |
| 制动 | 机械制动、制动电阻使能和安全关闭 |
| 存储 | 擦除、写入、校验、掉电后选择最新有效槽 |
| 通信 | CAN 初始化、收发、过滤器和协议调度 |

## 4. 兼容性验收

- MotorControl 不包含 HAL、FreeRTOS、FDCAN、CANopen 或具体板级头文件。
- PWM、ADC 触发和控制周期的单位明确且来自同一配置。
- 任何硬件故障都会关闭 PWM，并能在诊断对象中看到错误。
- 编码器方向和 CPR 与电机极对数匹配。
- NVM 区域与链接脚本不重叠。
- CANopen 命令、状态、错误和复位行为有端到端测试。
- 构建通过：`cmake --preset Debug`、`cmake --build Build/Debug --parallel`。

## 5. 当前平台参考

当前 STM32G4 的装配和硬件入口：

- `Odriver/Platform/application.cpp`
- `Odriver/Platform/stm32g431.cpp/.hpp`
- `Odriver/Platform/product_config.h`
- `Odriver/Platform/CANopen/`
- `Odriver/Drivers/STM32/`
- `Core/Src/` 和 `Core/Inc/`
