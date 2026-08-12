# AT32M412 移植说明（分支 port/at32m412）

将 `Odriver`（ODrive 风格 FOC）算法移植到雅特力 **AT32M412-LV-Motor-EV V1.0**
评估板（芯片 AT32M412CBT7）。本分支保留 STM32G4 平台不变，二者共用
`Odriver/MotorControl` 算法与 `Middlewares/Third_Party/FreeRTOS`。

## 1. 硬件差异

| 项目 | STM32G4 板 | AT32M412-LV-Motor-EV |
|---|---|---|
| MCU | STM32G431 | AT32M412CBT7（Cortex-M4F） |
| RAM | 32 KB | **16 KB** |
| Flash | 128 KB（应用区 112 KB） | 128 KB |
| 系统时钟 | 170 MHz | 180 MHz |
| 控制定时器 | TIM1（160MHz，8000 ticks，RCR=2） | TMR1（180MHz，9000 ticks，RCR=2） |
| 电流环频率 | ≈3333 Hz | ≈3333 Hz（与 G4 保持一致） |
| PWM | 3 采样电阻 + OPAMP | **TWO_SHUNT (U/V) + MOSFET RDS(ON)** |
| 过流保护 | COMP + TIM1 Break | CMP1 + DAC1 阈值 → TMR1 Break |
| 编码器 | KTH7824（SPI3, CS=PB9） | KTH7824（**SPI2**, CS=PA15, PB13/14/15） |
| 调试串口 | USART3 | USART1（PB6 TX / PB7 RX） |
| 通信 | FDCAN（CANopen） | CAN1（阶段 G） |
| LED | 板载 | ERROR=PC14，STATUS1=PC15（低有效） |

## 2. 当前状态（阶段 A-F）

### 已完成

- **分支**：`port/at32m412`（基于 `odriver`）
- **固件库 vendor**：`ThirdParty/AT32/FirmwareLibrary` + `BSP`（见 ThirdParty/AT32/README.md）
- **平台实现**：`Odriver/Platform/at32m412.hpp/.cpp`
  - 系统时钟 180MHz（复用 BSP `system_clock_config`）
  - GPIO（基础映射 + `gpio_configure`/`gpio_write` 平台接口）
  - PWM：TMR1 中心对齐 + 互补输出 + 400ns 死区 + CMP1 Break
  - 电流采样：ADC1/ADC2 注入（TWO_SHUNT U/V），C 相重构 C=-(A+B)
  - KTH7824：SPI2（模式3，16 位帧，分频 32），CS=PA15
  - 时间/临界区/线程（FreeRTOS + TMR10 1MHz 微秒时基）
  - 调试串口 USART1 + `at32_debug_printf`
  - 过流：CMP1 + DAC1（50A 阈值）→ TMR1 Break ISR
- **阶段 D（控制链闭合）**：
  - `TMR1_OVF_TMR10_IRQHandler`（优先级 2）= 采样 ISR：`odrv.sampling_cb()` →
    软件触发控制环
  - `TMR1_CH_IRQHandler`（优先级 3）= 控制环 ISR：电流读取 →
    `do_fast_checks` → `current_meas_cb` → `control_loop_cb` → `dc_calib_cb` →
    `pwm_update_cb`，含 `ERROR_BAD_TIMING` / `ERROR_TIMER_UPDATE_MISSED` /
    `ERROR_CONTROL_DEADLINE_MISSED` 路径
  - `at32_main.cpp` 移植完整 `ODrive::sampling_cb` / `control_loop_cb` /
    `axis_by_index`，`rtos_main` 对齐 STM32 装配流程（等待电流有效 → 启动轴线程）
- **阶段 E（编码器）**：
  - KTH7824 SPI2 同步读取（KTH7824 模式使用 `encoder_kth7824_read`，无需异步 SPI）
  - 增量编码器 TMR3（PB4/PB5）
  - Index：EXINT3（PB3）边沿回调 + `encoder_index_subscribe/unsubscribe`
  - Hall：PB4/PB5/PB3 三线读取
- **阶段 F（电机校准 + 闭环，已上板验证）**：
  - 调试串口命令接口：`Odriver/Platform/at32_main.cpp` 中 `process_uart_command`，
    启动打印帮助；`c/C`=电机标定(R+L)、`f/F`=完整标定(+编码器偏置)、
    `v/V`=闭环速度控制（2 turn/s 带载测试）、`s/S`=状态遥测（非侵入，不 halt）、
    `d/D`=IDLE 停止、`i/I`=清除错误
  - `c` 命令验证：电机 R/L 标定通过（R=0.2563Ω，L=85.3µH，`is_calibrated_=true`）
  - `f` 命令验证：编码器零位标定通过（KTH7824 `is_ready_=true`）
  - `v` 命令验证：闭环速度控制 2 turn/s 正常运行，`vel_estimate≈+2.0`（目标一致）、
    `Iq≈1.5A`（限幅 5A 的 30%）、`tq≈0.9Nm`、无错误
  - **电感标定修复**：`InductanceMeasurementControlLaw::get_inductance()` 对 `deltaI_`
    取绝对值。deltaI_ 符号取决于电流采样极性（ODrive 原版按"正电压→负测得电流"
    取 -sign）；本板为"正电压→正电流"，原代码导致 L 恒负、报
    `ERROR_PHASE_INDUCTANCE_OUT_OF_RANGE`
  - **速度环修复（PLL 增益未初始化）**：AT32 启动流程此前从不调用
    `Encoder::apply_config()` → `pll_kp_/pll_ki_=0` → `vel_estimate_` 恒为 0 →
    速度环失明推满力矩、电机失控快转。修复：`at32_main.cpp` 新增
    `config_apply_all()`（镜像 STM32 流程），在 `setup()` 后调用
  - **电角度 180° 反相修复**：闭环正力矩曾导致电机反方向加速跑飞。电流环在反相
    dq 系中仍稳定调节但真实 Iq 反号 → 转矩反向。修复：`Encoder::Config_t` 新增
    `phase_offset_flip_180` 配置项（默认 false），AT32 配置开启后相位加 π
    （纯旋转，不影响电流环稳定性与 `phase_vel_`）——平台相关，不影响 G4
- **骨架主程序**：`Odriver/Platform/at32_main.cpp`
  - 硬件 Bring-up + 轴状态机线程 + 串口周期报告（计数/电流/母线电压）+ LED
- **构建**：`cmake/at32/CMakeLists.txt` + 预设 `Debug-AT32` / `Release-AT32`
- **最小重构（共享代码）**：
  - `application.hpp` 改为通过 `board_config.hpp` 选择板卡头文件（平台中立化）
  - GPIO 初始化循环从 `application.cpp` 抽到 `motorcontrol_platform::gpio_configure()`
  - 新增 `motorcontrol_platform::gpio_write()` 接口

### 构建验证

```powershell
# AT32（本分支）
cmake --preset Debug-AT32
cmake --build build/Debug-AT32 --parallel
# 产物：build/Debug-AT32/AT32M412_FOC.elf
#   FLASH: 58856 B / 128 KB (44.90%)
#   RAM:   11288 B / 16 KB  (68.90%)

# STM32G4（回归，确保未破坏）
cmake --preset Debug
cmake --build build/Debug --parallel
#   RAM:   21720 B / 32 KB (66.3%)
#   FLASH: 81676 B / 112 KB (71.2%)
```

### 烧录

AT32M412 支持 AT-Link / SWD。可用雅特力工具或 OpenOCD（如配置好 AT32 目标）烧录
`AT32M412_FOC.elf`。当前工程未包含烧录脚本（STM32 侧 `Tools/flash_tool.py` 为 STM32 专用）。

### 调试（AT-Link）

VS Code 已配置 AT-Link 调试环境（`launch.json` "Debug/Attach AT32M412 (AT-Link)"）：
- OpenOCD：`C:\Users\Admin\Downloads\OpenOCD_Windows_x86-64_V2.1.0`
- 项目配置：`Tools/openocd/at32m412-atlink.cfg`
- 寄存器视图：`ThirdParty/AT32/SVD/AT32M412xx_v2.svd`
- 逐步验证流程（断点/单步/Watch）：见 **`docs/AT32_DEBUG_BRINGUP_CN.md`**

## 3. 待完成（阶段 G，暂缓）

- **闭环带载优化**：速度环已闭环（2 turn/s 稳定），可在真实负载下验证力矩输出与
  电流环增益；速度有小幅波动（1.7~2.6 turn/s）可微调速度环增益；采样触发时序
  （TMR1 CH4 位置、双采样窗口）待示波器确认
- **阶段 G（存储与通信，暂缓）**：
  - NVM：`at32_main.cpp` 中 `save_configuration` 等为占位，需实现 AT32 Flash 双槽存储
  - CANopen：CAN1 驱动 + `Odriver/Platform/CANopen` 适配（当前 AT32 构建未包含）

## 4. 硬件 Bring-up 检查表（阶段 A-F 验证）

- [x] 上电后 PC14 LED 闪烁（时钟正常）
- [x] 串口 115200 输出 boot 信息（USART1 正常）
- [x] 示波器观察六路 PWM：PA8/9/10 + PC13/PB8/PB9，10kHz、50% 占空、有死区
- [x] 断开功率级，观察 `upd`/`ctl` 计数稳定增长、`bad`/`miss` 不增长
- [x] 电流采样有效（串口报告 `cur=...A` 稳定）
- [x] 母线电压读数（PA0 分压）合理（24V 供电实测 24.1V）
- [x] KTH7824 通过 SPI2 读到绝对角（boot 诊断 `kth7824=OK angle=...`）
- [x] 轴状态机：IDLE → 电机标定（`c`）→ 完整标定（`f`）→ 标定完成（`is_calibrated_=true`）
- [x] 闭环速度控制（`v`）：电机按目标 2 turn/s 稳定旋转，`vel_estimate≈+2.0`、
  `Iq≈1.5A`（远低于 5A 限幅）、无错误（`merr=0`）

## 5. 关键配置（product_config_at32.h）

- 控制环：180MHz / 9000 ticks / RCR=2 → 10kHz PWM，3333Hz 控制环
- 电机：WGG6013-9（14 对极，0.074Ω L-L，0.046mH L-L）——与 STM32 板相同
- 电流：RDS(ON) 采样，`CURRENT_LSB_TO_AMP ≈ 0.02875 A/LSB`（硬件标定已完成：
  R=0.2563Ω、L=85.3µH，`is_calibrated_=true`）
- CANopen：默认关闭（阶段 G 打开）

## 6. RAM 预算注意

AT32M412xB 仅 **16 KB RAM**（STM32G431 的一半）。当前骨架占用 10.9KB。
完整装配（轴线程 2KB×2 + CANopen 1KB + NVM + 堆 6KB）后必须重新核算：

- FreeRTOS 堆已降至 6KB（`Odriver/Platform/at32/FreeRTOSConfig.h`）
- 必要时缩减线程栈、裁剪 CANopen 功能或优化数据结构
