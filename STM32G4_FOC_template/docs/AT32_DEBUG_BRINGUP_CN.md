# AT32M412 调试逐步验证指南（AT-Link）

本指南用 SWD 调试器（AT-Link）+ 断点/单步/寄存器观察，逐点验证 AT32 移植。
不需要示波器。配合 `build/Debug-AT32/AT32M412_FOC.elf` 使用。

## 1. 环境准备

### 依赖（已配置）

| 组件 | 位置 |
|---|---|
| AT-Link 驱动 | `C:\Users\Admin\Bridge_driver\`（已安装） |
| Artery OpenOCD V2.1.0 | `C:\Users\Admin\Downloads\OpenOCD_Windows_x86-64_V2.1.0\bin\openocd.exe` |
| 项目 OpenOCD 配置 | `Tools/openocd/at32m412-atlink.cfg` |
| AT32M412 SVD | `ThirdParty/AT32/SVD/AT32M412xx_v2.svd`（寄存器视图） |
| VS Code 调试配置 | `.vscode/launch.json` 中 "Debug AT32M412 (AT-Link)" |

### 启动调试

1. AT-Link 接板 SWD（SWDIO/SWCLK/GND，可选 3V3），AT-Link USB 接 PC
2. VS Code → 运行和调试 → 选择 **"Debug AT32M412 (AT-Link)"**
3. 首次会自动构建 Debug-AT32，烧录并停在 `main()`
4. 若换过 OpenOCD 路径，改 `launch.json` 的 `serverpath`

> 运行时若想随时看状态：用 **"Attach AT32M412 (AT-Link)"**（attach 模式，
> 不复位芯片，直接暂停看当前状态）。

## 2. 逐步验证流程

### 步骤 1：时钟验证（单步）

断点停在 `main()`（`at32_main.cpp`），单步进入 `system_init()`，
执行完 `system_clock_config()` 后，Watch 窗口：

```
system_core_clock   == 180000000   ✓ 时钟正常
```

若不对：查 24MHz 晶振、`at32m412_416_clock.c` 的 PLL 参数
（hext=24MHz，ns=60，ms=2，fr=4 → 180MHz）。

### 步骤 2：外设逐个验证（board_init 内断点）

在 `board_init()`（`at32m412.cpp`）每个 init 函数**后一行**设断点：

| 断点位置 | Watch 检查 |
|---|---|
| `opa_init()` 后 | OP1/OP3/OP4 已使能、输入选择正确 |
| `ocp_cmp_init()` 后 | CMP1 输出 = **0**（未触发过流） |
| `adc_ordinary_config()` 后 | ADC1 校准完成（`adc_calibration_status_get` 流程走完） |
| `adc_preempt_init()` 后 | ADC1/2 注入通道、触发源=TMR1CH4（读 pdt 寄存器） |
| `tmr_pwm_init()` 后 | TMR1：`ARR=9000`、`RCR=2`、`brk_bit` 各字段 |
| `mag_encoder_spi_init()` 后 | SPI2 已使能、CS=PA15 为输出高 |
| `debug_uart_init()` 后 | USART1 已使能 |

> 单步过 `adc_preempt_init`/`adc_ordinary_config` 里的校准 while 循环：
> 若卡住，说明 ADC 没就绪（时钟/电源问题）。

### 步骤 3：运行 + 暂停观察全局状态

让程序跑到 `rtos_main`（先 `continue`，再暂停/halt），Watch 窗口：

```
odrive_board_adc_debug.timer_update_count   （持续增长）
odrive_board_adc_debug.control_loop_count   （持续增长）
odrive_board_adc_debug.adc_bad_timing_count （应=0）
odrive_board_adc_debug.timer_update_missed_count （应=0）
odrive_board_adc_debug.phase_raw[0..1]      （≈2048，中点）
odrv.vbus_voltage_                          （≈24V）
TMR1->cnt                                   （每次暂停值不同 → 定时器在跑）
```

串口输出（115200）应与此对应：`upd=... ctl=... bad=0 miss=0 rawA=2048 rawB=2052 ...`

### 步骤 3b：启动自检输出（无示波器首选）

固件上电约 1 秒后会自动打印一次 **诊断转储**，一次给出所有子系统状态：

```
=== AT32M412 diagnostics ===
[clk] system_core_clock = 180000000 Hz
[pwm] ARR=9000 RCR=2 OEN=1 AOE=1 running=1
[ocp] cmp1_out=0 brk_flag=0
[adc] rawA=2047 rawB=2052 vbus_raw=... vbus=23.9V
[enc] kth7824=OK angle=12345
[ctl] upd=... ctl=... bad=0 miss=0 trig_miss=0
=== diagnostics end ===
```

判读要点：
| 行 | 期望 | 异常时 |
|---|---|---|
| `clk` | 180000000 | 晶振/PLL 问题 |
| `pwm` | OEN=1 running=1 | 输出未使能/定时器没跑 |
| `ocp` | cmp1_out=0 brk_flag=0 | 过流误触发（查 CMP1 阈值/输入） |
| `adc` | rawA/B≈2048，vbus≈电源 | raw 偏离中点=零偏正常；vbus 异常查分压 |
| `enc` | OK + 角度值 | FAIL=SPI2/接线 |
| `ctl` | bad=0 miss=0 trig_miss=0 | 任一非 0 按"错误路径"一节排查 |

> `trig_miss`（ADC 触发丢失）为新增计数器：控制环等待第二次 ADC 注入
> 转换带 1ms 超时，超时则计数并继续——避免采样时序错误时固件挂死。

### 步骤 4：中断验证

- 断点 `TMR1_OVF_TMR10_IRQHandler`（采样 ISR，优先级 2）：约 3333Hz 进入
- 断点 `TMR1_CH_IRQHandler`（控制环 ISR，优先级 3）：由采样 ISR 软件触发
- ⚠️ **中断断点进一次就 continue**，不要长时间停在中断里，否则会触发
  `miss`/`bad` 误报（时序被打断）

### 步骤 5：错误路径排查

若 `adc_bad_timing_count` / `timer_update_missed_count` 增长：

1. 断点 `Motor::disarm_with_error`（`motor.cpp`），查看传入的错误码：
   - `ERROR_BAD_TIMING`（0x10000000 附近）→ ADC 注入没在预期时刻完成
   - `ERROR_TIMER_UPDATE_MISSED` → 中心对齐方向检测异常
   - `ERROR_CONTROL_DEADLINE_MISSED` → 控制环超时
2. 常见原因：
   - TMR1 CH4 触发位置（`adc_trigger_position`）与采样窗口不匹配
   - ADC1/ADC2 触发源未配成 TMR1CH4
   - 优先级顺序错误（采样 < 控制环 < Break）

### 步骤 6：KTH7824 编码器验证

- 断点 `kth7824_read_raw_angle`（`Drivers/KTH7824/kth7824.c`）或
  `motorcontrol_platform::encoder_kth7824_read`
- 手动慢转电机轴，Watch `raw_angle`：应单调变化、0↔65535 循环
- SPI2 超时返回 false → 检查 CS=PA15、SPI2 模式3、分频

## 3. 常用 GDB 命令（调试控制台）

```
# 观察结构体
p odrive_board_adc_debug.timer_update_count
p odrv.vbus_voltage_
p *(uint32_t*)&TMR1->arr        # 读寄存器
p TMR1->brk_bit

# 断点
break at32m412.cpp:1318        # 采样 ISR
break at32m412.cpp:1355        # 控制环 ISR
break Motor::disarm_with_error

# 单步/继续
step / next / continue
```

## 4. 常见问题

| 现象 | 处理 |
|---|---|
| OpenOCD 报 "no adapter found" | AT-Link 未插/驱动未装/换 USB 口 |
| 停在 `while`（ADC 校准循环） | ADC 时钟/电源异常，查 `adc_common_struct.div` |
| 运行即触发 Break | CMP1 误触发（阈值/输入），暂停读 `TMR1->brk_bit` 与 `cmp_output_value_get` |
| `bad` 增长 | TMR1 CH4 触发时序，检查 `adc_trigger_position` |
| 无法连接 | SWD 接线、供电、复位线 |
| 弹窗 "由于找不到 libdl-1.dll" | AT32 OpenOCD 是"启动器+引擎"结构：`openocd.exe` 会在**当前目录**生成隐藏引擎 `._cache_openocd.exe` 并运行它。引擎需要 `bin` 目录下的 DLL，必须把 `C:\Users\Admin\Downloads\OpenOCD_Windows_x86-64_V2.1.0\bin` 加入 **PATH**（已持久化到用户 PATH；`launch.json` 的 AT32 配置也内置了 `env.PATH`）。重新打开终端或重启 VS Code 生效 |
| OpenOCD 报 `Can't find ... atlink.cfg / swj-dp.tcl` | 配置文件内的 `source [find ...]` 依赖 scripts 搜索路径，未注册时找不到。`Tools/openocd/at32m412-atlink.cfg` 已用绝对路径 + `add_script_search_dir` 修复；若迁移 OpenOCD 安装位置，同步修改配置开头的 `AT32_OPENOCD_SCRIPTS` |

### 4.1 手动验证连接/烧录（命令行）

```powershell
# 把 bin 加入 PATH（或直接用完整路径 + 引擎副本）
$env:PATH = "C:\Users\Admin\Downloads\OpenOCD_Windows_x86-64_V2.1.0\bin;" + $env:PATH

# 只测试连接 + halt
openocd -f Tools/openocd/at32m412-atlink.cfg -c init -c halt -c "reg pc" -c shutdown

# 烧录 + 校验 + 复位（等效 VS Code 调试会话的烧录动作）
openocd -f Tools/openocd/at32m412-atlink.cfg -c "init" -c "halt" `
  -c "program build/Debug-AT32/AT32M412_FOC.elf verify reset exit"
```

成功标志（连接）：`SWD DPIDR 0x2ba01477`、`Cortex-M4 r0p1 processor detected`、`target halted ... pc: 0x08xxxxxx`。
成功标志（烧录）：`** Programming Finished **`、`** Verified OK **`、`** Resetting Target **`。
