# 上板调试、故障定位与风险

## 1. 推荐调试顺序

1. 只接调试器和低压逻辑电源，不接电机母线。
2. 确认 `fully_booted`、TIM1 更新计数和控制环计数持续增加。
3. 确认 ADC 原始值在中点附近，三相电流在无电流时接近零。
4. 接安全低压母线，只确认 `vbus_voltage`，不使能 PWM。
5. 清除错误，确认欠压、Break、采样和时序错误不会立即复发。
6. 低电流执行电机参数和编码器校准。
7. 先开环，再电流闭环，最后逐步增加速度/位置环增益。
8. 在确认硬件保护有效后，才进行完整闭环和 CANopen 控制。

## 2. 首要观察变量

```text
odrv.system_stats_.fully_booted
odrv.error_
axes[0].error_
axes[0].motor_.error_
axes[0].encoder_.error_
axes[0].controller_.error_
odrive_board_adc_debug.timer_update_count
odrive_board_adc_debug.control_loop_count
odrive_board_adc_debug.timer_update_missed_count
odrive_board_adc_debug.adc_bad_timing_count
odrive_board_adc_debug.phase_raw[0..2]
odrive_board_adc_debug.phase_current_a[0..2]
odrive_board_adc_debug.vbus_voltage_v
```

## 3. 常见现象定位

| 现象 | 优先检查 |
|---|---|
| 未接母线立即欠压 | 这是预期保护，确认上母线后能清除且不复发 |
| TIM1 计数不增加 | `start_adc_pwm()`、TIM1 启动、TIM1 IRQ 和 NVIC |
| 控制环计数不增加 | `NVIC->STIR`、`ControlLoop_IRQn`、控制 IRQ 入口 |
| ADC 原始值接近 0/4095 | OPAMP、ADC injected 通道、模拟供电、采样范围宏 |
| 电流值有明显偏置 | DC offset 校准、三相映射、采样窗口方向 |
| 立即出现 `ERROR_DRV_FAULT` | TIM1 Break、COMP1 输出、DAC3 阈值、栅极驱动状态 |
| 立即出现 `ERROR_BAD_TIMING` | ADC JEOS/JEOC、TIM1 触发点和控制环耗时 |
| 出现 `ERROR_SPINOUT_DETECTED` | 编码器方向/相位、速度估计、功率阈值和机械负载 |
| Hall 闭环抖动 | Hall CPR、极性/相位校准、速度环增益 |

错误码详细位置见 [`ERROR_CODE_REFERENCE_CN.md`](ERROR_CODE_REFERENCE_CN.md)。

## 4. 当前风险

### 4.1 栅极驱动和电流增益

平台栅极驱动接口必须与真实 EN、FAULT 和电流采样增益一致。若仍为软件状态或增益未校准，电流值和保护判断都不可信。重点代码：`Motor::setup()`、`gate_driver_init()`、`gate_driver_check()`。

### 4.2 采样与控制时序

TIM1 中心对齐 PWM、重复计数器和低侧采样窗口必须保持一致。当前 `ODRIVE_PWM_REPETITION_COUNTER = 2`，不要只为了提高频率改成未经验证的值。

### 4.3 通信状态

当前 CANopen 是有效通信路径；Fibre、ASCII、USB server 和 I2C 不是已完成的产品接口。不能依据这些旧接口文档判断当前固件能力。

### 4.4 NVM 掉电一致性

NVM 双槽流程已实现，但需要目标板验证保存中断、CRC 损坏恢复和下载器擦除策略。电机运行时禁止 Flash 擦写。

### 4.5 资源余量

恢复通信、调试缓冲区或更多协议对象后，需要重新检查 Flash、RAM、heap 和线程栈；不能沿用历史文档中的静态占用数字作为当前结论。

## 5. 交付验收

- 编译和链接通过：`cmake --preset Debug`、`cmake --build Build/Debug --parallel`。
- 无母线启动后能进入稳定 RTOS 运行状态。
- TIM1、ADC、控制环计数持续运行，无持续时序错误。
- 母线、电流零偏、硬件 Break 和栅极使能行为与实测一致。
- 低电流完成电机/编码器校准。
- 能通过 CANopen 读取状态、读取错误、清错并执行受限控制。
- 保存、复位加载、擦除恢复默认值均在目标板验证。
