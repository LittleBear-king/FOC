# D-S4 — FreeRTOS 中断任务协同设计

> **目标**：将 D01-D03 中在裸机 SIL 环境下验证的 FOC 控制环迁移到 FreeRTOS + STM32G4 实时系统，正确设计三层时序模型（ADC采样中断→控制计算中断→FreeRTOS应用线程），确保电流环 20kHz 实时性不超过 50μs 抖动。
> **前置条件**：已完成 [D02-电流环搭建与SIL验证](D02-电流环搭建与SIL验证.md)、[D-S3-电流采样驱动搭建](D-S3-电流采样驱动搭建.md)，具备可用的 C 电流环代码和 ADC 驱动。
> **参考源码**：ODrive `Firmware/MotorControl/low_level.cpp` (control_loop_cb), `Firmware/MotorControl/axis.cpp` (run_state_machine_loop); VESC `mc_interface.c` (thread1 control loop); FreeRTOS `Source/tasks.c`, `Source/queue.c`
> **目标平台**：STM32G431 / STM32G474 (Cortex-M4F, 170MHz, FPU)
> **交付物**：`foc_rtos.h` / `foc_rtos.c` (完整中断+任务协同框架), STM32G4 上板验证方法
> **预计耗时**：4～6 天（含理解 FreeRTOS 中断机制 + 编码 + 上板调时序）
> **代码行数参考**：~1800 行 C 代码 + ~400 行 Python 辅助脚本

---

## 目录

1. [为什么裸机 SIL 到 RTOS 需要专门设计](#1-为什么裸机-sil-到-rtos-需要专门设计)
2. [三层时序模型总览](#2-三层时序模型总览)
3. [NVIC 优先级分配策略](#3-nvic-优先级分配策略)
4. [第一层：ADC 采样中断 (8-40kHz)](#4-第一层adc-采样中断-8-40khz)
5. [第二层：FOC 控制中断 (8-40kHz，低半级)](#5-第二层foc-控制中断-8-40khz)
6. [第三层：FreeRTOS 应用线程](#6-第三层freertos-应用线程)
7. [中断→线程通信机制选型](#7-中断线程通信机制选型)
8. [时序预算分析](#8-时序预算分析)
9. [看门狗与故障恢复](#9-看门狗与故障恢复)
10. [完整代码实现](#10-完整代码实现)
11. [上板验证：GPIO 翻转测时序](#11-上板验证gpio-翻转测时序)
12. [常见陷阱与诊断](#12-常见陷阱与诊断)

---

## 1. 为什么裸机 SIL 到 RTOS 需要专门设计

D02 和 D03 的 SIL 仿真代码中，电流环 step 函数是纯粹的顺序调用——仿真主循环每 50μs 调用一次，中间没有任何并发竞争。**真实硬件上的控制环面对的是完全不同的调度环境：**

```
SIL 仿真 (Python + C 共享库):              STM32G4 真实硬件 (FreeRTOS):
─────────────────────────────────────     ──────────────────────────────────
while t < T_sim:                          ADC中断 @ 40kHz → sampling_cb()
    sensor = motor.step(Va,Vb,Vc)         HRTIM中断 @ 40kHz → control_loop_cb()
    current = foc.step(sensor, ref)       FreeRTOS任务 @ 低优先级 → 状态机
    Va,Vb,Vc = svpwm(current)             FreeRTOS任务 @ 低优先级 → CAN通信
    t += dt                               FreeRTOS任务 @ 低优先级 → 参数管理
                                          ...
                                          同一时刻可能有多个执行上下文竞争
```

**三个核心问题必须解决：**

| 问题 | SIL 中不存在 | 真实硬件中的后果 |
|------|------------|----------------|
| **中断嵌套** | 无 | 高优先级 ISR 可打断低优先级 ISR，导致数据竞态 |
| **临界区保护** | 无 | ISR 与 FreeRTOS 线程并发访问电流/角度/状态变量 |
| **时间确定性** | 自动满足 | CANopen SYNC0 中断可能恰好到达，抢占控制环 |

ODrive 的处理方式（参考 `low_level.cpp`）：将 `control_loop_cb()` 放到**比 ADC 中断低一级**的定时器中断中执行，ADC 中断只做**采样+启动 DMA**（`sampling_cb()`），计算完全在低半级中断中完成——这样即使 CANopen 中断到来，也不会打断关键计算。

本方案在 ODrive 基础上进一步适配 STM32G4 的 HRTIM 硬件特性，并增加 FreeRTOS 线程的完整集成。

---

## 2. 三层时序模型总览

```
优先级 (数值越小越高)
──────────────────────────────────────────────────────────────────────────
Priority 0 (最高)  ┌──────────────────────────────────────────────────────┐
                   │ Fault 中断 (COMP1/2/3/4, HRTIM EEV)                  │
                   │ • 硬件过流刹车 (<100ns)                               │
                   │ • 禁止调用任何 FreeRTOS API                           │
                   └──────────────────────────────────────────────────────┘
Priority 1         ┌──────────────────────────────────────────────────────┐
                   │ ADC1 注入组转换完成中断 (HRTIM Timer D CMP4 触发)    │
                   │ • sampling_cb(): 读注入寄存器 → RawADC[3]            │
                   │ • 仅做偏移校准和单位换算                               │
                   │ • 执行时间: <3μs @170MHz                              │
                   │ • 禁止调用 FreeRTOS API (仅 BaseType_t xHigherPriority│
                   │   TaskWoken 标记)                                     │
                   └──────────────────────────────────────────────────────┘
Priority 2         ┌──────────────────────────────────────────────────────┐
                   │ FOC 控制计算定时中断 (HRTIM Timer E 比较匹配)        │
                   │ • control_loop_cb()                                   │
                   │   ├── encoder_update()       编码器角度速度更新       │
                   │   ├── observer_update()      磁链观测器               │
                   │   ├── controller_update()    级联 PID                 │
                   │   ├── motor_update()         电流给定计算              │
                   │   ├── foc_current_control()  Clarke/Park/PI/SVPWM    │
                   │   └── 写入 HRTIM CMP1x (占空比)                       │
                   │ • 执行时间: <15μs @170MHz (含 Cordic 加速)           │
                   │ • 可调用 FreeRTOS ISR-safe API (信号量 GiveFromISR,  │
                   │   任务通知 TaskNotifyFromISR)                          │
                   └──────────────────────────────────────────────────────┘
Priority 3-5       ┌──────────────────────────────────────────────────────┐
                   │ 通信中断: FDCAN IT0/IT1, UART, USB, SPI              │
                   │ • CANopen SYNC0 触发 PDO 更新                         │
                   │ • 使用 FreeRTOS ISR-safe API 通知通信任务              │
                   └──────────────────────────────────────────────────────┘
Priority 6-8       ┌──────────────────────────────────────────────────────┐
                   │ FreeRTOS 应用线程                                     │
                   │ • motor_thread (Prio 6): 状态机循环、参数辨识        │
                   │ • canopen_thread (Prio 7): CANopen 协议栈处理        │
                   │ • debug_thread (Prio 8): CLI / 日志输出              │
                   │ • idle_thread (Prio 15): 空闲统计                    │
                   └──────────────────────────────────────────────────────┘
Priority 15 (最低) ┌──────────────────────────────────────────────────────┐
                   │ FreeRTOS 系统滴答 (xPortSysTickHandler, 1kHz)        │
                   └──────────────────────────────────────────────────────┘
```

**关键设计决策**：与 ODrive 一致，ADC 中断只采样，控制计算由独立的低半级中断执行。
这样做的好处：
- 控制环不会被 ADC 采样完全阻塞
- 如果控制计算超时，不会导致下一次 ADC 采样丢失（ADC 有硬件触发+ DMA，不依赖 CPU）
- FreeRTOS 系统滴答（Prio 15）永远不会打断控制中断（Prio 2 < 15）

---

## 3. NVIC 优先级分配策略

Cortex-M4F 使用 4-bit 优先级域（16 级可抢占优先级，STM32 HAL 默认 NVIC_PRIORITYGROUP_4）。

```c
// foc_rtos.c — NVIC 优先级常量定义

/* ── 硬件故障保护 (不可被任何其他中断抢占) ── */
#define IRQ_PRIO_HW_FAULT          0   // COMP1/2/3/4, HRTIM Fault EEV

/* ── 实时控制层 ── */
#define IRQ_PRIO_ADC_SAMPLE        1   // ADC1/ADC2 注入转换完成
#define IRQ_PRIO_FOC_CONTROL       2   // HRTIM Timer E 控制计算

/* ── 通信层 ── */
#define IRQ_PRIO_CAN_SYNC0         3   // CANopen SYNC0 (EXTI)
#define IRQ_PRIO_ESC_SYNC0         3   // EtherCAT SYNC0 (EXTI) — 与 CAN 同级
#define IRQ_PRIO_CAN_RX            4   // FDCAN1_IT0 接收中断
#define IRQ_PRIO_CAN_TX            4   // FDCAN1_IT1 发送中断
#define IRQ_PRIO_ESC_IRQ           4   // EtherCAT ESC 事件
#define IRQ_PRIO_UART              5   // 调试/CLI UART

/* ── FreeRTOS 规定的系统中断下限 (不能被打断调用 API) ── */
#define RTOS_ISR_SAFE_MAX_PRIO     5   // FreeRTOS ISR-safe API 可用的最高优先级
                                       // 对应 configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY

/* ── PWM 定时器更新中断 (低优先级，仅做统计) ── */
#define IRQ_PRIO_HRTIM_UPDATE      5   // HRTIM Master 周期更新中断

/* ── FreeRTOS 系统滴答 ── */
#define IRQ_PRIO_SYSTICK           15  // FreeRTOS 要求最低
```

**优先级数字含义**：STM32 NVIC 数字越小优先级越高。`FreeRTOS ISR-safe API` 要求中断优先级 ≥ `configMAX_SYSCALL_INTERRUPT_PRIORITY`（数值上 ≥ 5，即实际优先级 ≤ 5）。Fault/FOC/CAN 中断都 ≤ 5，因此**只有 Priority ≤ 5 的中断才能调用 FreeRTOS ISR-safe API**（如 `xSemaphoreGiveFromISR`、`xTaskNotifyFromISR`）。

Priority 0~2 的 ISR **绝对不能**调用 FreeRTOS API — Priority 0 的 Fault ISR 甚至连栈帧都可能不完整（bare-metal 中断向量直接分支）。

---

## 4. 第一层：ADC 采样中断 (8-40kHz)

### 4.1 设计原则

- **只做必要的事情**：读 3 个注入寄存器 → 减去偏移 → 存入环形缓冲 → 标记新数据可用
- **禁止**：浮点运算、除法（除以电流增益用预计算倒数）、printf、FreeRTOS API
- **目标执行时间**：<3μs @170MHz（约 510 个 CPU 周期）

### 4.2 环形缓冲设计

```c
// foc_rtos.h — ADC 采样缓冲

#define ADC_SAMPLE_BUF_SIZE   8            // 必须是 2 的幂 (方便取模)

typedef struct {
    float ia;                             // Phase A 电流 [A]
    float ib;                             // Phase B 电流 [A]
    float ic;                             // Phase C 电流 [A]
    float vbus;                           // 母线电压 [V]
    uint32_t timestamp;                   // DWT_CYCCNT 时间戳 (调试用)
} ADC_Sample_t;

typedef struct {
    ADC_Sample_t buffer[ADC_SAMPLE_BUF_SIZE];
    volatile uint32_t write_idx;          // ISR 写入位置
    uint32_t read_idx;                    // 控制环读取位置
    volatile uint32_t new_sample_count;   // 新样本计数 (用于反压检测)
    uint32_t max_sample_count;            // 历史最大 (调试)
} ADC_SampleRing_t;
```

### 4.3 采样 ISR 实现

```c
// foc_rtos.c — ADC1 注入组转换完成中断

#include "foc_rtos.h"
#include "current_sense.h"          // 来自 D-S3

static ADC_SampleRing_t g_adc_ring;

/* ── 电流增益参数 (来自 D-S3 current_sense.c) ── */
extern CurrentSenseConfig_t g_cs_cfg[2]; // dual-axis

/*
 * ADC1_IRQHandler — ADC1/ADC2 注入组转换完成
 *
 * HRTIM Timer D CMP4 在 PWM 谷底触发 ADC 注入组，
 * ADC1 和 ADC2 同步转换三相电流和母线电压。
 * 转换完成后进入此 ISR。
 *
 * 严格约束：
 *   - 禁止任何 FreeRTOS API 调用 (优先级 1)
 *   - 禁止除法、浮点仿真、CORDIC 调用 (CORDIC 可能被控制环 ISR 抢占)
 *   - 执行时间 <3μs
 */
void ADC1_2_IRQHandler(void)
{
    ADC_HandleTypeDef *hadc1 = &hadc1;
    ADC_HandleTypeDef *hadc2 = &hadc2;

    uint32_t idx = g_adc_ring.write_idx;
    ADC_Sample_t *s = &g_adc_ring.buffer[idx];

    /* ── Step 1: 读取注入寄存器 (3个通道 × 2个ADC) ── */
    /*   ADC1: INJ1=I_a, INJ2=I_b, INJ3=(Motor2) I_a */
    /*   ADC2: INJ1=I_c, INJ2=(Motor2) I_b, INJ3=(Motor2) I_c */
    uint32_t adc1_jdr1 = hadc1->Instance->JDR1;  // Ia motor1
    uint32_t adc1_jdr2 = hadc1->Instance->JDR2;  // Ib motor1
    uint32_t adc2_jdr1 = hadc2->Instance->JDR1;  // Ic motor1

    /* ── Step 2: 偏移校准 + 增益换算 → 安培 ── */
    /*   使用预计算倒数避免除法 */
    const CurrentSenseConfig_t *cfg = &g_cs_cfg[0];
    s->ia = ((int32_t)adc1_jdr1 - cfg->offset_adc) * cfg->a_per_lsb;
    s->ib = ((int32_t)adc1_jdr2 - cfg->offset_adc) * cfg->a_per_lsb;
    s->ic = ((int32_t)adc2_jdr1 - cfg->offset_adc) * cfg->a_per_lsb;

    /* ── Step 3: 读取规则组最新 Vbus (DMA 自动搬运到 adc1_reg_buf[0]) ── */
    extern volatile uint16_t adc1_reg_buf[6];
    s->vbus = (float)adc1_reg_buf[0] * cfg->vbus_per_lsb;

    /* ── Step 4: 时间戳 (DWT 周期计数器) ── */
    s->timestamp = DWT->CYCCNT;

    /* ── Step 5: 推进写索引 (环形) ── */
    idx = (idx + 1) & (ADC_SAMPLE_BUF_SIZE - 1);
    g_adc_ring.write_idx = idx;
    g_adc_ring.new_sample_count++;

    /* ── Step 6: 触发控制中断 (可选，如果不用 HRTIM Timer E 自动触发) ── */
    /* 此处假设 HRTIM Timer E 由 Timer D 复位事件内部同步触发，无需软触发 */

    /* 清除 ADC 中断标志 */
    __HAL_ADC_CLEAR_FLAG(hadc1, ADC_FLAG_JEOC);
    __HAL_ADC_CLEAR_FLAG(hadc1, ADC_FLAG_JEOS);
    __HAL_ADC_CLEAR_FLAG(hadc2, ADC_FLAG_JEOC);
    __HAL_ADC_CLEAR_FLAG(hadc2, ADC_FLAG_JEOS);
}
```

---

## 5. 第二层：FOC 控制中断 (8-40kHz)

### 5.1 控制环时序

```
HRTIM Timer D (Counter)
│
├── CMP4 匹配 → 触发 ADC 注入组 ─────────────────┐
│                                                  │ (ADC转换 ~1.06μs)
│   (PWM 谷底, 电流最小, 最优采样点)               │
│                                                  ▼
│                                          ADC 注入转换完成
│                                          → ADC1_2_IRQHandler()
│                                          → 写入采样缓冲
│
├── PERIOD 匹配 → Timer D Reset ──────┐
│                                      │ (硬件内部同步)
│                                      ▼
│                          HRTIM Timer E (同步复位)
│                          → CMP1 匹配 → foc_control_irq()
│                          → 控制计算 (15μs)
│                          → 写入 CMP1 更新占空比
│
├── CMP1 匹配 → PWM 输出 SET ────────── 新占空比生效
│
▼
(下一个 PWM 周期)
```

**关键**：Timer D CMP4 在谷底触发 ADC，Timer E CMP1 在 ADC 转换完成后触发控制计算，两者通过 HRTIM 内部同步机制耦合——**完全无 CPU 参与**，抖动 <10ns。

### 5.2 控制 ISR 实现

```c
// foc_rtos.c — FOC 控制计算中断

#include "foc.h"              // 来自 D02
#include "observer.h"         // 来自 D05
#include "encoder.h"          // 来自 D06

extern FOC_t g_foc[2];        // 双轴 FOC 实例
extern Observer_t g_obs[2];   // 双轴观测器
extern Encoder_t g_enc[2];    // 双轴编码器
extern ADC_SampleRing_t g_adc_ring;
extern TaskHandle_t g_motor_task_handle;

/*
 * HRTIM_TIMER_E_IRQHandler — FOC 控制计算中断
 *
 * 由 HRTIM Timer E CMP1 触发，比 ADC ISR 低 1 级优先级。
 * 可调用 FreeRTOS ISR-safe API (BaseType_t *pxHigherPriorityTaskWoken)。
 *
 * 执行流程 (ODrive low_level.cpp control_loop_cb() 的 G4 移植)：
 *   sampling_cb() 已经在 ADC ISR 中完成
 *   → encoder_update + observer_update + controller_update + foc_step
 *   → 写入 HRTIM CMP1 更新占空比
 */
void HRTIM_TIMER_E_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    static uint32_t loop_counter = 0;
    uint32_t ts_start = DWT->CYCCNT;

    /* ── 轴 0 处理 ── */
    /* Step 1: 获取最新 ADC 采样 */
    ADC_Sample_t sample;
    uint32_t read_idx = g_adc_ring.read_idx;
    /* 检查是否有新样本 */
    if (read_idx == g_adc_ring.write_idx) {
        goto end;  // 采样未就绪 (极少发生，上电瞬间可能)
    }
    sample = g_adc_ring.buffer[read_idx];
    g_adc_ring.read_idx = (read_idx + 1) & (ADC_SAMPLE_BUF_SIZE - 1);

    /* Step 2: 编码器角度/速度更新 */
    encoder_update(&g_enc[0]);

    /* Step 3: 观测器更新 (无感模式) */
    if (g_foc[0].control_mode == FOC_MODE_SENSORLESS) {
        observer_update(&g_obs[0],
                        g_foc[0].Vd, g_foc[0].Vq,
                        sample.ia, sample.ib, sample.ic);
    }

    /* Step 4: 获取当前电机角度 */
    float theta_e = (g_foc[0].control_mode == FOC_MODE_SENSORLESS)
                    ? g_obs[0].theta_e
                    : g_enc[0].position_elec;

    /* Step 5: Clarke + Park 变换 (电流) */
    float I_alpha, I_beta;
    clarke_transform(sample.ia, sample.ib, sample.ic, &I_alpha, &I_beta);
    float Id, Iq;
    park_transform(I_alpha, I_beta, theta_e, &Id, &Iq);

    /* Step 6: 级联控制器 */
    controller_update(&g_foc[0].controller, theta_e, g_enc[0].velocity);

    /* Step 7: FOC 电流控制 */
    foc_current_control(&g_foc[0], Id, Iq, theta_e);

    /* Step 8: 逆 Park + SVPWM → 输出占空比 */
    float Vd = g_foc[0].Vd, Vq = g_foc[0].Vq;
    inv_park_svpwm(Vd, Vq, theta_e,
                   &g_foc[0].duty_a, &g_foc[0].duty_b, &g_foc[0].duty_c);

    /* Step 9: 写入 HRTIM 比较寄存器 (下一个周期生效) */
    hrtim_set_duty_abc(&g_foc[0].duty_a,
                       &g_foc[0].duty_b,
                       &g_foc[0].duty_c);

    /* ── 轴 1 处理 (双电机，如果要更简洁可抽象为循环) ── */
    /* ... 同上，略 */

    /* Step 10: 每 1ms 通知一次 motor 线程 */
    loop_counter++;
    if (loop_counter >= 10) {  // 40kHz / 40 = 1kHz
        loop_counter = 0;
        xTaskNotifyFromISR(g_motor_task_handle,
                           0x01,
                           eSetBits,
                           &xHigherPriorityTaskWoken);
    }

end:
    /* ── 清除中断标志 ── */
    __HAL_HRTIM_CLEAR_IT(&hhrtim1, HRTIM_IT_TIMER_E_CMP1);

    /* 如果控制计算超时，记录日志 */
    uint32_t elapsed = DWT->CYCCNT - ts_start;
    if (elapsed > DWT_US_TO_CYCLES(18)) {  // >18μs (告警阈值)
        g_foc[0].diag.max_control_time_cycles = elapsed;
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
```

### 5.3 关键：新占空比何时生效

```c
/*
 * hrtim_set_duty_abc — 写三个比较值到 HRTIM Timer A/B/C
 *
 * 重要：写入 CMP1 后，HW 自动在下一次 CMP1 匹配时设置输出，
 * 不会在当前周期立即生效。这是 HRTIM 的 Preload 机制。
 *
 * 如果需要在当前周期立即生效（紧急刹车除外），必须同时写
 * CMP1 和 CMP1R 影子寄存器，并设置 HRTIM_TIMER_PRELOAD_DISABLE。
 */
static void hrtim_set_duty_abc(float *duty_a, float *duty_b, float *duty_c)
{
    uint16_t cmp_a = (uint16_t)((*duty_a) * HRTIM_PERIOD);
    uint16_t cmp_b = (uint16_t)((*duty_b) * HRTIM_PERIOD);
    uint16_t cmp_c = (uint16_t)((*duty_c) * HRTIM_PERIOD);

    /* 饱和限幅 */
    if (cmp_a > HRTIM_PERIOD) cmp_a = HRTIM_PERIOD;
    if (cmp_b > HRTIM_PERIOD) cmp_b = HRTIM_PERIOD;
    if (cmp_c > HRTIM_PERIOD) cmp_c = HRTIM_PERIOD;

    __HAL_HRTIM_SETCOMPARE(&hhrtim1, HRTIM_TIMERINDEX_TIMER_A,
                            HRTIM_COMPAREUNIT_1, cmp_a);
    __HAL_HRTIM_SETCOMPARE(&hhrtim1, HRTIM_TIMERINDEX_TIMER_B,
                            HRTIM_COMPAREUNIT_1, cmp_b);
    __HAL_HRTIM_SETCOMPARE(&hhrtim1, HRTIM_TIMERINDEX_TIMER_C,
                            HRTIM_COMPAREUNIT_1, cmp_c);
}
```

---

## 6. 第三层：FreeRTOS 应用线程

### 6.1 线程定义

```c
// foc_rtos.c — FreeRTOS 线程定义

/* ── 线程句柄 ── */
static TaskHandle_t g_motor_task_handle;
static TaskHandle_t g_canopen_task_handle;
static TaskHandle_t g_diag_task_handle;

/* ── 栈大小 ── */
#define STACK_MOTOR_TASK        1024    // 字 (×4 = 4096B)
#define STACK_CANOPEN_TASK       768    // 字
#define STACK_DIAG_TASK          512    // 字

/* ── 线程优先级 (FreeRTOS 数值越大优先级越高，与 NVIC 相反！) ── */
#define PRIO_MOTOR_TASK          5    // 最高 (要响应控制环通知)
#define PRIO_CANOPEN_TASK        3    // 中等
#define PRIO_DIAG_TASK           1    // 最低

/* ── 通知位掩码 ── */
#define MOTOR_NOTIFY_1MS         (1 << 0)  // 1ms 心跳
#define MOTOR_NOTIFY_FAULT       (1 << 1)  // 故障发生
#define MOTOR_NOTIFY_STATE_CHG   (1 << 2)  // 状态切换

/* ── 状态机频率：控制环的整除 ── */
#define CONTROL_LOOP_FREQ_HZ     40000     // 控制环 40kHz
#define MOTOR_LOOP_DIVIDER       40        // motor 线程 1kHz
//   motor 线程频率 = 40kHz / 40 = 1kHz
```

### 6.2 Motor 线程实现

```c
/*
 * motor_task — 电机状态机主循环
 *
 * 由控制环 ISR 每 1ms 通过 TaskNotify 唤醒一次。
 * 执行内容：状态转移、参数辨识、故障恢复、校准程序。
 *
 * 重要：此线程不执行任何实时控制计算（已在 ISR 中完成）。
 * 线程只负责状态机逻辑（非时间关键）。
 */
static void motor_task(void *pvParameters)
{
    Axis_t *axis = (Axis_t *)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint32_t notif_bits;

    for (;;) {
        /* 等待 1ms 通知 (最多等 2ms 以防错失一个 tick) */
        notif_bits = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2));

        if (notif_bits & MOTOR_NOTIFY_1MS) {
            /* ── 主状态机 ── */
            switch (axis->state) {
            case AXIS_STATE_IDLE:
                break;

            case AXIS_STATE_STARTUP_SEQUENCE:
                /* 多步骤启动流程 (参考 D-S1) */
                motor_startup_step(axis);
                break;

            case AXIS_STATE_MOTOR_CALIBRATION:
                /* 电机参数校准 (参考 D-S2) */
                motor_calibration_step(axis);
                break;

            case AXIS_STATE_ENCODER_CALIBRATION:
                /* 编码器偏移校准 (参考 D-S1) */
                encoder_calibration_step(axis);
                break;

            case AXIS_STATE_CLOSED_LOOP_CONTROL:
                /* 闭环运行：检查故障、更新遥测 */
                axis_closed_loop_tick(axis);
                break;

            default:
                break;
            }
        }

        if (notif_bits & MOTOR_NOTIFY_FAULT) {
            /* 故障处理 */
            axis_fault_handler(axis);
        }

        /* 每 100ms 更新一次遥测 (发给 CANopen 线程) */
        if ((xTaskGetTickCount() - xLastWakeTime) >= pdMS_TO_TICKS(100)) {
            axis_telemetry_update(axis);
            xLastWakeTime = xTaskGetTickCount();
        }
    }
}
```

### 6.3 线程间通信

```
控制环 ISR (Prio 2)               Motor 线程 (Prio 6)         CANopen 线程 (Prio 4)
      │                                  │                         │
      │── TaskNotify (1ms 心跳) ──────→  │                         │
      │── TaskNotify (故障) ──────────→  │                         │
      │                                  │── Queue (遥测数据) ──→  │
      │                                  │                         │── Queue (控制字) → Motor
      │                                  │                         │
      │── TaskNotify (CANopen SYNC0) ────────────────→  PDO 更新  │
```

```c
// foc_rtos.c — CANopen SYNC0 中断示例

/*
 * EXTI9_5_IRQHandler — CANopen SYNC0 信号
 *
 * 外部 CANopen 主站发送 SYNC 帧时，FDCAN 硬件产生中断。
 * 此处将 PDO 更新标志通知给 CANopen 线程。
 */
void EXTI9_5_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (__HAL_GPIO_EXTI_GET_IT(SYNC0_PIN) != 0x00u) {
        __HAL_GPIO_EXTI_CLEAR_IT(SYNC0_PIN);

        /* 通知 CANopen 线程处理 SYNC */
        xTaskNotifyFromISR(g_canopen_task_handle,
                           CANOPEN_NOTIFY_SYNC,
                           eSetBits,
                           &xHigherPriorityTaskWoken);
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
```

---

## 7. 中断→线程通信机制选型

| 机制 | API | 延迟 | 适用场景 |
|------|-----|------|---------|
| **任务通知** (Task Notify) | `xTaskNotifyFromISR` | 最速 (~200ns) | 单消费者：控制 ISR→motor 线程 |
| **信号量** (Binary Semaphore) | `xSemaphoreGiveFromISR` | 快 (~500ns) | 中断→线程解除阻塞 |
| **队列** (Queue) | `xQueueSendFromISR` | 中等 (~1μs) | 多生产者→消费者：遥测/命令传递 |
| **事件组** (Event Group) | `xEventGroupSetBitsFromISR` | 较慢 (~2μs) | 多事件等待：多个 ISR 等待同步 |

**选用原则**：
- 控制 ISR → motor 线程：**TaskNotify**（最轻量，单消费者）
- 多源故障 ISR → motor 线程：**Event Group**（多 ISR 可以各自 set bit，motor 线程 wait any bit）
- motor 线程 ↔ CANopen 线程：**Queue**（双向数据传递，缓冲处理）

---

## 8. 时序预算分析

```
┌─────────────────────────────────────────────────────────────────────┐
│  控制周期 50μs @ 20kHz PWM (40kHz 控制: 双更新)                      │
│                                                                     │
│  0μs ─── ADC 触发 (HRTIM Timer D CMP4)                             │
│    │                                                                 │
│    ▼                                                                 │
│  0~1.1μs  ADC 注入组转换 (硬件自动)                                 │
│  1.1μs    ADC ISR 开始                                              │
│  1.1~3.0μs  ADC ISR 执行 (读寄存器×3 + 偏移换算)                    │
│            ├─ 读注入寄存器: 3 × 12ns = 36ns                         │
│            ├─ 偏移减法+乘倒数: ~200ns × 3 = 600ns                    │
│            └─ DWT时间戳+索引推进: ~50ns                              │
│                                                                     │
│  3.0μs    Timer E CMP1 触发控制 ISR                                 │
│  3.0~15μs  控制环执行 (目标 <18μs)                                  │
│            ├─ Clarke+Park (电流): ~1.5μs                             │
│            ├─ Park (CORDIC 加速): ~1.0μs                             │
│            ├─ PI d 轴: ~0.8μs                                        │
│            ├─ PI q 轴: ~0.8μs                                        │
│            ├─ 前馈解耦: ~0.6μs                                       │
│            ├─ 逆Park (CORDIC): ~1.0μs                                │
│            ├─ SVPWM: ~1.5μs                                          │
│            ├─ 编码器更新 (TIM 读+滤波): ~2.5μs                       │
│            ├─ 观测器+ PLL: ~3.5μs                                    │
│            └─ 写入CMP1×3: ~0.2μs                                     │
│                                                                     │
│  15~50μs  CPU 空闲 / FreeRTOS 线程执行                              │
│                                                                     │
│  50μs ─── 下一周期 ADC 触发                                         │
│                                                                     │
│  CPU 利用率: 15μs / 50μs = 30%                                      │
│  FreeRTOS 可用: 35μs / 周期 = 700μs / ms                            │
│  可分配给 CANopen: ~100μs/ms, Motor 线程: ~300μs/ms, 日志: ~200μs/ms│
└─────────────────────────────────────────────────────────────────────┘
```

**双电机方案（控制环 40kHz 交替）**：
```
  周期 1 (50μs): 轴 0 控制 + 轴 1 ADC
  周期 2 (50μs): 轴 1 控制 + 轴 0 ADC
  CPU 利用率: ~30% (与控制环顺序交替，不是同时)
```

**如果使用双更新（每个 PWM 周期做两次控制）**：
```
  周期 25μs: 控制环 15μs → CPU 利用率 60%
  需要谨慎预算通信线程的执行时间
```

---

## 9. 看门狗与故障恢复

### 9.1 独立看门狗 (IWDG)

```c
// foc_rtos.c — 看门狗配置

#include "stm32g4xx_hal_iwdg.h"

IWDG_HandleTypeDef hiwdg;

/*
 * IWDG 配置:
 *   LSI 32kHz, 预分频 256, 重载值 500
 *   超时 = 256 × 500 / 32000 = 4.0 秒
 *
 * 喂狗位置: motor_task 主循环（只要主循环活着，看门狗不触发）
 *   控制环 ISR 挂了 → motor 线程得不到 TaskNotify → 阻塞
 *   → 停止喂狗 → 4s 后 IWDG 复位
 */
void MX_IWDG_Init(void)
{
    hiwdg.Instance = IWDG;
    hiwdg.Init.Prescaler = IWDG_PRESCALER_256;
    hiwdg.Init.Window = 4095;   // 最大窗口
    hiwdg.Init.Reload = 500;    // 4 秒超时
    HAL_IWDG_Init(&hiwdg);
}
```

### 9.2 控制环超时检测

```c
// foc_rtos.c — motor 线程内检测控制环是否存活

/*
 * 如果连续 100ms 没有收到控制 ISR 的 TaskNotify，
 * 说明控制环已经卡死 → 触发紧急停机 + 记录故障
 */
static void check_control_loop_alive(Axis_t *axis)
{
    uint32_t missed_count = g_adc_ring.new_sample_count - axis->last_sample_count;

    if (axis->state == AXIS_STATE_CLOSED_LOOP_CONTROL) {
        if (missed_count > 4000) {  // 100ms × 40kHz = 4000个周期
            /* 控制环 100ms 没有产生新样本 → 致命故障 */
            axis->fault |= FAULT_CONTROL_LOOP_TIMEOUT;

            /* 紧急停机 — 写 HRTIM Burst 模式关闭所有输出 */
            HAL_HRTIM_BurstModeStop(&hhrtim1, HRTIM_TIMERINDEX_TIMER_A
                                        | HRTIM_TIMERINDEX_TIMER_B
                                        | HRTIM_TIMERINDEX_TIMER_C);
            /* 强制失能门驱动使能引脚 */
            HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_RESET);

            axis->state = AXIS_STATE_FAULT;
        }
    }
    axis->last_sample_count = g_adc_ring.new_sample_count;
}
```

---

## 10. 完整代码实现

### 10.1 foc_rtos.h

```c
// foc_rtos.h — FreeRTOS + FOC 协同框架头文件
//
// 在 STM32G4 上集成三层时序模型：
//   Layer 1: ADC 采样中断 (Prio 1)
//   Layer 2: FOC 控制中断 (Prio 2)
//   Layer 3: FreeRTOS 应用线程 (Prio 3-5 FreeRTOS → 6-8 NVIC)

#ifndef FOC_RTOS_H
#define FOC_RTOS_H

#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ── NVIC 优先级 (数值越小优先级越高) ── */
#define IRQ_PRIO_HW_FAULT      0
#define IRQ_PRIO_ADC_SAMPLE    1
#define IRQ_PRIO_FOC_CONTROL   2
#define IRQ_PRIO_CAN_SYNC0     3
#define IRQ_PRIO_CAN_RX        4
#define IRQ_PRIO_ESC_IRQ       4
#define IRQ_PRIO_UART          5
#define IRQ_PRIO_HRTIM_UPDATE  5
#define IRQ_PRIO_SYSTICK       15

/* ── 控制参数 ── */
#define PWM_FREQ_HZ             20000   // PWM 载波频率
#define CONTROL_FREQ_HZ         40000   // 控制环频率 (双更新)
#define CONTROL_PERIOD_US       25      // 控制周期 (μs)
#define MOTOR_LOOP_FREQ_HZ      1000    // 状态机频率
#define MOTOR_LOOP_DIVIDER      40      // 控制环÷motor环

/* ── ADC 缓冲 ── */
#define ADC_SAMPLE_BUF_SIZE     8

typedef struct {
    float ia, ib, ic;       // 相电流 [A]
    float vbus;             // 母线电压 [V]
    uint32_t timestamp;     // DWT_CYCCNT
} ADC_Sample_t;

/* ── FOC RTOS 上下文 ── */
typedef struct {
    /* 中断层 */
    ADC_Sample_t adc_ring[ADC_SAMPLE_BUF_SIZE];
    volatile uint32_t adc_wr_idx;
    uint32_t adc_rd_idx;
    volatile uint32_t new_sample_cnt;

    /* 线程层 */
    TaskHandle_t motor_task;
    TaskHandle_t canopen_task;
    TaskHandle_t diag_task;
    QueueHandle_t telemetry_q;

    /* 诊断 */
    uint32_t max_control_time_us;
    uint32_t overrun_count;
    bool control_loop_alive;

    /* 控制环步序号 (主ISR递增，线程可读) */
    volatile uint32_t control_loop_cnt;
} FOC_RTOS_t;

/* ── API ── */
void foc_rtos_init(FOC_RTOS_t *ctx);
void foc_rtos_start(FOC_RTOS_t *ctx);
void foc_rtos_set_fault(uint32_t axis, uint32_t fault_code);
bool foc_rtos_is_control_loop_alive(FOC_RTOS_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* FOC_RTOS_H */
```

### 10.2 foc_rtos.c — 核心实现

```c
// foc_rtos.c — 核心实现

#include "foc_rtos.h"
#include "foc.h"
#include "encoder.h"
#include "observer.h"
#include "current_sense.h"
#include "main.h"               // STM32CubeMX 生成

static FOC_RTOS_t g_foc_rtos;
static FOC_t g_foc[2];
static Observer_t g_obs[2];
static Encoder_t g_enc[2];
extern CurrentSenseConfig_t g_cs_cfg[2];

/* ── 前向声明 ── */
static void motor_task(void *pv);
static void canopen_task(void *pv);
static void diag_task(void *pv);

/* ── FreeRTOS 钩子 ── */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    /* 栈溢出 — 致命故障，记录后硬件停机 */
    g_foc_rtos.control_loop_alive = false;
    HAL_HRTIM_BurstModeStop(&hhrtim1,
        HRTIM_TIMERINDEX_TIMER_A | HRTIM_TIMERINDEX_TIMER_B |
        HRTIM_TIMERINDEX_TIMER_C);
    __disable_irq();
    while (1) { /* 闪烁 LED 报错 */ }
}

/* ================================================================
 *  初始化
 * ================================================================ */
void foc_rtos_init(FOC_RTOS_t *ctx)
{
    /* ── 使能 DWT 周期计数器 (用于性能测量) ── */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* ── ADC 缓冲初始化 ── */
    memset(ctx->adc_ring, 0, sizeof(ctx->adc_ring));
    ctx->adc_wr_idx = 0;
    ctx->adc_rd_idx = 0;
    ctx->new_sample_cnt = 0;
    ctx->control_loop_cnt = 0;
    ctx->control_loop_alive = false;
    ctx->max_control_time_us = 0;
    ctx->overrun_count = 0;

    /* ── 遥测队列 (motor → CANopen) ── */
    ctx->telemetry_q = xQueueCreate(16, sizeof(TelemetryMsg_t));

    /* ── 创建线程 ── */
    xTaskCreate(motor_task,    "motor",    STACK_MOTOR,
                &g_foc[0],     PRIO_MOTOR,  &ctx->motor_task);
    xTaskCreate(canopen_task,  "canopen",  STACK_CANOPEN,
                NULL,          PRIO_CANOPEN,&ctx->canopen_task);
    xTaskCreate(diag_task,     "diag",     STACK_DIAG,
                NULL,          PRIO_DIAG,   &ctx->diag_task);
}

void foc_rtos_start(FOC_RTOS_t *ctx)
{
    /* ── 使能中断 ── */
    HAL_NVIC_SetPriority(HRTIM_TIMER_E_IRQn, IRQ_PRIO_FOC_CONTROL, 0);
    HAL_NVIC_EnableIRQ(HRTIM_TIMER_E_IRQn);

    HAL_NVIC_SetPriority(ADC1_2_IRQn, IRQ_PRIO_ADC_SAMPLE, 0);
    HAL_NVIC_EnableIRQ(ADC1_2_IRQn);

    /* ── 使能 COMP 中断 (硬件过流) ── */
    HAL_NVIC_SetPriority(COMP1_2_3_IRQn, IRQ_PRIO_HW_FAULT, 0);
    HAL_NVIC_EnableIRQ(COMP1_2_3_IRQn);
    HAL_NVIC_SetPriority(COMP4_5_6_IRQn, IRQ_PRIO_HW_FAULT, 0);
    HAL_NVIC_EnableIRQ(COMP4_5_6_IRQn);

    /* ── 启动 HRTIM 计数器 ── */
    HAL_HRTIM_WaveformCounterStart(&hhrtim1,
        HRTIM_TIMERID_MASTER | HRTIM_TIMERID_TIMER_A |
        HRTIM_TIMERID_TIMER_B | HRTIM_TIMERID_TIMER_C |
        HRTIM_TIMERID_TIMER_D | HRTIM_TIMERID_TIMER_E);
    HAL_HRTIM_WaveformOutputStart(&hhrtim1,
        HRTIM_OUTPUT_TA1 | HRTIM_OUTPUT_TA2 |
        HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2 |
        HRTIM_OUTPUT_TC1 | HRTIM_OUTPUT_TC2);

    ctx->control_loop_alive = true;

    /* ── 启动 FreeRTOS 调度器 (此函数不返回) ── */
    vTaskStartScheduler();
    /* 永远不会到达这里 */
}

/* ================================================================
 *  FreeRTOS 任务实现
 * ================================================================ */
static void motor_task(void *pv)
{
    Axis_t *axis = (Axis_t *)pv;
    uint32_t notif;
    TickType_t last_wdg_feed = xTaskGetTickCount();

    /* 外设初始化 (已在 MX_xxx 中完成，此处配置应用层) */
    encoder_init(&g_enc[0]);
    observer_init(&g_obs[0]);
    foc_init(&g_foc[0]);

    for (;;) {
        /* 阻塞等待控制环 ISR 通知 (超时 5ms) */
        notif = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));

        if (notif == 0) {
            /* 超时 — 控制环 ISR 可能卡死 */
            g_foc_rtos.control_loop_alive = false;
            /* 紧急停机 */
            HAL_HRTIM_BurstModeStop(&hhrtim1,
                HRTIM_TIMERINDEX_TIMER_A | HRTIM_TIMERINDEX_TIMER_B |
                HRTIM_TIMERINDEX_TIMER_C);
            continue;
        }

        /* 看门狗喂狗 */
        if ((xTaskGetTickCount() - last_wdg_feed) >= pdMS_TO_TICKS(500)) {
            HAL_IWDG_Refresh(&hiwdg);
            last_wdg_feed = xTaskGetTickCount();
        }

        /* 状态机处理 */
        switch (axis->state) {
        case AXIS_STATE_IDLE:
            break;
        case AXIS_STATE_STARTUP_SEQUENCE:
            motor_startup_step(axis);
            break;
        case AXIS_STATE_MOTOR_CALIBRATION:
            motor_calibration_step(axis);
            break;
        case AXIS_STATE_ENCODER_CALIBRATION:
            encoder_calibration_step(axis);
            break;
        case AXIS_STATE_CLOSED_LOOP_CONTROL:
            axis_closed_loop_tick(axis);
            break;
        default:
            break;
        }

        /* 每 100ms 发送遥测到 CANopen 线程 */
        static uint32_t tele_tick = 0;
        if (++tele_tick >= 100) {
            tele_tick = 0;
            TelemetryMsg_t msg;
            axis_build_telemetry(axis, &msg);
            xQueueSend(g_foc_rtos.telemetry_q, &msg, 0);
        }
    }
}

static void canopen_task(void *pv)
{
    /* CANopen 协议栈主循环 (参考 D07) */
    canopen_init();
    TelemetryMsg_t tele_msg;

    for (;;) {
        uint32_t notif = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));

        if (notif & CANOPEN_NOTIFY_SYNC) {
            canopen_process_sync();
        }

        /* 处理遥测队列 (非阻塞) */
        while (xQueueReceive(g_foc_rtos.telemetry_q, &tele_msg, 0) == pdPASS) {
            canopen_update_tpdo(&tele_msg);
        }

        /* 处理 CANopen 协议栈 */
        canopen_process();
    }
}

static void diag_task(void *pv)
{
    uint32_t last_loop_cnt = 0;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));  // 1秒周期

        uint32_t current_loop_cnt = g_foc_rtos.control_loop_cnt;
        uint32_t loops_per_sec = current_loop_cnt - last_loop_cnt;

        /* 检查控制环频率 */
        if (loops_per_sec < CONTROL_FREQ_HZ * 0.95) {
            g_foc_rtos.overrun_count++;
        }
        last_loop_cnt = current_loop_cnt;

        /* 检查过流故障 */
        if (g_foc[0].fault & FAULT_OVERCURRENT) {
            /* 锁定故障，需手动清除 */
        }
    }
}
```

---

## 11. 上板验证：GPIO 翻转测时序

精确测量 ISR 执行时间的最简单方法——翻转一个 GPIO 引脚并用示波器测脉宽：

```c
// 在控制 ISR 中插入 GPIO 翻转
void HRTIM_TIMER_E_IRQHandler(void)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);   // 拉高 (开始)
    
    /* ... 控制环代码 ... */
    
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET); // 拉低 (结束)
    // PB0 的高电平脉宽 = 控制 ISR 执行时间
}
```

**验证清单**：

| 测试项 | 方法 | 期望值 |
|--------|------|--------|
| ADC ISR 执行时间 | PB0 翻转测脉宽 | <3μs |
| 控制 ISR 执行时间 | PB1 翻转测脉宽 | <18μs |
| 控制环周期抖动 | 测 PB1 下降沿间隔 | <±0.5μs |
| 中断嵌套 | 在控制 ISR 中仿真 CAN 中断 | 控制 ISR 不被抢占 |
| FreeRTOS 栈水位 | `uxTaskGetStackHighWaterMark()` | >100 字剩余 |
| CPU 负载 | idle 线程计数器 | <50% |

---

## 12. 常见陷阱与诊断

| 陷阱 | 症状 | 根因 | 解决方案 |
|------|------|------|---------|
| **NVIC 优先级配置反了** | FreeRTOS 断言失败 (`configASSERT`)，提示 `ISR priority too low` | NVIC 优先级数值越小越高；FreeRTOS `configMAX_SYSCALL_INTERRUPT_PRIORITY=5`，Prio 0-4 调用 API 会触发断言 | 确保 `HAL_NVIC_SetPriority` 的值 ≥ 5 |
| **控制 ISR 中用了 FreeRTOS API** | HardFault (INVSTATE 或 UNALIGNED) | Prio 0-2 中断调用了 `xSemaphoreGiveFromISR` 但 FreeRTOS 系统滴答还没初始化 | 确保在 `portDISABLE_INTERRUPTS` 之外配置，或使用 `xTaskNotifyFromISR`（它检查 BASEPRI） |
| **浮点上下文未保存** | 偶发性电流计算错误（值偏大 100 倍或 NaN） | FreeRTOS 任务切换时未保存 FPU 寄存器 | 确保 `configUSE_TASK_FPU_SUPPORT=2`，并且 ISR 中不修改 FPSCR |
| **TaskNotify 丢通知** | motor 线程偶发延迟 >5ms | `ulTaskNotifyTake(pdTRUE, ...)` 清除了所有位，但多个 ISR 同时设置不同通知位时丢失 | 改用 `xTaskNotifyWait(0, 0xFFFFFFFF, &bits, timeout)` 而非 `ulTaskNotifyTake` |
| **DMA 与 ISR 数据竞争** | 读到的 ADC 规则组数据不正确 | DMA 正在搬运时 CPU 读同一个 buffer | 使用双缓冲 (ping-pong) 或仅在 DMA HT/TC 中断中交换指针 |
| **CORDIC 协处理器竞争** | 角度估计偶发错误 | 控制 ISR 和 motor 线程同时调用 CORDIC 导致结果交叉 | 在 `cordinate_atan2()` 外加临界区 `taskENTER_CRITICAL_FROM_ISR` / 或只用中断中调用 CORDIC |
| **看门狗误触发** | 启动阶段 4 秒后复位 | `HAL_Delay()` 阻止喂狗（`motor_task` 被阻塞） | 启动校准阶段在状态机每个 step 内喂狗，不能用 `HAL_Delay()` |
| **Burst DMA 与 HRTIM CMP4 冲突** | PWM 波形异常（占空比翻转） | 向 CMP1 写入时恰好被预加载影子寄存器覆盖 | 使用 `HRTIM_TIMER_PRELOAD_DISABLE` 模式，手动控制更新时机 |

> **下一步**：FreeRTOS 协同框架验证后，阅读 [D-S5-Flash参数持久化存储](D-S5-Flash参数持久化存储.md)，实现配置参数的可靠存储与上电恢复。
