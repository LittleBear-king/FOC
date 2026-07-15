# VESC 脚本与扩展系统参考手册

## 文档信息

| 项目 | 内容 |
|------|------|
| **文档编号** | 11 |
| **文档主题** | VESC 脚本与扩展系统 |
| **对标项目** | STM32G4_FOC_template 上位机开发 |
| **日期** | 2026-07-15 |

---

## 目录

1. [脚本系统概述](#1-脚本系统概述)
2. [LispBM 嵌入式脚本引擎](#2-lispbm-嵌入式脚本引擎)
3. [LispBM VESC 扩展 API](#3-lispbm-vesc-扩展-api)
4. [LispBM 脚本示例库](#4-lispbm-脚本示例库)
5. [QML 脚本系统](#5-qml-脚本系统)
6. [动态 UI 注入 (HwUi/AppUi)](#6-动态-ui-注入-hwuiappui)
7. [VESC Package 系统](#7-vesc-package-系统)
8. [脚本编辑器实现](#8-脚本编辑器实现)
9. [脚本通信协议](#9-脚本通信协议)
10. [STM32G4 项目扩展建议](#10-stm32g4-项目扩展建议)

---

## 1. 脚本系统概述

### 1.1 双脚本引擎架构

VESC 的脚本系统包含两个独立但互补的引擎：

```
┌──────────────────────────────────────────────────────┐
│                  VESC 脚本系统                        │
├──────────────────────────────────────────────────────┤
│                                                      │
│  ┌────────────────────┐  ┌──────────────────────┐    │
│  │   LispBM 引擎      │  │   QML 引擎            │    │
│  │  (运行在 VESC 上)   │  │  (运行在 VESC Tool 上) │   │
│  ├────────────────────┤  ├──────────────────────┤    │
│  │ 用途:              │  │ 用途:                │    │
│  │ - 实时控制算法      │  │ - 自定义 UI           │    │
│  │ - 硬件 I/O 操作     │  │ - 仪表盘定制          │    │
│  │ - 事件驱动响应      │  │ - 数据可视化          │    │
│  │ - 通信协议处理      │  │ - 用户交互            │    │
│  ├────────────────────┤  ├──────────────────────┤    │
│  │ 运行环境:           │  │ 运行环境:             │    │
│  │ - ARM Cortex-M     │  │ - 桌面/移动 Qt        │    │
│  │ - 实时操作系统(可选) │  │ - QQmlEngine          │    │
│  │ - 资源受限          │  │ - VescIf 单例         │    │
│  └────────────────────┘  └──────────────────────┘    │
│                                                      │
│  二者通过 VESC 协议通信：                               │
│  LispBM ←→ COMM_LISP_* 系列命令 ←→ VescInterface     │
│  QML    ←→ VescIf 单例 (即时访问 Commands API)       │
│                                                      │
└──────────────────────────────────────────────────────┘
```

### 1.2 集成架构

```
┌──────────────────────────────────────────────────────────┐
│                     VESC Tool                             │
│  ┌───────────────┐  ┌──────────────┐  ┌──────────────┐  │
│  │  PageScripting │  │  PageLisp    │  │ QML Preview  │  │
│  │  (QML 编辑器)   │  │  (Lisp 编辑器)│  │ (QQuickWidget)│  │
│  └───────┬───────┘  └──────┬───────┘  └──────┬───────┘  │
│          │                 │                  │          │
│          └─────────────────┼──────────────────┘          │
│                            │                              │
│                     ┌──────┴──────┐                      │
│                     │ VescInterface│                      │
│                     └──────┬──────┘                      │
│                            │ COMM_LISP_* / COMM_QML_*    │
├────────────────────────────┼──────────────────────────────┤
│                     VESC 固件                              │
│  ┌────────────────────────┴──────────────────────────┐   │
│  │  ┌─────────────┐  ┌──────────────┐  ┌──────────┐ │   │
│  │  │ LispBM VM    │  │ Event System │  │ QML Store │ │   │
│  │  │ - 解释器     │  │ - CAN 事件   │  │ - Flash   │ │   │
│  │  │ - GC         │  │ - 定时器事件 │  │ - 文件系统│ │   │
│  │  │ - 线程调度    │  │ - GPIO 事件   │  │         │ │   │
│  │  └──────┬──────┘  └──────┬───────┘  └──────────┘ │   │
│  │         │                │                         │   │
│  │         └────────────────┼─────────────────────────┘   │
│  │                          │                             │
│  │                   ┌──────┴──────┐                      │
│  │                   │ mc_interface │                     │
│  │                   │ (电机控制 API)│                     │
│  │                   └─────────────┘                      │
│  └──────────────────────────────────────────────────────┘  │
└──────────────────────────────────────────────────────────┘
```

### 1.3 适用场景对比

| 场景 | LispBM | QML |
|------|--------|-----|
| 实时电流/速度控制 | ✅ 最佳 | ❌ 不适合（PC 延迟） |
| 自定义控制算法 | ✅ 最佳 | ❌ |
| 事件响应 (CAN, GPIO) | ✅ 最佳 | ❌ |
| 自定义仪表盘 UI | ❌ | ✅ 最佳 |
| 数据可视化 | ❌ | ✅ 最佳 |
| 用户交互 (按钮/滑块) | ❌ | ✅ 最佳 |
| 平衡车控制 | ✅ 最佳 | ❌ |
| LED 灯带控制 | ✅ | ❌ |
| 数据记录 | ✅ (VESC 本地) | ✅ (PC 端) |
| 参数配置界面 | ❌ | ✅ 最佳 |

---

## 2. LispBM 嵌入式脚本引擎

### 2.1 LispBM 简介

LispBM (Lisp for Bare Metal) 是一个专为资源受限的嵌入式系统设计的 Lisp 方言。它运行在 VESC 的 STM32 微控制器上，占用极少的内存和 Flash。

| 特性 | 说明 |
|------|------|
| **语言类型** | Lisp-1 方言 (Scheme 风格) |
| **数值类型** | 28-bit 有符号整数 + 浮点数支持 |
| **内存管理** | 标记-清除 垃圾回收 (GC) |
| **并发模型** | 绿色线程 (cooperative, 无抢占) |
| **堆大小** | 可配置，默认 16-64 KB |
| **Flash 存储** | 编译代码可持久化到 Flash |
| **C 扩展** | 支持通过 C 函数扩展 |

### 2.2 LispBM 基本语法

```lisp
;;; ===== 基本数据类型 =====

;; 整数 (28-bit signed)
42
-100
#x1A  ;; 十六进制

;; 浮点数
3.14
-0.001

;; 布尔值
t     ;; true
nil   ;; false (同时也是空列表)

;; 字符串 (在 VESC 扩展中支持)
"Hello VESC"

;; 字节数组（用于二进制数据）
#(0x01 0x02 0x03 0xFF)

;;; ===== 基本操作 =====

;; 算术
(+ 1 2 3)        ;; → 6
(- 10 3 2)       ;; → 5
(* 2 3 4)        ;; → 24
(/ 100 3)        ;; → 33 (整数除法)

;; 比较
(= 1 1)          ;; → t
(> 5 3)          ;; → t
(< 2 1)          ;; → nil

;; 条件
(if (> speed 1000)
    (set-duty 0.5)
    (set-duty 0.1))

(cond
  ((< voltage 10.0) (set-duty 0.0))
  ((> temp 80.0)    (set-duty 0.2))
  (t                (set-duty 0.8)))

;;; ===== 函数定义 =====

;; 命名函数
(defun square (x)
  (* x x))

;; Lambda (匿名函数)
(lambda (x) (* x x))

;; 局部变量绑定
(let ((a 10)
      (b 20))
  (+ a b))        ;; → 30

;;; ===== 列表操作 =====

;; 创建列表
(list 1 2 3)
'(1 2 3)          ;; 引用（不评估）

;; 列表操作
(car '(1 2 3))   ;; → 1 (first)
(cdr '(1 2 3))   ;; → (2 3) (rest)
(cons 0 '(1 2))  ;; → (0 1 2) (prepend)

;;; ===== 递归 =====
(defun factorial (n)
  (if (= n 0)
      1
      (* n (factorial (- n 1)))))
```

### 2.3 并发编程（绿色线程）

```lisp
;;; ===== 绿色线程 (Cooperative Multitasking) =====

;; 创建线程
(spawn 'my-thread          ;; 线程名称
  (lambda ()
    (loopwhile t
      (progn
        (set-current 5.0)   ;; 设置电流
        (sleep 0.1)         ;; 睡眠 100ms (yield)
        (set-current -5.0)
        (sleep 0.1)))))

;; 线程间通信（通过全局变量 + yield）
(defvar shared-data 0)

(spawn 'producer
  (lambda ()
    (loopwhile t
      (progn
        (setq shared-data (get-rpm))
        (yield)))))      ;; 立即 yield 给调度器

(spawn 'consumer
  (lambda ()
    (loopwhile t
      (progn
        (if (> shared-data 5000)
            (set-duty 0.0))  ;; 超速保护
        (sleep 0.05)))))

;; 事件处理
(event-register-handler 'my-handler
  (lambda (event-data)
    (progn
      ;; 处理 CAN 消息或其他硬件事件
      (set-current (car event-data)))))

;; 线程管理
(spawn 'watchdog
  (lambda ()
    (loopwhile t
      (progn
        ;; 检查其他线程是否还在运行
        (sleep 0.5)))))
```

### 2.4 LispBM 运行时监控

VESC Tool 的 PageLisp 页面可以实时监控 LispBM 的运行状态：

```cpp
// 通过 COMM_LISP_GET_STATS 获取 LispBM 统计信息
struct LispStats {
    uint32_t heap_used;         // 堆使用量 [字节]
    uint32_t heap_max;          // 堆最大容量
    uint32_t stack_used;        // 栈使用量
    uint32_t gc_count;          // GC 次数
    uint32_t thread_count;      // 活跃线程数
    uint32_t cpu_usage_percent; // CPU 使用率 [%]
    uint32_t eval_per_second;   // 每秒评估次数
};
```

---

## 3. LispBM VESC 扩展 API

### 3.1 电机控制 API

```lisp
;;; ===== 电机控制命令 =====

;; 占空比控制 (0.0 到 1.0)
(set-duty 0.5)       ;; 50% 占空比

;; 电流控制 [A]
(set-current 10.0)   ;; 10A 目标电流

;; 制动电流 [A]
(set-current-brake 5.0)

;; 相对电流 (-1.0 到 1.0, 根据最大电流缩放)
(set-current-rel 0.3)  ;; 30% 的最大电流

;; 转速控制 [ERPM]
(set-rpm 5000)       ;; 5000 ERPM 目标转速

;; 位置控制 [度]
(set-pos 90.0)       ;; 90° 目标位置

;; 手刹 [A]
(set-handbrake 3.0)

;; 释放电机（停止所有控制）
(release-motor)
```

### 3.2 遥测读取 API

```lisp
;;; ===== 遥测数据读取 =====

;; 获取电池电压 [V]
(get-vin)            ;; → 36.5

;; 获取电机电流 [A]
(get-current)        ;; → 15.2

;; 获取转速 [ERPM]
(get-rpm)            ;; → 12000

;; 获取占空比 [0.0-1.0]
(get-duty)           ;; → 0.75

;; 获取 MOSFET 温度 [°C]
(get-temp-mos)       ;; → 45.3

;; 获取电机温度 [°C]
(get-temp-motor)     ;; → 62.1

;; 获取安时消耗 [Ah]
(get-amp-hours)      ;; → 2.345

;; 获取位置 [度]
(get-pos)            ;; → 180.5

;; 获取 d/q 轴电流
(get-id)             ;; d 轴电流 [A]
(get-iq)             ;; q 轴电流 [A]

;; 获取故障码
(get-fault)          ;; → 0 (FAULT_CODE_NONE)

;; 获取 ADC 值
(get-adc 0)          ;; ADC 通道 0 (归一化 0.0-1.0)
(get-adc 1)          ;; ADC 通道 1
```

### 3.3 配置控制 API

```lisp
;;; ===== 配置读写 =====

;; 读取/设置 FOC 参数
(get-param "foc_current_kp")     ;; 读取电流 Kp
(set-param "foc_current_kp" 0.05) ;; 设置电流 Kp
(get-param "foc_current_ki")
(set-param "foc_current_ki" 150.0)

;; 保存参数到 Flash
(write-param-all)

;; 读取/设置速度 PID
(get-param "s_pid_kp")
(set-param "s_pid_kp" 0.001)
(get-param "s_pid_ki")
(get-param "s_pid_kd")

;; 设置传感器模式
(set-param "foc_sensor_mode" 0)  ;; 0=无感, 1=编码器, 2=霍尔
```

### 3.4 硬件 I/O API

```lisp
;;; ===== GPIO 操作 =====

;; 配置和设置 GPIO
(gpio-configure 0 'pin-mode-output)  ;; 引脚 0 配置为输出
(gpio-write 0 1)                      ;; 引脚 0 输出高电平
(gpio-read 0)                         ;; 读取引脚 0 → 1

;;; ===== CAN 总线 =====

;; 发送标准 CAN 帧 (11-bit ID)
(can-send-sid 0x100 #(0x01 0x02 0x03 0x04))

;; 发送扩展 CAN 帧 (29-bit ID)
(can-send-eid 0x1A2B3C #(0xAA 0xBB 0xCC))

;; CAN 接收（通过事件系统）
(event-register-handler 'can-handler
  (lambda (msg)
    ;; msg 格式: (id . data)
    (let ((id (car msg))
          (data (cdr msg)))
      ;; 处理 CAN 消息
      )))

;;; ===== I2C =====
(i2c-tx-rx addr tx-data rx-len)   ;; I2C 发送+接收

;;; ===== UART =====
(uart-read)                        ;; 读取 UART 数据

;;; ===== SPI =====
(spi-transfer data)                ;; SPI 传输

;;; ===== PWM 输出 =====
(set-servo 0.5)                    ;; 舵机 PWM (0.0-1.0)
```

### 3.5 定时器与系统 API

```lisp
;;; ===== 定时相关 =====

;; 睡眠 [秒] (yield 给其他线程)
(sleep 0.1)            ;; 睡眠 100ms

;; 获取系统时间 [秒]
(get-systime)          ;; → 1234.567

;; 获取毫秒时间
(systime)              ;; → 1234567 (ms)

;;; ===== 系统控制 =====

;; 重启
(reboot)

;; 终端输出 (调试用)
(print "Hello from LispBM! RPM =" (get-rpm))
(prints "Debug value: " (get-current) "\n")

;;; ===== 输入控制接管 =====

;; 从 PPM/ADC 等默认输入接管电机控制
(app-adc-detach)       ;; 接管 ADC 控制
(app-ppm-detach)       ;; 接管 PPM 控制
(app-adc-attach)       ;; 归还 ADC 控制
(app-ppm-attach)       ;; 归还 PPM 控制

;;; ===== 数据记录 =====

;; 初始化绘图（最多 8 个图，每图 2000 点）
(init-plot 8 2000)

;; 添加数据到绘图缓冲区
(plot-add-graph "Current")    ;; 添加名为"Current"的图
(plot-set-graph 0)            ;; 选择第 0 个图
(plot-send-points data-vec)   ;; 发送数据点

;; 发送采样数据
(send-sample-data curr1 curr2 v_phase1 v_phase2)
```

---

## 4. LispBM 脚本示例库

### 4.1 平衡控制器 (balance.lbm)

```lisp
;;; ===== 自平衡控制器 =====
;;; 用于自平衡车辆 / 倒立摆

;; PID 参数
(defvar kp 0.5)
(defvar ki 0.01)
(defvar kd 0.05)

;; 目标角度
(defvar target-angle 0.0)

;; 积分累加器
(defvar integral 0.0)
(defvar last-error 0.0)

;; 从 IMU 获取角度
(defun get-angle ()
  ;; 在 VESC 中，可以使用 (get-imu-roll) 等
  ;; 简化：使用 ADC 读取外接 IMU
  (get-adc 0))  ;; 假设 IMU 角度映射到 ADC0

;; PID 控制器
(defun pid-control (target current dt)
  (let ((error (- target current)))
    (progn
      (setq integral (+ integral (* error dt)))
      (let ((derivative (/ (- error last-error) dt)))
        (progn
          (setq last-error error)
          (+ (* kp error)
             (* ki integral)
             (* kd derivative)))))))

;; 主控制循环
(spawn 'balance-controller
  (lambda ()
    (progn
      ;; 初始化：接管电机控制
      (app-adc-detach)

      (loopwhile t
        (progn
          ;; 获取当前角度
          (let ((angle (get-angle))
                (dt 0.01))  ;; 10ms 控制周期

            ;; 计算 PID 输出
            (let ((output (pid-control target-angle angle dt)))
              ;; 限幅
              (if (> output 20.0) (setq output 20.0))
              (if (< output -20.0) (setq output -20.0))

              ;; 输出到电机
              (set-current output))
            (sleep dt))))))))
```

### 4.2 电机特性分析器 (foc_profile.lbm)

```lisp
;;; ===== FOC 参数自动扫描 =====

(defun scan-rpm-range ()
  (progn
    (init-plot 3 2000)

    ;; 初始化
    (plot-add-graph "RPM")
    (plot-add-graph "Current")
    (plot-add-graph "Duty")

    ;; 扫描转速范围
    (let ((rpm 500))
      (loopwhile (< rpm 10000)
        (progn
          (set-rpm rpm)
          (sleep 1.0)  ;; 等待稳定

          ;; 记录数据点
          (let ((actual-rpm (get-rpm))
                (current (get-current))
                (duty (get-duty)))

            (plot-set-graph 0)
            (plot-send-points (list rpm))
            (plot-set-graph 1)
            (plot-send-points (list current))
            (plot-set-graph 2)
            (plot-send-points (list duty))

            ;; 生成报告
            (prints "RPM: " rpm
                    " Current: " current
                    " Duty: " duty "\n"))

          (setq rpm (+ rpm 500)))))

    ;; 停止
    (set-current 0.0)))
```

### 4.3 LED 灯带控制 (ws2812_native.lbm)

```lisp
;;; ===== WS2812 LED 灯带控制 =====
;;; 使用 VESC Package: lib_ws2812

(import "pkg::ws2812@://vesc_packages/lib_ws2812/ws2812.vescpkg" 'ws2812)
(load-native-lib ws2812)

;; 初始化 LED（50 个 LED，使用引脚 PA0）
(ws2812-init 50 'pin-pa0)

;; 设置单个 LED 颜色 (索引, 红, 绿, 蓝)
(defun set-all-leds (r g b)
  (let ((i 0))
    (loopwhile (< i 50)
      (progn
        (ws2812-set-led i r g b)
        (setq i (+ i 1)))))
  (ws2812-show))

;; 彩虹效果
(spawn 'rainbow
  (lambda ()
    (let ((hue 0))
      (loopwhile t
        (progn
          ;; hue → RGB 转换 (简化)
          (set-all-leds
            (sin hue)          ;; R
            (sin (+ hue 2.1))  ;; G
            (sin (+ hue 4.2))) ;; B
          (setq hue (+ hue 0.1))
          (sleep 0.05))))))
```

---

## 5. QML 脚本系统

### 5.1 QML 脚本概述

QML 脚本允许用户创建自定义 UI，这些 UI 可以运行在 VESC Tool 内部、独立窗口或上传到 VESC 硬件上。

### 5.2 VescIf API for QML

```qml
// VescIf 提供了从 QML 访问 VESC 的完整 API
import QtQuick 2.15

Item {
    // 电机控制
    Component.onCompleted: {
        VescIf.setDuty(0.5)         // 50% 占空比
        VescIf.setCurrent(5.0)      // 5A
        VescIf.setRpm(3000)         // 3000 ERPM
        VescIf.setBrakeCurrent(3.0) // 3A 制动
    }

    // 实时数据（通过属性绑定自动更新）
    Text {
        text: "Voltage: " + VescIf.mcValues.vin.toFixed(1) + " V"
    }
    Text {
        text: "Current: " + VescIf.mcValues.currentMotor.toFixed(2) + " A"
    }
    Text {
        text: "RPM: " + VescIf.mcValues.rpm.toFixed(0)
    }
    Text {
        text: "Temp MOS: " + VescIf.mcValues.tempMos.toFixed(1) + " °C"
    }

    // 配置读写
    Button {
        text: "Read Config"
        onClicked: VescIf.getMcconf()
    }
    Button {
        text: "Write Config"
        onClicked: VescIf.setMcconf()
    }

    // 参数访问
    Text {
        text: "Current KP: " + VescIf.getParam("foc_current_kp")
    }

    // 图表
    Canvas {
        id: myChart
        width: 400; height: 200

        onPaint: {
            var ctx = getContext("2d");
            // 使用 VescIf 的数据绘制自定义图表
            var rpm = VescIf.mcValues.rpm;
            // ... 绘制逻辑
        }
    }
}
```

### 5.3 完整的自定义 QML 仪表盘

```qml
// CustomDashboard.qml - 可上传到 VESC 的自定义仪表盘
import QtQuick 2.15
import QtQuick.Controls 2.15

Rectangle {
    id: root
    color: "#1a1a2e"

    // 实时数据
    property real voltage: VescIf.mcValues.vin
    property real current: VescIf.mcValues.currentMotor
    property real rpm: VescIf.mcValues.rpm
    property real duty: VescIf.mcValues.dutyNow
    property real tempMos: VescIf.mcValues.tempMos
    property real tempMotor: VescIf.mcValues.tempMotor
    property real ampHours: VescIf.mcValues.ampHours

    // 仪表盘布局
    GridLayout {
        columns: 3
        anchors.fill: parent
        anchors.margins: 10

        // 电压表
        GaugeWidget {
            title: "Voltage"
            value: voltage
            minValue: 0
            maxValue: 60
            unit: "V"
            gaugeColor: "#4CAF50"
        }

        // 电流表
        GaugeWidget {
            title: "Current"
            value: current
            minValue: -50
            maxValue: 50
            unit: "A"
            gaugeColor: "#FF9800"
        }

        // 转速表
        GaugeWidget {
            title: "RPM"
            value: rpm
            minValue: 0
            maxValue: 30000
            unit: "RPM"
            gaugeColor: "#2196F3"
        }

        // 温度表
        GaugeWidget {
            title: "MOS Temp"
            value: tempMos
            minValue: 0
            maxValue: 120
            unit: "°C"
            gaugeColor: tempMos > 80 ? "#F44336" : "#4CAF50"
        }

        // 占空比
        GaugeWidget {
            title: "Duty"
            value: duty * 100
            minValue: 0
            maxValue: 100
            unit: "%"
            gaugeColor: "#9C27B0"
        }

        // 安时
        GaugeWidget {
            title: "Ah Used"
            value: ampHours
            minValue: 0
            maxValue: 20
            unit: "Ah"
            gaugeColor: "#00BCD4"
        }
    }
}
```

---

## 6. 动态 UI 注入 (HwUi/AppUi)

### 6.1 概念

VESC 固件可以嵌入自定义 QML 代码，在连接 VESC Tool 时自动加载显示：

```
┌────────────────────────────────────────────────┐
│         硬件自定义 UI (HwUi)                     │
│  - 由硬件制造商在固件中嵌入                      │
│  - 显示硬件特定的信息、品牌、特殊功能              │
│  - 存储在固件 Flash 中                          │
│  - 通过 COMM_QML_READ 获取                      │
├────────────────────────────────────────────────┤
│         应用自定义 UI (AppUi)                    │
│  - 由用户通过 VESC Package 安装                  │
│  - 显示应用特定的仪表盘和控制面板                 │
│  - 存储在配置 Flash 区域                         │
│  - 支持 QMLUI_HW_FULLSCREEN / APP_FULLSCREEN   │
└────────────────────────────────────────────────┘
```

### 6.2 固件端配置

```c
// conf_general.h - 固件端配置
#define QMLUI_SOURCE_HW    "qml_hw_myboard.c"   // 硬件 QML 源文件
#define QMLUI_SOURCE_APP   "qml_app_default.c"  // 默认应用 QML
#define QMLUI_HW_FULLSCREEN  0   // 硬件 UI 非全屏（嵌入 SwipeView 中）
#define QMLUI_APP_FULLSCREEN  1  // 应用 UI 全屏（隐藏其他页面）
```

### 6.3 QML 嵌入与提取

```cpp
// 上行：从 VESC 读取嵌入的 QML
void Commands::getQmlHw() {
    VByteArray vb;
    vb.vbAppendInt8(COMM_QML_READ);
    vb.vbAppendInt8(0);  // 0 = 硬件 QML
    emit sendPacket(vb);
}

// 下行：处理来自 VESC 的 QML 数据
void Commands::processQmlData(VByteArray &vb) {
    int type = vb.vbPopFrontInt8();      // 0=HW, 1=APP
    int offset = vb.vbPopFrontInt32();   // 数据偏移
    QByteArray chunk = vb.vbPopFrontAll(); // QML 数据块

    QmlUi *qmlUi = getQmlUiInstance();
    if (type == 0) {
        qmlUi->appendHwQmlData(offset, chunk);
    } else {
        qmlUi->appendAppQmlData(offset, chunk);
    }
}
```

---

## 7. VESC Package 系统

### 7.1 Package 生命周期

```
创建阶段:
  开发者编写 LispBM + QML → 打包成 .vescpkg (ZIP)

分发阶段:
  .vescpkg 上传到 VESC Package Store 或本地分发

安装阶段:
  VESC Tool → CodeLoader → Erase → Write → Verify

运行阶段:
  固件启动 → 加载 LispBM 到 VM → 启动线程
  VESC Tool 连接 → 加载 QML → 渲染 UI

卸载阶段:
  VESC Tool → CodeLoader → Erase → 验证已清除
```

### 7.2 Package 库导入机制

```lisp
;; 从 VESC Package Store 导入库
(import "pkg::ws2812@://vesc_packages/lib_ws2812/ws2812.vescpkg" 'ws2812)
(load-native-lib ws2812)

;; 导入本地库
(import "pkg::myutils@local:myutils.vescpkg" 'myutils)

;; 使用导入的库
(myutils:init-hardware)
(myutils:read-sensor 0)
```

### 7.3 Package Store 架构

```
┌────────────────────────────────────────────┐
│         VESC Package Store                 │
│         (vesc-project.com/packages)        │
├────────────────────────────────────────────┤
│                                            │
│  包分类:                                    │
│  ├── Applications (应用)                    │
│  │   ├── Balance Controller               │
│  │   ├── PAS Sensor Reader                │
│  │   ├── LED Strip Controller             │
│  │   └── Data Logger                      │
│  ├── Libraries (库)                        │
│  │   ├── lib_ws2812                       │
│  │   ├── lib_can_utils                    │
│  │   ├── lib_math                         │
│  │   └── lib_io                           │
│  └── UI Themes (主题)                      │
│      ├── Racing Dashboard                 │
│      └── Battery Monitor                  │
│                                            │
│  API:                                      │
│  - GET /api/packages/list                 │
│  - GET /api/packages/{name}/info          │
│  - GET /api/packages/{name}/download      │
│  - POST /api/packages/upload              │
│                                            │
└────────────────────────────────────────────┘
```

---

## 8. 脚本编辑器实现

### 8.1 LispBM 编辑器

```cpp
class PageLisp : public QWidget {
    Q_OBJECT

private:
    QTabWidget *mTabWidget;
    QCodeEditor *mEditor;             // 代码编辑器
    QCodeEditor *mRepl;               // REPL 交互区域

    // LispBM 专用组件
    LispHighlighter *mHighlighter;    // 语法高亮
    QLispCompleter *mCompleter;       // 代码补全

    // 运行时监控
    QLabel *mCpuLabel;                // CPU 使用率
    QLabel *mHeapLabel;               // 堆使用情况
    QLabel *mThreadsLabel;             // 线程数
    QLabel *mGcLabel;                 // GC 次数

    // 工具栏按钮
    QPushButton *mUploadBtn;          // 上传 (持久化)
    QPushButton *mStreamBtn;          // 流式执行 (RAM)
    QPushButton *mEraseBtn;           // 擦除
    QPushButton *mRunBtn;             // 运行
    QPushButton *mStopBtn;            // 停止

public:
    void uploadLispCode() {
        QString code = mEditor->toPlainText();
        QByteArray data = code.toUtf8();

        // 压缩（如果需要）
        QByteArray compressed = compressLzo(data);

        // 擦除旧代码
        mCommands->lispEraseCode();

        // 分块写入
        const int CHUNK_SIZE = 512;
        for (int i = 0; i < compressed.size(); i += CHUNK_SIZE) {
            QByteArray chunk = compressed.mid(i,
                qMin(CHUNK_SIZE, compressed.size() - i));
            mCommands->lispWriteCode(i, chunk);
        }
    }
};
```

### 8.2 语法高亮

```cpp
class LispHighlighter : public QSyntaxHighlighter {
public:
    LispHighlighter(QTextDocument *parent) : QSyntaxHighlighter(parent) {
        // 关键字 (蓝色)
        QTextCharFormat keywordFormat;
        keywordFormat.setForeground(QColor("#569CD6"));
        keywordFormat.setFontWeight(QFont::Bold);
        QStringList keywords = {
            "defun", "defvar", "lambda", "let", "if", "cond",
            "progn", "loopwhile", "setq", "spawn", "sleep",
            "yield", "import", "load-native-lib"
        };
        for (const auto &kw : keywords) {
            mRules.append({QRegularExpression("\\b" + kw + "\\b"), keywordFormat});
        }

        // 数字 (绿色)
        QTextCharFormat numberFormat;
        numberFormat.setForeground(QColor("#B5CEA8"));
        mRules.append({QRegularExpression("\\b[0-9]+\\b"), numberFormat});
        mRules.append({QRegularExpression("\\b[0-9]+\\.[0-9]+\\b"), numberFormat});

        // 字符串 (橙色)
        QTextCharFormat stringFormat;
        stringFormat.setForeground(QColor("#CE9178"));
        mRules.append({QRegularExpression("\"[^\"]*\""), stringFormat});

        // 注释 (灰色/绿色)
        QTextCharFormat commentFormat;
        commentFormat.setForeground(QColor("#6A9955"));
        mRules.append({QRegularExpression(";;;.*"), commentFormat});
        mRules.append({QRegularExpression(";.*"), commentFormat});

        // 括号匹配
        QTextCharFormat parenFormat;
        parenFormat.setForeground(QColor("#D4D4D4"));
        mRules.append({QRegularExpression("[()]"), parenFormat});
    }

protected:
    void highlightBlock(const QString &text) override {
        for (const auto &rule : mRules) {
            auto matches = rule.pattern.globalMatch(text);
            while (matches.hasNext()) {
                auto match = matches.next();
                setFormat(match.capturedStart(), match.capturedLength(), rule.format);
            }
        }
    }

private:
    struct HighlightRule {
        QRegularExpression pattern;
        QTextCharFormat format;
    };
    QVector<HighlightRule> mRules;
};
```

---

## 9. 脚本通信协议

### 9.1 LispBM 相关命令

| 命令 ID | 枚举名 | 方向 | 描述 |
|---------|--------|------|------|
| ~36+ | COMM_LISP_READ_CODE | PC→VESC | 读取已存储的 LispBM 代码 |
| ~37+ | COMM_LISP_WRITE_CODE | PC→VESC | 写入 LispBM 代码块 |
| ~38+ | COMM_LISP_ERASE_CODE | PC→VESC | 擦除已存储的 LispBM 代码 |
| ~39+ | COMM_LISP_SET_RUNNING | PC→VESC | 启动/停止 LispBM 执行 |
| ~40+ | COMM_LISP_GET_STATS | PC→VESC | 获取运行时统计信息 |
| ~41+ | COMM_LISP_STREAM_CODE | PC→VESC | 流式传输代码（RAM 执行） |

### 9.2 QML 相关命令

| 命令 ID | 枚举名 | 方向 | 描述 |
|---------|--------|------|------|
| ~42+ | COMM_QML_ERASE | PC→VESC | 擦除存储的 QML 代码 |
| ~43+ | COMM_QML_WRITE | PC→VESC | 写入 QML 代码块 |
| ~44+ | COMM_QML_READ | PC→VESC | 读取 QML 代码 |
| ~45+ | COMM_CUSTOM_APP_DATA | 双向 | 自定义应用数据交换 |

### 9.3 LispBM 命令实现

```cpp
// 写入 LispBM 代码
void Commands::lispWriteCode(int offset, const QByteArray &data) {
    VByteArray vb;
    vb.vbAppendInt8(COMM_LISP_WRITE_CODE);
    vb.vbAppendInt32(offset);           // 写入偏移
    vb.vbAppendInt16(data.size());      // 数据大小
    vb.append(data);                     // 代码数据
    emit sendPacket(vb);
}

// 读取 LispBM 代码
void Commands::lispReadCode() {
    VByteArray vb;
    vb.vbAppendInt8(COMM_LISP_READ_CODE);
    emit sendPacket(vb);
}

// 擦除 LispBM 代码
void Commands::lispEraseCode() {
    VByteArray vb;
    vb.vbAppendInt8(COMM_LISP_ERASE_CODE);
    emit sendPacket(vb);
}

// 设置运行状态
void Commands::lispSetRunning(bool running) {
    VByteArray vb;
    vb.vbAppendInt8(COMM_LISP_SET_RUNNING);
    vb.vbAppendInt8(running ? 1 : 0);
    emit sendPacket(vb);
}

// 获取统计信息
void Commands::lispGetStats() {
    VByteArray vb;
    vb.vbAppendInt8(COMM_LISP_GET_STATS);
    emit sendPacket(vb);
}
```

---

## 10. STM32G4 项目扩展建议

### 10.1 脚本引擎选型

为 STM32G4 项目选择嵌入式脚本引擎的建议：

| 引擎 | RAM | Flash | 速度 | 生态 | 推荐 |
|------|-----|-------|------|------|------|
| **LispBM** | ~16KB | ~32KB | 中 | VESC 生态 | ★★★★★ |
| **MicroPython** | >64KB | >256KB | 慢 | Python 生态 | ★★☆☆☆ |
| **Lua (eLua)** | ~20KB | ~40KB | 快 | Lua 生态 | ★★★★☆ |
| **JerryScript** | >32KB | >64KB | 中 | JS 生态 | ★★★☆☆ |
| **自定义字节码** | ~4KB | ~8KB | 极快 | 自建 | ★★★☆☆ |
| **无脚本引擎** | 0 | 0 | N/A | N/A | ★★★☆☆ |

**推荐**: LispBM（如果希望兼容 VESC 生态）或 Lua（更好的通用性和性能）。

### 10.2 QML 替代方案

如果使用 Qt 开发上位机，可以考虑：

| 方案 | 优点 | 缺点 |
|------|------|------|
| **Qt Quick/QML** | 与 VESC Tool 完全相同，动态性最好 | 学习曲线较陡 |
| **Qt Widgets** | 传统桌面体验，易于开发 | 不支持动态 UI 注入 |
| **Web 引擎 (WebView + HTML/JS)** | Web 技术栈，大量现成库 | 性能开销大 |
| **Dear ImGui** | 极快速开发，嵌入式友好 | 风格有限 |
| **静态 JSON 配置 UI** | 最简单，无需脚本引擎 | 功能受限 |

### 10.3 最小化扩展方案

如果资源有限，建议先实现以下最小化扩展功能：

```
Phase 1: 命令配置
  - JSON 格式的参数定义文件
  - 动态生成参数编辑 UI
  - 读写参数到设备

Phase 2: 实时数据自定义
  - 可配置的仪表盘布局
  - 用户可选择显示哪些数据
  - 保存/加载配置文件

Phase 3: 简单宏/脚本
  - 命令序列录制
  - 基于 JSON 的条件触发
  - 定时自动执行

Phase 4: 完整脚本支持
  - 集成脚本引擎
  - 自定义 UI 功能
  - 包分发系统
```

### 10.4 通信协议扩展设计

```cpp
// 为 STM32G4 项目设计的扩展协议

// 自定义命令 ID 空间
enum CustomCommandId {
    CMD_CUSTOM_BASE = 0x40,  // 自定义命令起始

    // 脚本相关
    CMD_SCRIPT_WRITE = 0x40,
    CMD_SCRIPT_READ = 0x41,
    CMD_SCRIPT_ERASE = 0x42,
    CMD_SCRIPT_RUN = 0x43,
    CMD_SCRIPT_STOP = 0x44,
    CMD_SCRIPT_GET_STATS = 0x45,

    // UI 相关
    CMD_UI_WRITE = 0x48,
    CMD_UI_READ = 0x49,
    CMD_UI_ERASE = 0x4A,

    // 高级电机控制
    CMD_LAUNCH_PROFILE = 0x50,   // 启动预定义运动曲线
    CMD_ABORT_PROFILE = 0x51,    // 中止运动曲线
    CMD_SET_TRAJECTORY = 0x52,   // 设置轨迹参数
};
```

---

## 附录 A: LispBM 标准函数速查

| 类别 | 函数 | 描述 |
|------|------|------|
| 算术 | `+`, `-`, `*`, `/`, `mod`, `abs` | 基本运算 |
| 比较 | `=`, `>`, `<`, `>=`, `<=`, `eq` | 比较运算 |
| 逻辑 | `and`, `or`, `not` | 逻辑运算 |
| 条件 | `if`, `cond`, `when`, `unless` | 条件分支 |
| 列表 | `car`, `cdr`, `cons`, `list`, `length` | 列表操作 |
| 变量 | `defvar`, `setq`, `let`, `let*` | 变量绑定 |
| 函数 | `defun`, `lambda`, `apply`, `map` | 函数定义与操作 |
| 循环 | `loopwhile`, `loopfor`, `loopforeach` | 循环结构 |
| 序列 | `progn`, `prog1` | 顺序执行 |
| 类型 | `type-of`, `integer?`, `float?` | 类型判断 |
| 转换 | `to-float`, `to-integer` | 类型转换 |
| 字符串 | `str-eq`, `str-len`, `str-cat` | 字符串操作 (扩展) |

## 附录 B: VESC Package manifest.json 完整示例

```json
{
  "name": "BalanceController",
  "display_name": "Self-Balancing Controller",
  "description": "PID-based self-balancing controller for two-wheeled vehicles",
  "version": "2.1.0",
  "author": "Developer Name",
  "license": "MIT",
  "type": "application",
  "category": "Control",
  "min_fw_version": "6.00",
  "max_fw_version": "7.00",
  "hardware": ["any"],
  "dependencies": [
    "pkg::IMUFilter@2.0.0"
  ],
  "files": {
    "lisp": "balance.lbm",
    "qml": "balance_ui.qml",
    "assets": ["icon.png"]
  },
  "parameters": [
    {
      "name": "kp",
      "display": "Proportional Gain",
      "type": "float",
      "default": 0.5,
      "min": 0.0,
      "max": 10.0
    },
    {
      "name": "ki",
      "display": "Integral Gain",
      "type": "float",
      "default": 0.01,
      "min": 0.0,
      "max": 1.0
    },
    {
      "name": "kd",
      "display": "Derivative Gain",
      "type": "float",
      "default": 0.05,
      "min": 0.0,
      "max": 1.0
    }
  ]
}
```

---

> **下一文档**: [12_VESC_Connection_Management_and_Multi_Device.md](12_VESC_Connection_Management_and_Multi_Device.md) — 连接管理与多设备通信

---

*文档版本: v1.0 | 最后更新: 2026-07-15 | 作者: BearKing*
