# VESC Tool 完整参考手册

> **对标 VESC Tool — 为 STM32G4_FOC_template 上位机开发提供完整参考**

本参考手册共 **14 篇文档**，系统性地分析了 VESC Tool 的架构设计、通信协议、UI 系统、配置管理、固件更新和脚本扩展等各个方面，并为 STM32G4 项目提供了可直接参考的上位机设计方案。

---

## 📚 文档索引

| 编号 | 文档 | 主题 | 行数 |
|------|------|------|------|
| **01** | [VESC Tool 概述与系统架构](01_VESC_Tool_Overview_and_Architecture.md) | 生态系统、设计哲学、分层架构、项目结构、双界面架构 | ~900 |
| **02** | [二进制通信协议](02_VESC_Binary_Communication_Protocol.md) | 帧格式、CRC16-CCITT 完整实现、接收状态机、C/Python 完整实现、测试与验证 | ~2708 |
| **03** | [命令集完整参考](03_VESC_Command_Set_Complete_Reference.md) | 所有 COMM_PACKET_ID 详解、VByteArray 序列化、缩放因子表、C++/Python 实现 | ~3476 |
| **04** | [数据结构与类型系统](04_VESC_Data_Structures_and_Type_System.md) | MC_VALUES、MCCONF、APPCONF、IMU_VALUES、CAN 状态结构等完整定义和序列化表 | ~1851 |
| **05** | [参数配置系统](05_VESC_Parameter_Configuration_System.md) | XML Schema、参数类型（6种）、版本管理、二进制序列化、ParamEdit 组件、完整参数参考 | ~3181 |
| **06** | [传输层架构](06_VESC_Transport_Layer_Architecture.md) | 串口/BLE/TCP/CAN 通信详解、nRF51822 NUS 协议、CAN 转发、完整实现代码 | ~3248 |
| **07** | [UI 架构](07_VESC_Tool_UI_Architecture.md) | 桌面 Widget 全部页面、移动 QML、导航系统、自定义组件、主题样式 | ~1500+ |
| **08** | [实时数据流与可视化](08_VESC_Real_Time_Data_Streaming.md) | 多定时器轮询、QCustomPlot 集成、仪表盘、示波器模式、FFT/FRF 分析 | ~1500+ |
| **09** | [电机检测与校准](09_VESC_Motor_Detection_and_Calibration.md) | R/L/λ 检测原理、霍尔检测、编码器校准、检测向导、完整固件端实现 | ~1500+ |
| **10** | [固件更新与 Bootloader](10_VESC_Firmware_Update_and_Bootloader.md) | Bootloader 协议、SWD 编程 (BlackMagic)、ESP32 编程、Stockloader 类、变砖恢复 | ~1500+ |
| **11** | [脚本与扩展系统](11_VESC_Scripting_and_Extension_System.md) | LispBM 完整 API、QML 脚本系统、HwUi/AppUi 注入、VESC Package 格式、编辑器实现 | ~1500+ |
| **12** | [连接管理与多设备通信](12_VESC_Connection_Management_and_Multi_Device.md) | 设备扫描、自动重连、CAN 多设备架构、CAN 转发协议、同步控制 | ~1500+ |
| **13** | [故障码与诊断系统](13_VESC_Fault_Codes_and_Diagnostics.md) | 完整 30 个故障码详解、DRV8301 故障分析、故障日志、诊断命令 | ~1500+ |
| **14** | **[STM32G4 上位机完整设计指南](14_Building_Upper_Computer_for_STM32G4.md)** | 技术选型、完整架构、自定义协议、固件端/PC端代码骨架、14周开发路线图 | ~1500+ |

**总计: 约 25,000+ 行，涵盖通信协议、系统架构、UI 设计、固件实现和完整项目指导。**

---

## 🎯 文档使用指南

### 如果你想了解 VESC Tool 的整体架构
→ 从 [01_VESC_Tool_Overview_and_Architecture.md](01_VESC_Tool_Overview_and_Architecture.md) 开始

### 如果你想理解通信协议细节
→ [02_VESC_Binary_Communication_Protocol.md](02_VESC_Binary_Communication_Protocol.md)（帧协议）
→ [03_VESC_Command_Set_Complete_Reference.md](03_VESC_Command_Set_Complete_Reference.md)（命令集）
→ [04_VESC_Data_Structures_and_Type_System.md](04_VESC_Data_Structures_and_Type_System.md)（数据结构）

### 如果你想了解如何管理设备参数
→ [05_VESC_Parameter_Configuration_System.md](05_VESC_Parameter_Configuration_System.md)

### 如果你想了解连接和通信方式
→ [06_VESC_Transport_Layer_Architecture.md](06_VESC_Transport_Layer_Architecture.md)（传输层）
→ [12_VESC_Connection_Management_and_Multi_Device.md](12_VESC_Connection_Management_and_Multi_Device.md)（连接管理）

### 如果你想了解 UI 如何设计
→ [07_VESC_Tool_UI_Architecture.md](07_VESC_Tool_UI_Architecture.md)（整体 UI）
→ [08_VESC_Real_Time_Data_Streaming.md](08_VESC_Real_Time_Data_Streaming.md)（数据可视化）

### 如果你想了解电机标定流程
→ [09_VESC_Motor_Detection_and_Calibration.md](09_VESC_Motor_Detection_and_Calibration.md)

### 如果你想实现固件更新
→ [10_VESC_Firmware_Update_and_Bootloader.md](10_VESC_Firmware_Update_and_Bootloader.md)

### 如果你想添加脚本扩展
→ [11_VESC_Scripting_and_Extension_System.md](11_VESC_Scripting_and_Extension_System.md)

### 如果你想了解故障诊断
→ [13_VESC_Fault_Codes_and_Diagnostics.md](13_VESC_Fault_Codes_and_Diagnostics.md)

### 如果你想直接开始构建 STM32G4 上位机
→ [**14_Building_Upper_Computer_for_STM32G4.md**](14_Building_Upper_Computer_for_STM32G4.md)（完整设计指南）

---

## 🔑 核心技术要点总结

### VESC 通信协议核心

```
帧格式: [0x02][Len][Payload...][CRC16_Hi][CRC16_Lo][0x03]
CRC:    CRC16-CCITT, 多项式 0x1021, 初始值 0x0000
编码:    浮点数 × 缩放因子 → 有符号整数 (big-endian)
命令:    1 字节 COMM_PACKET_ID + 可变长度参数
```

### VESC Tool 架构核心

```
三层架构:
  UI 层 (Qt Widgets / QML)
    ↕ Qt Signals & Slots
  核心层 (VescInterface → Commands → Packet → CodeLoader)
    ↕ QSerialPort / BleUart / QTcpSocket
  传输层 (Serial / BLE / TCP / UDP / CAN)
```

### STM32G4 上位机推荐架构

```
技术栈: Qt 6 C++ / PySide6 (快速原型)
协议:   自定义二进制协议 (SOF=0xA5, CRC16-CCITT)
配置:   JSON Schema + 代码生成
可视化: QCustomPlot / Qt Charts
构建:   CMake + Qt 6
```

---

## 📊 与 VESC Tool 的对比总结

| 维度 | VESC Tool | 推荐的 STM32G4 方案 |
|------|-----------|---------------------|
| **语言** | C++ (Qt 5/6) | C++ (Qt 6) 或 Python (PySide6) |
| **UI** | Qt Widgets + QML | Qt Widgets（优先），QML（可选） |
| **协议** | 定标整数编码 | 直接 float（更简单）或定标整数（更紧凑） |
| **配置** | XML (版本化) | JSON（更易处理） |
| **脚本** | LispBM + QML | Lua 或 JSON 宏（更轻量） |
| **固件更新** | Bootloader + SWD + ESP | Bootloader (串口)（更简单） |
| **许可** | GPL/商业 | MIT（更灵活） |

---

## 📝 参考资料

1. VESC Project 官网: https://vesc-project.com
2. VESC Tool 源码: https://github.com/vedderb/vesc_tool
3. VESC 固件源码: https://github.com/vedderb/bldc
4. Benjamin Vedder 的 VESC 项目: http://vedder.se
5. Qt 官方文档: https://doc.qt.io
6. QCustomPlot: https://www.qcustomplot.com

---

*文档创建日期: 2026-07-15 | 作者: BearKing | 许可: MIT*
