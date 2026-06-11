# ODrive通信协议栈逐行源码精读

> **文档目标**：从ASCII协议到CAN Simple再到Fibre二进制RPC，逐行解读ODrive完整的通信协议栈源码实现。
> **源码版本**：ODrive v0.5.x firmware
> **目标MCU**：STM32F405RG @ 168MHz (Cortex-M4F + FPU)
> **通信接口**：USB CDC (Full Speed 12Mbps)、UART (DMA 115200~1Mbaud)、CAN 2.0B (250k~1Mbps)

---

## 目录

- [1. 通信协议栈系统概览](#1-通信协议栈系统概览)
- [2. ASCII协议精读](#2-ascii协议精读)
  - [2.1 帧格式定义](#21-帧格式定义)
  - [2.2 命令解析入口 process_line() 逐行解读](#22-命令解析入口-process_line-逐行解读)
  - [2.3 完整命令列表](#23-完整命令列表)
  - [2.4 响应生成 respond() 逐行解读](#24-响应生成-respond-逐行解读)
  - [2.5 行接收状态机 on_read_finished() 逐行解读](#25-行接收状态机-on_read_finished-逐行解读)
  - [2.6 属性读写 cmd_read_property/cmd_write_property](#26-属性读写-cmd_read_propertycmd_write_property)
- [3. CAN Simple协议精读](#3-can-simple协议精读)
  - [3.1 CAN帧ID分配](#31-can帧id分配)
  - [3.2 can_Message_t和信号编解码逐行解读](#32-can_message_t和信号编解码逐行解读)
  - [3.3 ODriveCAN HAL封装逐行解读](#33-odrivecan-hal封装逐行解读)
  - [3.4 CANSimple::do_command() 命令分发逐行解读](#34-cansimpledo_command-命令分发逐行解读)
  - [3.5 命令码完整列表](#35-命令码完整列表)
  - [3.6 心跳帧协议 send_heartbeat() 逐行解读](#36-心跳帧协议-send_heartbeat-逐行解读)
  - [3.7 定时发送机制 service_stack() 逐行解读](#37-定时发送机制-service_stack-逐行解读)
  - [3.8 硬件过滤器配置 subscribe()](#38-硬件过滤器配置-subscribe)
- [4. Fibre二进制RPC协议精读](#4-fibre二进制rpc协议精读)
  - [4.1 协议分层架构图](#41-协议分层架构图)
  - [4.2 PacketWrapper发送帧封装逐行解读](#42-packetwrapper发送帧封装逐行解读)
  - [4.3 PacketUnwrapper接收帧解封装逐行解读](#43-packetunwrapper接收帧解封装逐行解读)
  - [4.4 LegacyProtocolPacketBased端点操作逐行解读](#44-legacyprotocolpacketbased端点操作逐行解读)
  - [4.5 Endpoint ID体系与JSON描述符](#45-endpoint-id体系与json描述符)
  - [4.6 Codec\<T\>类型编解码系统](#46-codec类型编解码系统)
  - [4.7 Property\<T\>属性模板](#47-property属性模板)
- [5. 物理层实现](#5-物理层实现)
  - [5.1 USB CDC虚拟串口](#51-usb-cdc虚拟串口)
  - [5.2 UART DMA](#52-uart-dma)
  - [5.3 I2C从机](#53-i2c从机)
- [6. FreeRTOS任务集成](#6-freertos任务集成)
  - [6.1 任务优先级分配](#61-任务优先级分配)
  - [6.2 消息队列与事件驱动](#62-消息队列与事件驱动)
  - [6.3 CAN信号量](#63-can信号量)
  - [6.4 控制循环中的通信触发 uart_poll()](#64-控制循环中的通信触发-uart_poll)
  - [6.5 stdout重定向 _write()](#65-stdout重定向-_write)
  - [6.6 协议多路复用 AsyncStreamSinkMultiplexer](#66-协议多路复用-asyncstreamsinkmultiplexer)
- [7. CANopen CiA402简介与CAN Simple的差异](#7-canopen-cia402简介与can-simple的差异)
- [8. 竞品通信方案对比](#8-竞品通信方案对比)
- [9. 完整通信数据流示例](#9-完整通信数据流示例)
- [参考文献](#参考文献)

---
## 1. 通信协议栈系统概览

ODrive固件实现了三套完整的通信协议，分别面向不同的使用场景和用户群体：

\\\
┌─────────────────────────────────────────────────────────────────┐
│                       ODrive 通信协议栈                           │
├─────────────────────────────────────────────────────────────────┤
│                                                                 │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────────────┐ │
│  │   ASCII协议   │  │  CAN Simple  │  │   Fibre 二进制RPC    │ │
│  │  (文本命令)   │  │  (CAN 2.0B)  │  │  (USB Bulk端点)      │ │
│  ├──────────────┤  ├──────────────┤  ├──────────────────────┤ │
│  │ 用户接口:     │  │ 用户接口:     │  │ 用户接口:             │ │
│  │ • UART CDC    │  │ • CAN总线     │  │ • USB Native Bulk    │ │
│  │ • USB CDC     │  │              │  │   Endpoint (EP5/EP6) │ │
│  │ • 终端/串口   │  │              │  │ • USB CDC (可选)     │ │
│  ├──────────────┤  ├──────────────┤  ├──────────────────────┤ │
│  │ 传输层:       │  │ 传输层:       │  │ 传输层:               │ │
│  │ • 行分隔符\r\n │  │ • CAN帧8字节 │  │ • 帧头0xAA+长度+CRC8│ │
│  │ • 可选校验和   │  │ • 11/29bit ID│  │ • 帧尾CRC16          │ │
│  ├──────────────┤  ├──────────────┤  ├──────────────────────┤ │
│  │ 编码格式:     │  │ 编码格式:     │  │ 编码格式:             │ │
│  │ • 文本ASCII   │  │ • Intel/Moto │  │ • 小端二进制          │ │
│  │ • sscanf解析  │  │ • startBit   │  │ • SimpleSerializer   │ │
│  │ • snprintf输出│  │ • factor/off │  │ • Codec<T> 模板      │ │
│  └──────────────┘  └──────────────┘  └──────────────────────┘ │
│                                                                 │
├─────────────────────────────────────────────────────────────────┤
│                    FreeRTOS 任务层                                │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────────────┐ │
│  │ usb_server_  │  │ uart_server_ │  │  can_server_thread   │ │
│  │ thread       │  │ thread       │  │  (ODriveCAN内部)     │ │
│  │ (4096 bytes) │  │ (4096 bytes) │  │  (1024 bytes)        │ │
│  │ osPriority   │  │ osPriority   │  │  osPriorityNormal    │ │
│  │ Normal       │  │ Normal       │  │                      │ │
│  └──────────────┘  └──────────────┘  └──────────────────────┘ │
│                                                                 │
├─────────────────────────────────────────────────────────────────┤
│                    物理层与DMA硬件                                │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────────────┐ │
│  │ USB FS Device│  │ UART + DMA   │  │  CAN (bxCAN)         │ │
│  │ CDC ACM EP   │  │ Circular DMA │  │  STM32F405 bxCAN     │ │
│  │ ODrive EP5/6 │  │ 64byte buf   │  │  28 filter banks     │ │
│  │ MTU=64bytes  │  │ Chase ptr    │  │  3 TX mailboxes      │ │
│  └──────────────┘  └──────────────┘  └──────────────────────┘ │
└─────────────────────────────────────────────────────────────────┘
\\\

### 1.1 三协议对比总表

| 特性 | ASCII协议 | CAN Simple | Fibre二进制RPC |
|------|-----------|------------|----------------|
| 物理介质 | USB CDC, UART | CAN 2.0B | USB Bulk EP5/EP6 |
| 帧格式 | 文本行 \\r\\n | 8字节CAN帧 | 0xAA + len + CRC8 + payload + CRC16 |
| 最大数据量 | 256字节/行 | 8字节/帧 | 127字节/包 |
| 命令系统 | 13个单字母命令 | 30+ 命令码 | 端点ID + JSON描述符 |
| 编码 | 纯文本ASCII | 位域编解码 | 二进制小端序列化 |
| 发现机制 | 无 | CAN节点ID | JSON self-description |
| 校验 | 可选XOR checksum | CAN CRC15 | CRC8 header + CRC16 payload |
| 典型用途 | 交互式调试 | 工业控制总线 | Python API (odrivetool) |
| 实时性 | 低 | 高 | 中 |
| 复杂度 | 简单 | 中等 | 高 |

### 1.2 FreeRTOS任务架构时序图

\\\
时间 ─────────────────────────────────────────────────────────►

优先级
最高  PWM/ADC中断 (8kHz)
      │  sampling_cb() → control_loop_cb()
      │  └─ uart_poll() → osMessagePut(uart_event_queue, 1)
      │
      TIM中断 (168MHz/21000 = 8kHz)
      │  TIM8_UP_TIM13_IRQHandler
      │
普通  usb_server_thread
      │  osMessageGet(usb_event_queue, osWaitForever)
      │  ├─ case 5: RX CDC done → ascii_over_cdc.process_line()
      │  ├─ case 6: RX Native done → fibre_over_usb
      │  └─ case 7: stdout TX → usb_cdc_stdout_sink
      │
      uart_server_thread
      │  osMessageGet(uart_event_queue, osWaitForever)
      │  ├─ case 1: DMA circular buffer → ascii_over_uart
      │  ├─ case 2: TX done → uart_tx_stream.did_finish()
      │  └─ case 3: stdout TX → uart0_stdout_sink
      │
      can_server_thread (ODriveCAN内部)
      │  osSemaphoreWait(sem_can, next_service_time)
      │  ├─ can_simple_.service_stack() → 定时心跳/数据上报
      │  └─ process_rx_fifo() → handle_can_message → do_command
      │
最低  defaultTask (ODrive主循环)
      │  osDelay(1) → status_led_controller.update()
      ▼
\\\

> **关键理解**：ODrive通信协议栈的设计哲学是"多协议并行、事件驱动"。每个通信任务独立阻塞在各自的
> 事件队列/信号量上，事件由硬件中断(USB SOF、UART DMA半满、CAN RxFifo)触发。这种设计使得控制
> 循环(8kHz)完全不会因为通信任务而阻塞。

### 1.3 物理层概述

| 接口 | 硬件 | 带宽 | 实现方式 | 用途 |
|------|------|------|---------|------|
| USB CDC | STM32F405 USB FS Device | 12Mbps | USBD CDC ACM类, EP1 IN/EP2 OUT | ASCII + Fibre可选 |
| USB Native | STM32F405 USB FS Device | 12Mbps | Custom Bulk EP5 IN/EP6 OUT | Fibre主通道 |
| UART A/B | USART1/2/3 | ≤1Mbaud | DMA环状缓冲区 | ASCII |
| CAN | bxCAN | ≤1Mbps | HAL CAN + 过滤器 | CAN Simple |
| I2C | I2C1 | 100/400kHz | 从机模式(已废弃) | 保留接口 |

---

## 2. ASCII协议精读

> **文件**: Firmware/communication/ascii_protocol.hpp (46行) + scii_protocol.cpp (455行)
> **设计目标**: 提供一组人类可读的文本命令，通过串口终端即可控制电机，无需任何客户端软件。
> **适用场景**: 调试、快速原型、Arduino等主控通过串口发送文本命令。

### 2.1 帧格式定义

\\\
ASCII协议帧格式:
┌───────────────────────┬──────────────┬─────┐
│   Command String      │  Checksum    │ CR  │
│  (可变长度, 最大255)   │  *NN (可选)  │ \\r  │
└───────────────────────┴──────────────┴─────┘

示例:
  "v 0 1000 0*123\\r\\n"  → 速度控制, motor 0, 1000 turns/s, 0 torque-ff, checksum=123
  "p 0 10.0 0 0\\r\\n"     → 位置控制, motor 0, pos=10.0, vel-ff=0, torque-ff=0
  "r axis0.encoder.pos_estimate\\r\\n"  → 读取属性
  "w axis0.requested_state 8\\r\\n"     → 写入属性(8=AXIS_STATE_CLOSED_LOOP_CONTROL)

注释: 以';'开头的内容为注释，process_line()会截断';'之后的所有内容。
\\\

> **校验和算法**：将所有命令字符(不包括'*'和之后的内容)进行XOR异或运算得到1字节校验和。
> 例如命令"v 0 1000 0"的校验和 = 'v' ^ ' ' ^ '0' ^ ' ' ^ '1' ^ '0' ^ '0' ^ '0' ^ ' ' ^ '0' = 某值。

### 2.2 命令解析入口 process_line() 逐行解读

> **文件**: Firmware/communication/ascii_protocol.cpp:72-127

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 72 | \oid AsciiProtocol::process_line(cbufptr_t buffer) {\ | 函数入口。\cbufptr_t\是fibre库的const buffer指针包装，包含begin()和end()迭代器 |
| 73 | \static_assert(sizeof(char) == sizeof(uint8_t));\ | 编译时断言：确保char和uint8_t大小一致，这是memcpy等操作的前提 |
| 75-76 | \uint8_t checksum = 0;\ \size_t checksum_start = SIZE_MAX;\ | 初始化校验和累加器为0，校验和起始位置设为最大值(表示"未找到") |
| 78 | \or (size_t i = 0; i < buffer.size(); ++i) {\ | 线性扫描整个输入缓冲区 |
| 79-82 | \if (buffer.begin()[i] == ';') { buffer = buffer.take(i); break; }\ | **注释处理**：遇到分号';'则截断。\uffer.take(i)\返回前i个字符的新视图。这是C++零拷贝设计 |
| 83-89 | \if (checksum_start > i) { if (buffer[i] == '*') { checksum_start = i + 1; } else { checksum ^= buffer[i]; } }\ | **校验和双路处理**：如果还没碰到'*'→累加XOR校验和；如果碰到'*'→记录其位置+1，之后不再累加(因为'*'本身不计入校验和) |
| 93-96 | \char cmd[MAX_LINE_LENGTH + 1]; size_t len = std::min(buffer.size(), MAX_LINE_LENGTH); memcpy(cmd, buffer.begin(), len); cmd[len] = 0;\ | **零终止化**：将buffer内容拷贝到栈上数组并null-terminate，供后续sscanf使用。\MAX_LINE_LENGTH=256\ |
| 99 | \ool use_checksum = (checksum_start < len);\ | 判断是否需要校验：如果找到'*'且位置有效则启用校验和 |
| 100-107 | \if (use_checksum) { unsigned int received_checksum; int numscan = sscanf(&cmd[checksum_start], "%u", &received_checksum); if ((numscan < 1) \|\| (received_checksum != checksum)) return; len = checksum_start - 1; cmd[len] = 0; }\ | **校验和验证**：从'*'后解析无符号整数，与计算的XOR值比对。不匹配则静默丢弃整帧。验证通过后截断校验和部分 |
| 111-126 | \switch(cmd[0]) { case 'p': ... case 'q': ... case 'v': ... case 'c': ... case 't': ... case 'f': ... case 'h': ... case 'i': ... case 's': ... case 'r': ... case 'w': ... case 'u': ... case 'e': ... default: cmd_unknown(...); }\ | **首字符路由**：根据命令首字母分发到13个处理函数。这是简单的单级命令分派，高效直接 |

> **设计分析**：process_line()的设计非常紧凑。校验和检测和注释截断在一次遍历中同时完成(O(n)而非O(3n))。
> 使用\cbufptr_t\而非\std::string\避免了堆分配(控制循环不能调malloc)。校验失败时静默丢弃而非报错，
> 这是嵌入式系统中面对噪声数据的常见策略。

### 2.3 完整命令列表

| 命令 | 格式 | 参数说明 | 示例 | 响应 |
|------|------|---------|------|------|
| \p\ | \p axis pos vel-ff I-ff\ | 位置控制+前馈 | \p 0 10.0 0 0\ | 无(静默) |
| \q\ | \q axis pos vel-lim I-lim\ | 位置控制+限幅 | \q 0 10.0 5.0 2.0\ | 无 |
| \\ | \ axis vel I-ff\ | 速度控制 | \ 0 1000 0\ | 无 |
| \c\ | \c axis T\ | 力矩(电流)控制 | \c 0 0.5\ | 无 |
| \	\ | \	 axis goal\ | 梯形轨迹位置 | \	 0 20.0\ | 无 |
| \\ | \ axis\ | 读取位置+速度反馈 | \ 0\ | \pos vel\ |
| \h\ | \h\ | 帮助信息 | \h\ | 多行帮助文本 |
| \i\ | \i\ | 设备信息 | \i\ | 硬件/固件版本、序列号 |
| \s\ | \ss\/\se\/\sr\/\sc\ | 系统控制 | \ss\ | 无(save/erase/reboot/clear) |
| \\ | \ property\ | 读取属性 | \ axis0.encoder.pos_estimate\ | 属性值字符串 |
| \w\ | \w property value\ | 写入属性 | \w axis0.requested_state 8\ | 错误时输出信息 |
| \u\ | \u axis\ | 更新axis看门狗 | \u 0\ | 无 |
| \e\ | \e sl axis count\ | 编码器线性计数设置 | \e sl 0 0\ | 确认信息 |

> **命令设计模式**：每条命令都遵循同样的错误检查模板：
> 1. \sscanf\解析参数
> 2. 检查参数数量(\
umscan < N\)
> 3. 检查motor_number合法性(\motor_number >= AXIS_COUNT\)
> 4. 获取\Axis&\引用，修改配置
> 5. 调用\xis.watchdog_feed()\重置看门狗计时器

### 2.4 响应生成 respond() 逐行解读

> **文件**: Firmware/communication/ascii_protocol.cpp:43-66

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 43-44 | \	emplate<typename ... TArgs> void AsciiProtocol::respond(bool include_checksum, const char * fmt, TArgs&& ... args) {\ | C++可变参数模板，完美转发参数给snprintf |
| 45 | \char tx_buf[64];\ | 栈上64字节发送缓冲区。这意味着单次响应不能超过64字节 |
| 47 | \size_t len = snprintf(tx_buf, sizeof(tx_buf), fmt, std::forward<TArgs>(args)...);\ | 格式化字符串到tx_buf。使用snprintf防溢出 |
| 49-50 | \len = std::min(len, sizeof(tx_buf));\ | 静默截断超长输出。嵌入式系统中的务实选择——不报错，不阻塞 |
| 52-56 | \if (include_checksum) { uint8_t checksum = 0; for (size_t i = 0; i < len; ++i) checksum ^= tx_buf[i]; len += snprintf(tx_buf + len, sizeof(tx_buf) - len, "*%u\\r\\n", checksum); }\ | **校验和生成**：XOR所有响应字节，追加"*N\\r\\n"格式的校验和 |
| 57-59 | \else { len += snprintf(tx_buf + len, sizeof(tx_buf) - len, "\\r\\n"); }\ | 无校验和时仅追加回车换行 |
| 61-62 | \len = std::min(len, sizeof(tx_buf));\ | 再次截断保护 |
| 64-65 | \sink_.write({(const uint8_t*)tx_buf, len}); sink_.maybe_start_async_write();\ | **异步发送**：sink_是\BufferedStreamSink<512>\，先缓冲数据，再触发异步写出。512字节缓冲意味着多行响应可以先排入缓冲区再统一发送 |

> **异步写机制**：\BufferedStreamSink<512>\内部维护512字节环形缓冲区。
> \write()\将数据拷贝到缓冲区，\maybe_start_async_write()\在底层流空闲时启动DMA传输。
> 如果底层流忙(上一次DMA未完成)，数据保留在缓冲区，待完成回调后再发送。这避免了阻塞控制线程。

### 2.5 行接收状态机 on_read_finished() 逐行解读

> **文件**: Firmware/communication/ascii_protocol.cpp:412-449

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 412 | \oid AsciiProtocol::on_read_finished(ReadResult result) {\ | DMA接收完成回调入口 |
| 413-415 | \if (result.status != kStreamOk) { return; }\ | 流关闭或出错时静默退出。不重新启动接收——由上层负责重建连接 |
| 417-437 | \or (;;) { uint8_t* end_of_line = std::find_if(rx_buf_, result.end, [](uint8_t c) { return c == '\\r' \|\| c == '\\n' \|\| c == '!'; }); if (end_of_line >= result.end) { break; } ... }\ | **多行处理循环**：在一个DMA缓冲区中可能包含多行数据。每次用find_if查找下一个行分隔符(\\r、\\n或!) |
| 426-431 | \if (read_active_) { process_line({rx_buf_, end_of_line}); } else { read_active_ = true; }\ | **同步机制**：read_active_标志确保只处理从行首开始的数据。如果上一次接收因为缓冲区溢出而截断(read_active_=false)，则丢弃当前行直到遇到下一行 |
| 434-436 | \size_t n_remaining = result.end - end_of_line - 1; memmove(rx_buf_, end_of_line + 1, n_remaining); result.end = rx_buf_ + n_remaining;\ | **碎片整理**：将已处理行之后的数据memmove到缓冲区开头。使用\memmove\(而非memcpy)因为源和目标可能重叠 |
| 441-445 | \if (result.end >= rx_buf_ + sizeof(rx_buf_)) { result.end = rx_buf_; read_active_ = false; }\ | **溢出保护**：如果缓冲区被未找到行尾的数据填满(最大256字节)，丢弃全部内容并标记失步 |
| 447-448 | \TransferHandle dummy; rx_channel_->start_read({result.end, rx_buf_ + sizeof(rx_buf_)}, &dummy, MEMBER_CB(this, on_read_finished));\ | **重新订阅**：将剩余缓冲区空间注册到物理层，等待下一次DMA完成回调。使用\MEMBER_CB\宏创建成员函数回调 |

`
on_read_finished() 状态机示意:

     ┌─────────────────────────────────────────┐
     │                                         │
     ▼                                         │
  ┌──────────┐    找到行尾     ┌──────────┐    │
  │ 扫描行尾  │ ──────────────► │ 处理行    │    │
  │ find_if  │                 │ process_  │    │
  └──────────┘                 │ line()    │──┘
       │                       └──────────┘
       │ 未找到行尾              memmove整理
       ▼
  ┌──────────┐
  │ 检查溢出  │ ── 溢出 ──► read_active_ = false
  │ >=256?   │             清空缓冲区
  └──────────┘
       │ 未溢出
       ▼
  start_read()  ← 重新注册DMA接收
`

### 2.6 属性读写 cmd_read_property / cmd_write_property

> **文件**: Firmware/communication/ascii_protocol.cpp:345-385

这两个命令是ASCII协议最强大的功能——通过introspection系统可以访问ODrive的所有配置和状态。

`cpp
// cmd_read_property (行345-361)
void AsciiProtocol::cmd_read_property(char * pStr, bool use_checksum) {
    char name[MAX_LINE_LENGTH];
    if (sscanf(pStr, "r %255s", name) < 1) {
        respond(use_checksum, "invalid command format");
    } else {
        Introspectable property = root_obj.get_child(name, sizeof(name));
        const StringConvertibleTypeInfo* type_info = 
            dynamic_cast<const StringConvertibleTypeInfo*>(property.get_type_info());
        if (!type_info) {
            respond(use_checksum, "invalid property");
        } else {
            char response[10];
            bool success = type_info->get_string(property, response, sizeof(response));
            respond(use_checksum, success ? response : "not implemented");
        }
    }
}
`

> **工作流程**：
> 1. \oot_obj.get_child(name)\ 在反射对象树中按路径查找属性(如"axis0.motor.config.current_lim")
> 2. \dynamic_cast<StringConvertibleTypeInfo*>\ 检查该属性的类型是否支持字符串转换
> 3. \	ype_info->get_string()\ 调用类型特化的序列化方法将值转为字符串
> 4. \cmd_write_property\ 是对称的写入路径，通过\	ype_info->set_string()\将字符串解析后写入

> **root_obj的构建** (行32-36):
> `cpp
> #if HW_VERSION_MAJOR == 3
> static Introspectable root_obj = ODrive3TypeInfo<ODrive>::make_introspectable(odrv);
> #elif HW_VERSION_MAJOR == 4
> static Introspectable root_obj = ODrive4TypeInfo<ODrive>::make_introspectable(odrv);
> #endif
> `
> 这是通过autogen系统从\odrive-interface.yaml\自动生成的反射树。每个属性都带有类型信息、getter/setter
> 函数指针、以及可选的字符串转换方法。

---

## 3. CAN Simple协议精读

> **文件**: Firmware/communication/can/can_simple.hpp (113行) + can_simple.cpp (468行)
> **设计目标**: 通过标准CAN 2.0B总线实现工业级运动控制通信，支持CiA402核心功能子集。
> **物理层**: STM32F405 bxCAN控制器, 支持125k/250k/500k/1M波特率。

### 3.1 CAN帧ID分配 (6+5 bit 方案)

CAN Simple协议使用了巧妙的总线仲裁友好的ID分配策略：

`
CAN 11-bit Standard ID (或 29-bit Extended ID的高位):
┌──────────────────┬─────────────────┐
│   Node ID (6bit) │  Command (5bit) │
│   bits 10:5      │  bits 4:0       │
└──────────────────┴─────────────────┘

常量定义 (can_simple.hpp:93-102):
  NUM_NODE_ID_BITS = 6     → 支持最多 64 个节点 (0~63)
  NUM_CMD_ID_BITS  = 5     → 支持最多 32 个命令码 (0~31)

get_node_id(msgID) = msgID >> 5         // 取高6位
get_cmd_id(msgID)  = msgID & 0x01F      // 取低5位
`

> **CAN仲裁优化**：将Node ID放在高位保证在多个节点同时发送时，优先级高的节点(小Node ID)自动获得总线访问权
> (CAN总线使用"显性位(0)优先"的逐位仲裁)。即使使用Extended ID(29-bit)，node ID仍然放在高位部分。

### 3.2 can_Message_t和信号编解码逐行解读

> **文件**: Firmware/communication/can/can_helpers.hpp (97行)

`cpp
struct can_Message_t {
    uint32_t id = 0x000;     // 11-bit max is 0x7ff, 29-bit max is 0x1FFFFFFF
    bool isExt = false;      // Extended ID flag
    bool rtr = false;        // Remote Transmission Request
    uint8_t len = 8;         // Data Length Code (0~8)
    uint8_t buf[8] = {0, 0, 0, 0, 0, 0, 0, 0};  // 8字节数据负载
};
`

#### 3.2.1 can_getSignal\<T\>() 逐行解读

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 31-32 | \constexpr T can_getSignal(can_Message_t msg, const uint8_t startBit, const uint8_t length, const bool isIntel) {\ | constexpr允许编译期计算。按值传递msg(64字节拷贝)在嵌入式MCU上是可以接受的 |
| 33 | \uint64_t tempVal = 0;\ | 使用64位临时变量——CAN帧只有8字节(64bit)，可以一次性memcpy到64位寄存器 |
| 34 | \uint64_t mask = length < 64 ? (1ULL << length) - 1ULL : -1ULL;\ | 构建位掩码。\length < 64\防止左移64位的UB。全1用\-1ULL\(补码) |
| 36-37 | \if (isIntel) { std::memcpy(&tempVal, msg.buf, sizeof(tempVal)); tempVal = (tempVal >> startBit) & mask; }\ | **Intel(小端)格式**：直接将8字节buf视为uint64_t，右移startBit位取出信号。注意：小端CPU上buf[0]是LSB |
| 39-41 | \else { std::reverse(std::begin(msg.buf), std::end(msg.buf)); std::memcpy(&tempVal, msg.buf, sizeof(tempVal)); tempVal = (tempVal >> (64 - startBit - length)) & mask; }\ | **Motorola(大端)格式**：先反转buf字节序(使其按大端解释)，再从(64-startBit-length)位置取信号 |
| 44-45 | \T retVal; std::memcpy(&retVal, &tempVal, sizeof(T)); return retVal;\ | 将提取的位模式按目标类型T解释(浮点数直接位复制，整数保持原样) |

#### 3.2.2 can_setSignal\<T\>() 逐行解读

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 50-51 | \constexpr void can_setSignal(can_Message_t& msg, const T& val, const uint8_t startBit, const uint8_t length, const bool isIntel) {\ | 按引用修改msg |
| 52-53 | \uint64_t valAsBits = 0; std::memcpy(&valAsBits, &val, sizeof(val));\ | 将值(T可以是float/int)按位复制到uint64_t |
| 54 | \uint64_t mask = length < 64 ? (1ULL << length) - 1ULL : -1ULL;\ | 同getSignal构建掩码 |
| 57-63 | \if (isIntel) { uint64_t data = 0; std::memcpy(&data, msg.buf, sizeof(data)); data &= ~(mask << startBit); data \|= valAsBits << startBit; std::memcpy(msg.buf, &data, sizeof(data)); }\ | **Intel写入**：读-修改-写。清除目标位域→左移新值→OR合并→写回buf |
| 65-73 | \else { ... std::reverse(std::begin(msg.buf), std::end(msg.buf)); ... }\ | **Motorola写入**：先reverse为Motorola字节序，相同的读-修改-写操作，再reverse回小端 |

> **带缩放因子的重载** (行77-87):
> `cpp
> template<typename T>
> void can_setSignal(can_Message_t& msg, const T& val, ..., const float factor, const float offset) {
>     T scaledVal = static_cast<T>((val - offset) / factor);
>     can_setSignal<T>(msg, scaledVal, startBit, length, isIntel);
> }
> `
> 使用公式 \scaledVal = (val - offset) / factor\ 将物理量转为CAN总线上的整数值。
> 例如：位置值10.5转，factor=0.001 → 总线上传输 10500。
> 接收方通过反向公式 \al = raw * factor + offset\ 恢复物理量。

### 3.3 ODriveCAN HAL封装逐行解读

> **文件**: Firmware/communication/can/odrive_can.hpp (68行) + odrive_can.cpp (239行)

#### 3.3.1 CAN服务器线程 can_server_thread()

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 45-46 | \oid ODriveCAN::can_server_thread() { Protocol protocol = config_.protocol;\ | 保存协议配置到栈变量 |
| 48-50 | \if (protocol & PROTOCOL_SIMPLE) { can_simple_.init(); }\ | 按位与检测：如果配置启用了CAN Simple协议(PROTOCOL_SIMPLE位为1)，初始化CANSimple实例 |
| 52 | \or (;;) {\ | 无限事件循环 |
| 53-54 | \uint32_t status = HAL_CAN_GetError(handle_); if (status == HAL_CAN_ERROR_NONE) {\ | 检查CAN控制器错误状态。无错误时执行正常收发逻辑 |
| 55-59 | \uint32_t next_service_time = UINT32_MAX; if (protocol & PROTOCOL_SIMPLE) { next_service_time = std::min(can_simple_.service_stack(), next_service_time); }\ | **定时服务调度**：service_stack()返回下次需要服务的ms时间。支持多协议扩展(未来可能添加CANopen等) |
| 61-63 | \process_rx_fifo(CAN_RX_FIFO0); process_rx_fifo(CAN_RX_FIFO1); HAL_CAN_ActivateNotification(...);\ | 处理两个RX FIFO中待读取的消息，然后重新使能中断通知 |
| 66 | \osSemaphoreWait(sem_can, std::max(next_service_time, 1UL));\ | **智能等待**：在CAN信号量上等待最多next_service_time毫秒。如果等待期间有CAN消息到达或TX完成，信号量被释放，立即处理。否则最多等next_service_time后超时，触发service_stack()执行定时任务 |
| 67-72 | \} else if (status == HAL_CAN_ERROR_TIMEOUT) { HAL_CAN_ResetError(handle_); ... }\ | CAN错误恢复：处理超时错误。重置并重新启动CAN控制器 |

> **CAN服务器架构**：
> `
> can_server_thread
>    │
>    ├─ service_stack() ──► send_heartbeat() (周期性)
>    │                      ├─ get_encoder_estimates_callback()
>    │                      ├─ get_iq_callback()
>    │                      └─ ... 10种周期性数据上报
>    │
>    ├─ process_rx_fifo(0) ──► handle_can_message()
>    │   process_rx_fifo(1)      └─ do_command(axis, msg)
>    │
>    └─ osSemaphoreWait(sem_can, timeout)
>         │
>         ├─ 被HAL_CAN_RxFifo0MsgPendingCallback释放 → 新数据到达
>         ├─ 被HAL_CAN_TxMailboxCompleteCallback释放 → TX完成
>         └─ timeout → 定时服务到期
> `

### 3.4 CANSimple::do_command() 命令分发逐行解读

> **文件**: Firmware/communication/can/can_simple.cpp:58-164

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 58-60 | \oid CANSimple::do_command(Axis& axis, const can_Message_t& msg) { const uint32_t cmd = get_cmd_id(msg.id); axis.watchdog_feed();\ | 提取5-bit命令码；无条件喂狗——任何发给该Axis的有效CAN消息都重置其看门狗 |
| 62-63 | \case MSG_CO_NMT_CTRL: break;\ \case MSG_CO_HEARTBEAT_CMD: break;\ | **CANopen兼容占位**：NMT(网络管理)和Heartbeat命令码保留但不实现。保持与CANopen CiA301的ID兼容 |
| 67-68 | \case MSG_ODRIVE_HEARTBEAT: break;\ | 收到其他节点的heartbeat——当前不做处理(用作被动监听或网络管理扩展) |
| 70 | \case MSG_ODRIVE_ESTOP: estop_callback(axis, msg); break;\ | 紧急停止：设置\xis.error_ \|= ERROR_ESTOP_REQUESTED\，在控制循环中触发立即停机 |
| 73-75 | \case MSG_GET_MOTOR_ERROR: if (msg.rtr \|\| msg.len == 0) get_motor_error_callback(axis); break;\ | **Get类命令的RTR/0长度约定**：远程帧(RTR=1)或零长度数据帧触发响应的Get回调。这是CAN Simple的"请求"语义 |
| 86-88 | \case MSG_SET_AXIS_NODE_ID: set_axis_nodeid_callback(axis, msg); break;\ | 动态修改节点ID。调用后会触发filter重新订阅(renew_subscription在service_stack中检测) |
| 102-103 | \case MSG_SET_INPUT_POS: set_input_pos_callback(axis, msg); break;\ | 位置控制设定——8字节数据中编码：pos(float32@bit0), vel-ff(int16@bit32, factor=0.001), torque-ff(int16@bit48, factor=0.001) |
| 138 | \case MSG_RESET_ODRIVE: NVIC_SystemReset(); break;\ | **系统复位**：直接调用CMSIS复位函数。没有安全检查——只要收到此命令码就复位 |
| 161 | \default: break;\ | 未知命令码静默忽略 |

### 3.5 命令码完整列表

| ID | 命令码枚举 | 方向 | 描述 | 数据编码 |
|----|-----------|------|------|---------|
| 0x000 | MSG_CO_NMT_CTRL | REC | CANopen NMT (保留) | — |
| 0x001 | MSG_ODRIVE_HEARTBEAT | SEND | ODrive心跳帧 | error(32)+state(8)+flags(24) |
| 0x002 | MSG_ODRIVE_ESTOP | REC | 紧急停止 | 无数据 |
| 0x003 | MSG_GET_MOTOR_ERROR | REQ/RESP | 电机错误码 | error(uint64) |
| 0x004 | MSG_GET_ENCODER_ERROR | REQ/RESP | 编码器错误码 | error(uint32) |
| 0x005 | MSG_GET_SENSORLESS_ERROR | REQ/RESP | 无感估算器错误码 | error(uint32) |
| 0x006 | MSG_SET_AXIS_NODE_ID | REC | 设置CAN节点ID | node_id(uint32) |
| 0x007 | MSG_SET_AXIS_REQUESTED_STATE | REC | 设置请求状态 | state(int32) |
| 0x008 | MSG_SET_AXIS_STARTUP_CONFIG | REC | 启动配置(未实现) | — |
| 0x009 | MSG_GET_ENCODER_ESTIMATES | REQ/RESP | 编码器位置+速度估算 | pos(float32)+vel(float32) |
| 0x00A | MSG_GET_ENCODER_COUNT | REQ/RESP | 编码器影子计数+CPR内计数 | shadow(int32)+cpr(int32) |
| 0x00B | MSG_SET_CONTROLLER_MODES | REC | 控制模式+输入模式 | ctrl_mode(int32)+input_mode(int32) |
| 0x00C | MSG_SET_INPUT_POS | REC | 位置设定点 | pos(float32)+vel_ff(int16,0.001)+torque_ff(int16,0.001) |
| 0x00D | MSG_SET_INPUT_VEL | REC | 速度设定点 | vel(float32)+torque_ff(float32) |
| 0x00E | MSG_SET_INPUT_TORQUE | REC | 力矩设定点 | torque(float32) |
| 0x00F | MSG_SET_LIMITS | REC | 速度+电流限制 | vel_limit(float32)+current_lim(float32) |
| 0x010 | MSG_START_ANTICOGGING | REC | 启动齿槽转矩校准 | 无数据 |
| 0x011 | MSG_SET_TRAJ_VEL_LIMIT | REC | 梯形轨迹速度限制 | vel_limit(float32) |
| 0x012 | MSG_SET_TRAJ_ACCEL_LIMITS | REC | 梯形轨迹加减速限制 | accel(float32)+decel(float32) |
| 0x013 | MSG_SET_TRAJ_INERTIA | REC | 轨迹惯性参数 | inertia(float32) |
| 0x014 | MSG_GET_IQ | REQ/RESP | Iq设定值+测量值 | Iq_set(float32)+Iq_meas(float32) |
| 0x015 | MSG_GET_SENSORLESS_ESTIMATES | REQ/RESP | 无感估算器状态 | pll_pos(float32)+vel(float32) |
| 0x016 | MSG_RESET_ODRIVE | REC | 复位ODrive | 无数据(直接NVIC_SystemReset) |
| 0x017 | MSG_GET_BUS_VOLTAGE_CURRENT | REQ/RESP | 母线电压+电流 | vbus(float32)+ibus(float32) |
| 0x018 | MSG_CLEAR_ERRORS | REC | 清除所有错误 | 无数据 |
| 0x019 | MSG_SET_LINEAR_COUNT | REC | 设置编码器线性位置 | count(int32) |
| 0x01A | MSG_SET_POS_GAIN | REC | 位置环增益 | pos_gain(float32) |
| 0x01B | MSG_SET_VEL_GAINS | REC | 速度环增益+积分增益 | vel_gain(float32)+vel_int(float32) |
| 0x01C | MSG_GET_ADC_VOLTAGE | REQ/RESP | ADC引脚电压 | gpio_num(uint8)→voltage(float32) |
| 0x01D | MSG_GET_CONTROLLER_ERROR | REQ/RESP | 控制器错误 | error(uint32) |
| 0x700 | MSG_CO_HEARTBEAT_CMD | SEND | CANopen心跳(标准ID) | — |

### 3.6 心跳帧协议 send_heartbeat() 逐行解读

> **文件**: Firmware/communication/can/can_simple.cpp:441-467

\\\
ODrive Heartbeat CAN帧布局 (8字节):
┌────────┬──────────┬────────┬──────────┬──────────┬──────────┐
│ Byte 0-3│  Byte 4  │ Byte 5 │  Byte 6  │  Byte 7  │
├────────┼──────────┼────────┼──────────┼──────────┼──────────┤
│ Axis   │  Axis    │ Motor  │ Encoder  │Controller │
│ Error  │  State   │ Flags  │  Flags   │  Flags   │
│ (u32)  │  (u8)    │ (u8)   │  (u8)    │  (u8)    │
└────────┴──────────┴────────┴──────────┴──────────┴──────────┘

Controller Flags bit 7: trajectory_done
\\\

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 442-446 | \can_Message_t txmsg; txmsg.id = axis.config_.can.node_id << NUM_CMD_ID_BITS; txmsg.id += MSG_ODRIVE_HEARTBEAT; txmsg.isExt = axis.config_.can.is_extended; txmsg.len = 8;\ | 构建CAN帧：ID = NodeID<<5 + 0x001。支持Standard和Extended ID |
| 448 | \can_setSignal(txmsg, axis.error_, 0, 32, true);\ | **Axis错误码** (bit 0-31)：32位错误位域，每个位代表一种错误类型 |
| 449 | \can_setSignal(txmsg, uint8_t(axis.current_state_), 32, 8, true);\ | **Axis当前状态** (bit 32-39)：与CiA402状态机兼容(AXIS_STATE_IDLE=1, CLOSED_LOOP_CONTROL=8等) |
| 452 | \uint8_t motorFlags = axis.motor_.error_ != 0;\ | **电机标志** (bit 40-47)：非零表示电机有错误 |
| 455 | \uint8_t encoderFlags = axis.encoder_.error_ != 0;\ | **编码器标志** (bit 48-55)：非零表示编码器有错误 |
| 458-460 | \uint8_t controllerFlags = axis.controller_.error_ != 0; uint8_t trajDone = uint8_t(axis.controller_.trajectory_done_) << 7; controllerFlags \|= trajDone;\ | **控制器标志** (bit 56-63)：bit0-6=error标志，bit7=轨迹完成标志 |
| 462-464 | \can_setSignal(txmsg, motorFlags, 40, 8, true); can_setSignal(txmsg, encoderFlags, 48, 8, true); can_setSignal(txmsg, controllerFlags, 56, 8, true);\ | 将三个标志字节写入CAN帧 |
| 466 | \eturn canbus_->send_message(txmsg);\ | 发送帧。如果TX mailbox满，返回false(帧丢失，下次周期重试) |

> **心跳帧设计哲学**：8字节紧凑编码，包含一个Axis的所有关键状态信息。
> 主机可以只监听心跳帧就能获得电机的完整健康状况，无需轮询每个错误寄存器。

### 3.7 定时发送机制 service_stack() 逐行解读

> **文件**: Firmware/communication/can/can_simple.cpp:390-439

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 390-392 | \uint32_t CANSimple::service_stack() { uint32_t nextServiceTime = UINT32_MAX; uint32_t now = HAL_GetTick();\ | 初始化下次服务时间为最大值。获取当前毫秒时间戳 |
| 395-400 | \or (size_t i = 0; i < AXIS_COUNT; ++i) { bool node_id_changed = (...); if (node_id_changed) { renew_subscription(i); } }\ | **动态Node ID检测**：轮询检查每个Axis的node_id是否变化，变化时重新订阅CAN过滤器。使用\
ode_ids_\和\extended_node_ids_\缓存上次值 |
| 402-406 | \struct periodic { const uint32_t& rate; uint32_t& last_time; bool (CANSimple::* callback)(const Axis& axis); };\ | 定时任务描述符：rate=发送周期(ms), last_time=上次发送时间, callback=成员函数指针 |
| 409-420 | \std::array<periodic, 10> periodics = {{ {heartbeat_rate_ms, ...}, {encoder_rate_ms, ...}, {motor_error_rate_ms, ...}, ... }};\ | **10种周期性CAN消息**：每种都有自己的配置速率(来自\xis.config_.can.xxx_rate_ms\)。速率设为0可禁用 |
| 423-435 | \or (auto& msg : periodics) { if (msg.rate > 0) { if ((now - msg.last_time) >= msg.rate) { if (std::invoke(msg.callback, this, axis)) { msg.last_time = now; } } int nextAxisService = ...; nextServiceTime = std::min(...); } }\ | **速率控制**：遍历10种消息，检查是否到达发送时间。\std::invoke\调用成员函数指针。发送成功后更新last_time。计算下次需要服务的最小等待时间 |

> **10种周期性CAN消息一览**：
> | 配置参数 | 回调函数 | 默认速率 |
> |---------|---------|---------|
> | heartbeat_rate_ms | send_heartbeat | 100ms |
> | encoder_rate_ms | get_encoder_estimates_callback | 10ms |
> | motor_error_rate_ms | get_motor_error_callback | 100ms |
> | encoder_error_rate_ms | get_encoder_error_callback | 100ms |
> | controller_error_rate_ms | get_controller_error_callback | 100ms |
> | sensorless_error_rate_ms | get_sensorless_error_callback | 100ms |
> | encoder_count_rate_ms | get_encoder_count_callback | 100ms |
> | iq_rate_ms | get_iq_callback | 10ms |
> | sensorless_rate_ms | get_sensorless_estimates_callback | 10ms |
> | bus_vi_rate_ms | get_bus_voltage_current_callback | 100ms |

### 3.8 硬件过滤器配置 subscribe()

> **文件**: Firmware/communication/can/odrive_can.cpp:152-189

STM32F405的bxCAN控制器有28个硬件过滤器组(Filter Bank)，可以在硬件层面过滤CAN消息，
只有匹配的消息才会被放入RX FIFO，极大减轻CPU负担。

`cpp
bool ODriveCAN::subscribe(const MsgIdFilterSpecs& filter, ...) {
    // 查找空闲的订阅槽位
    auto it = std::find_if(subscriptions_.begin(), subscriptions_.end(), 
        [](auto& subscription) { return subscription.fifo == kCanFifoNone; });

    // 分配过滤器组
    it->fifo = CAN_RX_FIFO0;
    
    // 构建硬件过滤器寄存器值
    // Standard ID:   id << 21  (左移21位对齐CAN_FilterIdHigh)
    // Extended ID:   id << 3 | (1<<2)  (bit2=IDE标志, Extended ID高16位)
    // Mask同样移位，且设置bit2强制匹配IDE类型
    CAN_FilterTypeDef hal_filter;
    hal_filter.FilterBank = &*it - &subscriptions_[0];  // 过滤器组编号
    hal_filter.FilterMode = CAN_FILTERMODE_IDMASK;       // 掩码模式
    hal_filter.FilterScale = CAN_FILTERSCALE_32BIT;      // 32位过滤
    
    HAL_CAN_ConfigFilter(handle_, &hal_filter);          // 写入硬件寄存器
}
`

> **过滤器ID/Mask计算详解**：
> - Standard ID (11-bit): ID左移21位放到32位寄存器的[31:21]位。Mask同样左移21位。
> - Extended ID (29-bit): ID左移3位放到[31:3]位，bit[2]设为1(IDE=Extended)。
> - Mask的bit[2]始终为1，确保Standard和Extended消息不会混入同一过滤器。
> - 最多支持8个订阅槽位(每个Axis 2个方向×2个Axis=4个，预留扩展空间)。

---

## 4. Fibre二进制RPC协议精读

> **文件**: Firmware/fibre-cpp/legacy_protocol.hpp (174行) + legacy_protocol.cpp (568行)
> **设计目标**: 提供高效、可靠的二进制RPC通道，支持JSON自描述端点发现，是odrivetool的底层协议。
> **传输层**: USB Bulk端点(EP5 OUT / EP6 IN) 或 USB CDC通过PacketWrapper/Unwrapper封装。

### 4.1 协议分层架构图

`
┌──────────────────────────────────────────────────────────────┐
│                    Fibre 协议栈分层                            │
├──────────────────────────────────────────────────────────────┤
│                                                              │
│  ┌──────────────────────────────────────────────────────┐  │
│  │  应用层: odrivetool (Python)  ←→  Firmware endpoints  │  │
│  │  端点操作: get_property / set_property / invoke       │  │
│  │  发现机制: JSON self-description (endpoint 0)         │  │
│  ├──────────────────────────────────────────────────────┤  │
│  │  LegacyProtocolPacketBased                          │  │
│  │  • 端点请求/响应匹配 (seqno + ack)                   │  │
│  │  • 操作队列 (pending_operations / expected_acks)     │  │
│  │  • 协议版本 + JSON CRC校验                           │  │
│  ├──────────────────────────────────────────────────────┤  │
│  │  PacketWrapper / PacketUnwrapper                     │  │
│  │  • 帧封装: [0xAA][len][CRC8][payload...][CRC16]     │  │
│  │  • 3状态FSM (Header→Payload→Trailer)                │  │
│  │  • 重同步机制 (滑动窗口搜索0xAA前缀)                  │  │
│  ├──────────────────────────────────────────────────────┤  │
│  │  AsyncStreamSource / AsyncStreamSink (抽象接口)       │  │
│  │  • USB CDC EP (CDC_OUT_EP / CDC_IN_EP)              │  │
│  │  • USB Native Bulk EP (ODRIVE_OUT_EP / ODRIVE_IN_EP)│  │
│  │  • UART (可选, 通过LegacyProtocolStreamBased)        │  │
│  └──────────────────────────────────────────────────────┘  │
│                                                              │
│  LegacyProtocolStreamBased = PacketWrapper + PacketUnwrapper │
│                             + LegacyProtocolPacketBased      │
│  (用于流式物理层: USB CDC, UART)                              │
│                                                              │
│  LegacyProtocolPacketBased 直接用于USB Native Bulk            │
│  (USB Bulk本身就是面向包的, 无需Wrapper/Unwrapper)            │
└──────────────────────────────────────────────────────────────┘
`

### 4.2 PacketWrapper发送帧封装逐行解读

> **文件**: Firmware/fibre-cpp/legacy_protocol.cpp:22-91

**帧格式**:
`
┌────────┬───────┬──────┬──────────────────┬──────────────┐
│ 0xAA   │  len  │ CRC8 │   Payload (0~127)│   CRC16      │
│ 1 byte │1 byte │1 byte│  variable         │   2 bytes    │
└────────┴───────┴──────┴──────────────────┴──────────────┘

Header (3 bytes):  CANONICAL_PREFIX | payload_len | CRC8(prefix, len)
Trailer (2 bytes): CRC16 over payload | CRC16 over trailer
`

#### start_write() 逐行解读

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 22 | \oid PacketWrapper::start_write(cbufptr_t buffer, TransferHandle* handle, Callback<void, WriteResult> completer) {\ | 异步写请求入口。buffer=上层传入的载荷数据 |
| 23-25 | \if (handle) { *handle = reinterpret_cast<TransferHandle>(this); }\ | 提供取消token：保存this指针作为transfer handle |
| 27-29 | \if (state_ != kStateIdle) { completer.invoke({kStreamError, buffer.begin()}); }\ | **防重入**：PacketWrapper不支持同时多个写操作。状态必须为idle |
| 32-34 | \if (buffer.size() >= 128) { completer.invoke({kStreamError, buffer.begin()}); }\ | 包过大拒绝。预留了>128字节的扩展空间(通过len字节的bit7判断) |
| 38-40 | \header_buf_[0] = CANONICAL_PREFIX; header_buf_[1] = static_cast<uint8_t>(buffer.size()); header_buf_[2] = calc_crc8<CANONICAL_CRC8_POLYNOMIAL>(CANONICAL_CRC8_INIT, header_buf_, 2);\ | **构建帧头**：前缀0xAA(同步字节)、载荷长度、CRC8校验头2字节。CRC8多项式=0x37, 初始值=0x42 |
| 44-46 | \uint16_t crc16 = calc_crc16<CANONICAL_CRC16_POLYNOMIAL>(CANONICAL_CRC16_INIT, buffer.begin(), buffer.size()); trailer_buf_[0] = (uint8_t)((crc16 >> 8) & 0xff); trailer_buf_[1] = (uint8_t)((crc16 >> 0) & 0xff);\ | **构建帧尾**：CRC16对载荷数据计算。多项式=0x3D65(CRC-16-DNP)。高字节在前(大端写入) |
| 48-50 | \state_ = kStateSendingHeader; expected_tx_end_ = header_buf_ + 3; tx_channel_->start_write(header_buf_, &inner_transfer_handle_, MEMBER_CB(this, complete));\ | **状态机启动**：进入发送Header状态，向底层流发起第一次DMA写(3字节帧头) |

#### complete() - 3态FSM逐行解读

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 58-63 | \if (state_ == kStateCancelling) { state_ = kStateIdle; completer_.invoke_and_clear({kStreamCancelled, payload_buf_.begin()}); return; }\ | **取消路径**：清理状态，通知上层取消完成 |
| 65-69 | \if (result.status != kStreamOk) { state_ = kStateIdle; completer_.invoke_and_clear({result.status, payload_buf_.begin()}); return; }\ | **错误传递**：底层流错误透传到上层 |
| 71-74 | \if (result.end < expected_tx_end_) { tx_channel_->start_write({result.end, expected_tx_end_}, ...); return; }\ | **部分发送重试**：USB Bulk可能分包(例如64字节边界)，未发完则继续发送剩余部分 |
| 76-80 | \if (state_ == kStateSendingHeader) { state_ = kStateSendingPayload; expected_tx_end_ = payload_buf_.end(); tx_channel_->start_write(payload_buf_, ...); }\ | **Header→Payload**：帧头发送完成，启动载荷发送 |
| 81-84 | \else if (state_ == kStateSendingPayload) { state_ = kStateSendingTrailer; expected_tx_end_ = trailer_buf_ + 2; tx_channel_->start_write(trailer_buf_, ...); }\ | **Payload→Trailer**：载荷发送完成，启动帧尾CRC16发送 |
| 86-89 | \else if (state_ == kStateSendingTrailer) { state_ = kStateIdle; completer_.invoke_and_clear({kStreamOk, payload_buf_.end()}); }\ | **完成**：帧尾发送完成，通知上层整帧发送成功 |

`
PacketWrapper FSM:
                    start_write()
  kStateIdle ─────────────────────► kStateSendingHeader
      ▲                                  │
      │                            complete() [done]
      │                                  ▼
      │                          kStateSendingPayload
      │                                  │
      │                            complete() [done]
      │                                  ▼
      │                          kStateSendingTrailer
      │                                  │
      └──────────────────────────────────┘
                complete() [done]

  任意状态 ── cancel_write() ──► kStateCancelling ──► kStateIdle
`

### 4.3 PacketUnwrapper接收帧解封装逐行解读

> **文件**: Firmware/fibre-cpp/legacy_protocol.cpp:95-179

#### start_read() 逐行解读

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 95 | \oid PacketUnwrapper::start_read(bufptr_t buffer, TransferHandle* handle, Callback<void, ReadResult> completer) {\ | 异步读请求。buffer=上层提供的接收缓冲区 |
| 100-102 | \if (state_ != kStateIdle) { completer.invoke({kStreamError, buffer.begin()}); }\ | 防重入保护 |
| 107-109 | \state_ = kStateReceivingHeader; expected_rx_end_ = rx_buf_ + 3; rx_channel_->start_read({rx_buf_, expected_rx_end_}, ...);\ | 进入接收Header状态，请求底层读3字节 |

#### complete() - 重同步逻辑逐行解读

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 118-126 | \if (state_ == kStateCancelling) { ... }\ \if (result.status != kStreamOk) { ... }\ \if (result.end < expected_rx_end_) { ... }\ | 与PacketWrapper相同的错误和部分读取处理 |
| 139-155 | \if (state_ == kStateReceivingHeader) { if (rx_buf_[0] != CANONICAL_PREFIX) { n_discard = 1; } else if ((rx_buf_[1] & 0x80)) { n_discard = 2; } else if (calc_crc8<...>(..., rx_buf_, 3)) { n_discard = 3; } else { state_ = kStateReceivingPayload; payload_length_ = std::min(payload_buf_.size(), (size_t)rx_buf_[1]); ... return; } memmove(rx_buf_, rx_buf_ + n_discard, sizeof(rx_buf_) - n_discard); rx_channel_->start_read(...); }\ | **重同步窗口搜索**：这是核心的重同步逻辑。如果帧头无效(非0xAA、长度超限、CRC8错)，使用滑动窗口丢弃1~3字节后重新搜索同步字。\memmove\整理缓冲区碎片。\
_discard=1\表示跳过1字节搜索下一个0xAA；\
_discard=2\表示0xAA被噪声干扰但len≥128(bit7=1)；\
_discard=3\表示前缀和长度看起来对但CRC8不匹配 |
| 161-164 | \else if (state_ == kStateReceivingPayload) { expected_rx_end_ = rx_buf_ + 2; state_ = kStateReceivingTrailer; rx_channel_->start_read({rx_buf_, expected_rx_end_}, ...); }\ | Payload→Trailer：载荷接收完成，请求读2字节帧尾 |
| 166-178 | \else if (state_ == kStateReceivingTrailer) { uint16_t crc = calc_crc16<...>(..., payload_buf_.begin(), payload_length_); crc = calc_crc16<...>(crc, rx_buf_, 2); if (!crc) { state_ = kStateIdle; completer_.invoke_and_clear({kStreamOk, ...}); } else { state_ = kStateReceivingHeader; ... rx_channel_->start_read({rx_buf_, expected_rx_end_}, ...); } }\ | **CRC16验证**：对payload+trailer重新计算CRC16。结果为0表示校验通过(因为发送时CRC16被计算为使得整体CRC=0的值)。CRC校验失败时不是丢弃帧，而是重新回到Header接收状态继续搜索下一个帧 |

> **CRC16 trick**: 发送方计算 \CRC16(payload)\，接收方计算 \CRC16(payload || CRC16_bytes)\。
> 如果传输无误，这个组合CRC16的结果为0。这是CRC校验的标准技巧，避免了额外的比较操作。

### 4.4 LegacyProtocolPacketBased端点操作逐行解读

> **文件**: Firmware/fibre-cpp/legacy_protocol.cpp:184-568

#### 端点请求帧格式

`
请求帧 (TX):
┌────────┬────────┬────────┬──────────────────┬──────────┬──────────┐
│ seq_no │ endpID │ rx_len │   tx_payload      │ trailer  │
│ uint16 │ uint16 │ uint16 │   (MTU-8 bytes)   │ uint16   │
│(bit15=1)│bit15=1│        │                   │          │
└────────┴────────┴────────┴──────────────────┴──────────┘

响应帧 (RX):
┌────────┬──────────────────┐
│ seq_no │   rx_payload      │
│ uint16 │                   │
│(bit15=1)│                   │
└────────┴──────────────────┘

Trailer: 端点0使用PROTOCOL_VERSION(1), 其他端点使用json_crc_(JSON描述符的CRC16)
`

#### start_endpoint_operation() 逐行解读 (行204-248)

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 205 | \outbound_seq_no_ = ((outbound_seq_no_ + 1) & 0x7fff);\ | **序列号递增**：15位循环计数(0~0x7FFF)，bit15预留为标志 |
| 208 | \.seqno = (uint16_t)(outbound_seq_no_ \| 0x0080);\ | 设置bit7=1以区分Firmware发起的序列号(避免与ASCII协议冲突——ASCII不使用bit7) |
| 219-228 | \if (tx_handle_) { pending_operations_.push_back(op); return; } start_endpoint_operation(op);\ | **队列机制**：如果底层TX通道忙，将操作加入pending队列，待on_write_finished中处理 |
| 231-243 | \write_le<uint16_t>(op.seqno, tx_buf_); write_le<uint16_t>(op.endpoint_id \| 0x8000, tx_buf_ + 2); write_le<uint16_t>(op.rx_buf.size(), tx_buf_ + 4); ... memcpy(tx_buf_ + 6, op.tx_buf.begin(), n_payload); uint16_t trailer = ... ; write_le<uint16_t>(trailer, tx_buf_ + 6 + n_payload);\ | **帧组装**(小端)：
| | | - tx_buf_[0:2]=序列号 |
| | | - tx_buf_[2:4]=端点ID\|0x8000(表示期望响应) |
| | | - tx_buf_[4:6]=期望响应长度 |
| | | - tx_buf_[6:6+n]=载荷(受MTU限制) |
| | | - trailer=PROTOCOL_VERSION(端点0)或json_crc_(其他端点) |
| 245-247 | \expected_acks_[op.seqno] = op; transmitting_op_ = op.seqno \| 0xffff0000; tx_channel_->start_write(cbufptr_t{tx_buf_}.take(8 + n_payload), &tx_handle_, ...);\ | **发送并等待ACK**：将操作加入expected_acks_映射，记录当前传输操作，向底层流发起写请求 |

#### on_read_finished() - 响应处理 (行391-507)

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 414-418 | \std::optional<uint16_t> seq_no = read_le<uint16_t>(&rx_buf); if (!seq_no.has_value()) { FIBRE_LOG(W) << "packet too short"; }\ | 读取序列号。包太短则日志告警并忽略 |
| 419 | \else if (*seq_no & 0x8000) {\ | **bit15=1 → 这是对一个请求的ACK响应** |
| 423-440 | \uto it = expected_acks_.find(*seq_no & 0x7fff); if (it == expected_acks_.end()) { FIBRE_LOG(W) << "received unexpected ACK"; } else { memcpy(it->second.rx_buf.begin(), ...); it->second.rx_done = true; if (it->second.tx_done) { ... op.callback.invoke_and_clear(...); } }\ | **ACK匹配**：查找expected_acks_中匹配的序列号。拷贝响应数据到原始请求的rx_buf。如果TX也已完成(tx_done=true)，则调用最终回调通知上层 |
| 446 | \else {\ | **bit15=0 → 这是从端发起的请求(Server模式)** |
| 458-468 | \uint16_t endpoint_id = *read_le<uint16_t>(&rx_buf); bool expect_response = endpoint_id & 0x8000; endpoint_id &= 0x7fff; if (expect_response && tx_handle_) { rx_end_ = result.end; return; }\ | **反压机制**：如果需要响应但TX通道忙，保存接收状态(\x_end_\)并暂停处理，待TX完成后(\on_write_finished\中)再继续 |
| 473-479 | \uint16_t expected_trailer = endpoint_id ? fibre::json_crc_ : PROTOCOL_VERSION; uint16_t actual_trailer = ...; if (expected_trailer != actual_trailer) { ... return; }\ | **Trailer校验**：验证JSON描述符CRC匹配。如果不匹配说明固件和主机的接口定义不一致，拒绝处理 |
| 490-492 | \ibre::cbufptr_t input_buffer{rx_buf.begin(), rx_buf.end() - 2}; fibre::bufptr_t output_buffer{tx_buf_ + 2, expected_response_length}; fibre::endpoint_handler(endpoint_id, &input_buffer, &output_buffer);\ | **调用端点处理器**：在autogen的endpoints.hpp中定义的endpoint_handler，根据endpoint_id分发到具体的getter/setter函数 |
| 495-501 | \if (expect_response) { ... write_le<uint16_t>(*seq_no \| 0x8000, tx_buf_); tx_channel_->start_write(...); }\ | **发送响应**：如果需要响应，将序列号\|0x8000作为ACK标识，发送响应数据 |

### 4.5 Endpoint ID体系与JSON描述符

`
Endpoint 0 (特殊端点):
  ┌──────────────────────────────────────┐
  │  JSON Self-Description               │
  │  • 请求: 32位offset                   │
  │  • 响应: JSON片段(从offset开始)        │
  │  • offset=0xFFFFFFFF: 返回JSON版本ID  │
  │                                       │
  │  用途: 客户端通过多次读取端点0获取      │
  │  完整的JSON属性树, 了解所有可用的       │
  │  endpoint及其类型定义                   │
  └──────────────────────────────────────┘

Endpoint 1..N:
  每个端点对应YAML接口定义中的一个属性:
  • get(endpoint_id, input, output) → 读取属性
  • set(endpoint_id, input, output) → 写入属性  
  • invoke(endpoint_id, input, output) → 调用函数

  端点ID和JSON CRC由interface_generator.py自动生成,
  存储在 autogen/endpoints.hpp 中。
`

> **JSON描述符示例** (通过端点0读取):
> `json
> {
>   "name": "odrive",
>   "type": "object",
>   "members": [
>     {"name": "axis0", "type": "Axis", "endpoint_id": 1, ...},
>     {"name": "vbus_voltage", "type": "float32", "endpoint_id": 42, ...}
>   ]
> }
> `
> 客户端拿到JSON后，可以动态构建属性访问接口，无需事先知道所有端点的定义。
> 这就是odrivetool能自动发现和补全所有属性的原因。

### 4.6 Codec\<T\>类型编解码系统

> **文件**: Firmware/fibre-cpp/protocol.hpp:41-113

Fibre使用C++模板特化实现了类型安全的二进制编解码：

`cpp
template<typename T, typename = void>
struct Codec {
    static std::optional<T> decode(cbufptr_t* buffer) { return std::nullopt; }
};

// 特化1: bool (单字节, 0=false, 非0=true)
template<> struct Codec<bool> {
    static std::optional<bool> decode(cbufptr_t* buffer) { 
        return (buffer->begin() == buffer->end()) ? std::nullopt 
            : std::make_optional((bool)*(buffer->begin()++)); 
    }
};

// 特化2: 所有整型 (int8_t ~ uint64_t) 通过SimpleSerializer
template<> struct Codec<int32_t> {
    static std::optional<int32_t> decode(cbufptr_t* buffer) { 
        return SimpleSerializer<int32_t, false>::read(&(buffer->begin()), buffer->end()); 
    }
};

// 特化3: float (按uint32_t解码后reinterpret_cast)
template<> struct Codec<float> {
    static std::optional<float> decode(cbufptr_t* buffer) {
        std::optional<uint32_t> int_val = Codec<uint32_t>::decode(buffer);
        return int_val.has_value() ? std::optional<float>(*reinterpret_cast<float*>(&*int_val)) : std::nullopt;
    }
};

// 特化4: enum (先转底层整型再编解码)
template<typename T>
struct Codec<T, std::enable_if_t<std::is_enum<T>::value>> {
    using int_type = std::underlying_type_t<T>;
    // ...
};

// 特化5: endpoint_ref_t (两个uint16_t: endpoint_id + json_crc)
template<> struct Codec<endpoint_ref_t> {
    // ...
};
`

> **编解码一致性保证**：通过\endpoint_ref_t\的json_crc字段，每次端点操作都会验证
> 固件的JSON描述符CRC与客户端预期的一致。如果固件升级改变了接口，CRC不匹配会立即
> 导致操作失败，避免因接口不一致导致的隐式数据损坏。

### 4.7 Property\<T\>属性模板

> **文件**: Firmware/fibre-cpp/protocol.hpp:266-310

`cpp
template<typename T>
struct Property {
    Property(void* ctx, T(*getter)(void*), void(*setter)(void*, T))
        : ctx_(ctx), getter_(getter), setter_(setter) {}
    Property(T* ctx)
        : ctx_(ctx), 
          getter_([](void* ctx){ return *(T*)ctx; }), 
          setter_([](void* ctx, T val){ *(T*)ctx = val; }) {}
    
    T read() const { return (*getter_)(ctx_); }
    T exchange(std::optional<T> value) const {
        T old_value = (*getter_)(ctx_);
        if (value.has_value()) { (*setter_)(ctx_, *value); }
        return old_value;
    }
    
    void* ctx_;
    T(*getter_)(void*);
    void(*setter_)(void*, T);
};

// const属性的只读版本
template<typename T>
struct Property<const T> {
    // 只有getter, 没有setter
    T read() const { return (*getter_)(ctx_); }
};
`

> **设计分析**：\Property<T>\使用了类型擦除技术。通过给构造函数传递函数指针,
> 可以将任意对象的成员变量或通过getter/setter访问的属性统一封装为Property接口。
> 这是C++中实现反射(runtime introspection)的经典手法，避免了RTTI的运行时开销。
>
> \exchange()\实现了读-可选修改-写语义：总是返回旧值，只在value有值时才写入新值。
> 这使得Fibre协议可以在一个端点操作中同时读取当前值和写入新值。

---

## 5. 物理层实现

### 5.1 USB CDC虚拟串口

> **文件**: Firmware/communication/interface_usb.cpp (238行)

ODrive使用两对USB端点实现双协议通道：
- **CDC ACM端点**: EP1 IN (CDC_IN_EP) / EP2 OUT (CDC_OUT_EP) — 标准CDC串口, 主机看到COM口
- **Native端点**: EP5 IN (ODRIVE_IN_EP) / EP6 OUT (ODRIVE_OUT_EP) — 自定义Bulk端点, 仅供odrivetool使用

#### Stm32UsbTxStream 逐行解读

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 55-63 | \oid Stm32UsbTxStream::start_write(cbufptr_t buffer, ...) { if (handle) *handle = reinterpret_cast<TransferHandle>(this); if (!connected_) { completer.invoke({kStreamClosed, ...}); return; }\ | **连接检查**：USB未连接时拒绝发送 |
| 71-74 | \if (buffer.size() >= USB_TX_DATA_SIZE) { completer.invoke({kStreamError, ...}); return; }\ | **MTU限制**：USB Full Speed Bulk包最大64字节。\USB_TX_DATA_SIZE\通常为64。超过则报错——当前版本不支持分包 |
| 76-79 | \if (completer_ \|\| tx_end_) { completer.invoke({kStreamError, ...}); return; }\ | **单操作限制**：一个Stream同一时间只能有一个写操作 |
| 81-82 | \completer_ = completer; tx_end_ = buffer.end();\ | 保存回调和结束指针 |
| 84-96 | \if (CDC_Transmit_FS(...) != USBD_OK) { tx_end_ = nullptr; completer_.invoke_and_clear({kStreamError, ...}); }\ | **触发USB发送**：调用STM32 USB库的CDC发送函数。\#if HW_VERSION_MAJOR\根据硬件版本选择CDC_Transmit_FS(Full Speed)或CDC_Transmit_HS(High Speed) |

#### Stm32UsbRxStream 逐行解读

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 108-131 | \oid Stm32UsbRxStream::start_read(bufptr_t buffer, ...) { ... rx_end_ = buffer.begin(); if (USBD_CDC_ReceivePacket(&usb_dev_handle, buffer.begin(), buffer.size(), endpoint_num_) != USBD_OK) { ... }\ | **预分配接收**：将用户提供的缓冲区直接传给USB库。USB数据到达时，CDC_Receive_FS回调将数据写入此缓冲区 |

#### USB事件驱动循环

`cpp
// CDC接收完成时由USB中断回调触发 (usbd_cdc_if.c:173, line 223-231)
void usb_rx_process_packet(uint8_t *buf, uint32_t len, uint8_t endpoint_pair) {
    if (endpoint_pair == CDC_OUT_EP && usb_cdc_rx_stream.rx_end_) {
        usb_cdc_rx_stream.rx_end_ += len;          // 更新接收指针
        osMessagePut(usb_event_queue, 5, 0);       // 通知USB线程: CDC RX完成
    } else if (endpoint_pair == ODRIVE_OUT_EP && usb_native_rx_stream.rx_end_) {
        usb_native_rx_stream.rx_end_ += len;
        osMessagePut(usb_event_queue, 6, 0);       // 通知USB线程: Native RX完成
    }
}
`

> **USB事件编码**（事件队列消息值）：
> | 值 | 事件源 | 含义 |
> |----|--------|------|
> | 1 | CDC_Init_FS | USB连接建立 |
> | 2 | CDC_DeInit_FS | USB断开 |
> | 3 | CDC_Transmit_FS回调 | CDC TX完成 |
> | 4 | ODrive_Transmit_FS回调 | Native TX完成 |
> | 5 | CDC_Receive_FS回调 | CDC RX数据到达 |
> | 6 | ODrive_Receive_FS回调 | Native RX数据到达 |
> | 7 | _write() | stdout有数据待发送 |

### 5.2 UART DMA

> **文件**: Firmware/communication/interface_uart.cpp (207行)

ODrive的UART实现使用独特的"DMA环形缓冲区 + 轮询chase"策略：

`
DMA环形缓冲区 (64字节):
┌────────────────────────────────────────────────────────────┐
│  [已处理] [新数据] [空闲]                                    │
│     ↑         ↑        ↑                                   │
│  buf_begin  last_idx  new_idx (NDTR反算)                   │
└────────────────────────────────────────────────────────────┘

NDTR (DMA Non-Data Transfer Register): 
  DMA还剩多少字节未传输。buf_size - NDTR = 当前写入位置

Chase策略:
  控制循环每125us(8kHz)触发一次uart_poll(),
  读取当前DMA写入位置, 处理last_idx~new_idx之间的数据。
`

#### Stm32UartRxStream 逐行解读

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 83-89 | \oid Stm32UartRxStream::start_read(bufptr_t buffer, ...) { completer_ = completer; rx_buf_ = buffer; }\ | UART的"start_read"有些名不副实——它不发起任何DMA操作，只是注册接收缓冲区。真正的数据由控制循环轮询推送 |
| 95-106 | \oid Stm32UartRxStream::did_receive(uint8_t* buffer, size_t length) { ... memcpy(rx_buf.begin(), buffer, chunk); completer_.invoke_and_clear({kStreamOk, rx_buf.begin() + chunk}); }\ | **数据推送**：由uart_server_thread调用，将DMA缓冲区的数据拷贝到协议栈注册的接收缓冲区 |

#### uart_server_thread事件循环

| 行号 | 源码 | 逐行解读 |
|------|------|---------|
| 130 | \osEvent event = osMessageGet(uart_event_queue, osWaitForever);\ | 阻塞等待事件 |
| 137-166 | \case 1: { ... }\ | **周期性poll事件**：由8kHz控制循环触发 |
| 144-148 | \if (huart_->RxState != HAL_UART_STATE_BUSY_RX) { HAL_UART_AbortReceive(huart_); HAL_UART_Receive_DMA(huart_, dma_rx_buffer, sizeof(dma_rx_buffer)); dma_last_rcv_idx = 0; }\ | **DMA恢复**：如果DMA因错误(如溢出)停止，强制重启DMA接收 |
| 150 | \uint32_t new_rcv_idx = UART_RX_BUFFER_SIZE - huart_->hdmarx->Instance->NDTR;\ | **DMA指针追踪**：通过读取DMA的NDTR寄存器反算当前写入位置 |
| 152-154 | \if (new_rcv_idx > UART_RX_BUFFER_SIZE) { continue; }\ | 防御性编程：NDTR值异常时跳过 |
| 156-165 | \if (new_rcv_idx < dma_last_rcv_idx) { uart_rx_stream.did_receive(dma_rx_buffer + dma_last_rcv_idx, UART_RX_BUFFER_SIZE - dma_last_rcv_idx); dma_last_rcv_idx = 0; } if (new_rcv_idx > dma_last_rcv_idx) { ... }\ | **环形缓冲区包络处理**：如果new_idx < last_idx说明DMA绕回(wrapped)，分两段处理 |

`
环形缓冲区绕回示例:
  DMA buffer [64 bytes]:
  ┌─────┬─────────────┬──────────────┐
  │ new │  unread     │   pending    │
  │data │  (old)      │   data       │
  └─────┴─────────────┴──────────────┘
    ↑         ↑             ↑
  new_idx  buf_begin    last_idx
  
  处理: chunk1 = [last_idx..63], chunk2 = [0..new_idx]
`

### 5.3 I2C从机 (已废弃)

> **文件**: Firmware/communication/interface_i2c.cpp (89行)

`cpp
void start_i2c_server() {
    // CAN H = SDA
    // CAN L = SCL
    //HAL_I2C_EnableListen_IT(&hi2c1);
}
`

I2C从机协议在v3.x固件中被完全注释掉（代码在/* ... */块中）。设计思路是：
- STM32作为I2C从机，主机(如Arduino/Raspberry Pi)作为I2C主控
- I2C寄存器地址映射到Fibre端点，实现简单的寄存器读写
- 使用I2C1外设(SCL=CAN_L引脚, SDA=CAN_H引脚的复用功能)

> 废弃原因推测：I2C速度慢(最高400kHz), 且当时硬件设计将I2C引脚与CAN引脚复用导致冲突。

---

## 6. FreeRTOS任务集成

### 6.1 任务优先级分配

| 任务 | 优先级 | 栈大小 | 阻塞方式 | 功能 |
|------|--------|--------|---------|------|
| TIM8_UP_IRQHandler | 最高(HW) | - | 硬件中断 | FOC控制循环 |
| ControlLoop_IRQHandler | 高(SW) | - | 软件中断 | 电流控制+通信poll |
| can_server_thread | osPriorityNormal | 1024B | osSemaphoreWait | CAN收发 |
| usb_server_thread | osPriorityNormal | 4096B | osMessageGet | USB CDC+Native收发 |
| uart_server_thread | osPriorityNormal | 4096B | osMessageGet | UART DMA接收 |
| defaultTask | osPriorityNormal | 可变 | osDelay(1) | 主循环(状态机, LED, etc.) |

> **优先级设计原则**：
> - 控制循环(8kHz)优先级最高，通信任务不能阻塞FOC
> - 三个通信线程同优先级，由FreeRTOS时间片轮转调度
> - 默认主循环优先级最低，所有通信结束后才执行
> - USART线程栈4096字节——注释特别提到"ASCII protocol needs considerable stack space"，
>   因为sscanf等格式化函数会消耗大量栈空间

### 6.2 消息队列与事件驱动

`cpp
// Firmware/MotorControl/main.cpp:827-836
osMessageQDef(uart_event_queue, 4, uint32_t);     // 4槽位, uint32_t消息
uart_event_queue = osMessageCreate(...);

osMessageQDef(usb_event_queue, 7, uint32_t);     // 7槽位
usb_event_queue = osMessageCreate(...);

osSemaphoreDef(sem_can);
sem_can = osSemaphoreCreate(osSemaphore(sem_can), 1);  // 计数信号量, 初始1
osSemaphoreWait(sem_can, 0);  // 先取走信号量(置0), 等待首次CAN事件释放
`

> **队列深度分析**：
> - USB队列7槽位：对应7种USB事件(连接/断开/TX完成×2/RX完成×2/stdout)
> - UART队列4槽位：poll(pending=1)/TX完成(pending=2)/stdout(pending=3)，足够容纳
> - 所有队列使用\osMessagePut(..., 0)\零延迟发送(ISR中调用需要\osMessagePut\而非\osMailPut\)

### 6.3 CAN信号量

CAN服务器线程使用\sem_can\双向步信号量实现事件驱动和定时服务的统一：

`cpp
// 等待: 最多next_service_time ms, 或被CAN事件唤醒
osSemaphoreWait(sem_can, std::max(next_service_time, 1UL));

// 释放信号量的事件源:
// 1. HAL_CAN_RxFifo0MsgPendingCallback → 新消息到达
// 2. HAL_CAN_TxMailbox[0/1/2]CompleteCallback → TX完成(TX mailbox空闲)
// 3. 超时 → service_stack()执行定时任务
`

> **信号量初始化trick**：\osSemaphoreWait(sem_can, 0)\在初始化时立即消耗信号量，
> 使后续\osSemaphoreWait(sem_can, timeout)\真正进入阻塞等待。这是FreeRTOS信号量的
> 常见用法——"先take, 再wait"。

### 6.4 控制循环中的通信触发 uart_poll()

`cpp
// Firmware/communication/interface_uart.cpp:196-200
void uart_poll() {
    if (uart_thread) {  // the thread is only started if UART is enabled
        osMessagePut(uart_event_queue, 1, 0);
    }
}
`

> **调用链**：\sampling_cb() → control_loop_cb() → uart_poll()\
> 每125μs(8kHz)触发一次，在FreeRTOS ISR中向uart_event_queue发送事件1。
> 在115200波特率下，125μs约可传输1.44字节，所以轮询延迟完全可接受。
> 在1Mbaud下，125μs可传输12.5字节，DMA环形缓冲区(64字节)不会溢出。

### 6.5 stdout重定向 _write()

> **文件**: Firmware/communication/communication.cpp:71-93

`cpp
int _write(int file, const char* data, int len) {
    fibre::cbufptr_t buf{(const uint8_t*)data, (const uint8_t*)data + len};

    // 如果UART启用了STDOUT协议
    if (odrv.config_.uart0_protocol == STREAM_PROTOCOL_TYPE_STDOUT ||
        odrv.config_.uart0_protocol == STREAM_PROTOCOL_TYPE_ASCII_AND_STDOUT) {
        uart0_stdout_sink.write(buf);
        if (!uart0_stdout_pending) {
            uart0_stdout_pending = true;
            osMessagePut(uart_event_queue, 3, 0);
        }
    }

    // 如果USB CDC启用了STDOUT协议
    if (odrv.config_.usb_cdc_protocol == STREAM_PROTOCOL_TYPE_STDOUT ||
        odrv.config_.usb_cdc_protocol == STREAM_PROTOCOL_TYPE_ASCII_AND_STDOUT) {
        usb_cdc_stdout_sink.write(buf);
        if (!usb_cdc_stdout_pending) {
            usb_cdc_stdout_pending = true;
            osMessagePut(usb_event_queue, 7, 0);
        }
    }

    return len; // Always pretend that we processed everything
}
`

> **ARM Semihosting替代方案**：ODrive没有使用ARM的标准Semihosting(通过BKPT指令输出)，
> 而是通过重写Newlib的\_write()\函数将\printf\输出重定向到USB CDC或UART。
> 这是嵌入式系统中最常用的printf重定向方案。
>
> **去重保护**：\stdout_pending\标志防止重复向事件队列发送同一类型的stdout事件。
> 如果上一次的stdout数据还没发完，新数据已写入缓冲区，不重复入队——反正队列中的事件
> 会触发处理所有缓冲数据。

### 6.6 协议多路复用 AsyncStreamSinkMultiplexer

`cpp
// interface_usb.cpp:151-153
fibre::AsyncStreamSinkMultiplexer<2> usb_cdc_tx_multiplexer(usb_cdc_tx_stream);
fibre::BufferedStreamSink<64> usb_cdc_stdout_sink(usb_cdc_tx_multiplexer);
AsciiProtocol ascii_over_cdc(&usb_cdc_rx_stream, &usb_cdc_tx_multiplexer);
`

> **Multiplexer模式**：一个物理TX流(USB CDC IN端点)被两个逻辑输出共享：
> - ASCII协议响应(通过ascii_over_cdc → multiplexer)
> - stdout输出(通过usb_cdc_stdout_sink → multiplexer)
>
> \AsyncStreamSinkMultiplexer<N>\内部维护N个虚拟通道，轮流仲裁。
> 由于物理层一次只能有一个写操作，Multiplexer确保两个逻辑流不会冲突。
> 同样UART端也有\uart_tx_multiplexer\为ASCII和stdout共享UART TX。

---

## 7. CANopen CiA402简介与CAN Simple的差异

### 7.1 CANopen CiA402标准概述

CANopen是CAN in Automation (CiA)组织制定的CAN应用层协议标准：
- **CiA301**: CANopen应用层与通信协议基础
- **CiA402**: 驱动与运动控制设备子协议
- **核心机制**:
  - **NMT (Network Management)**: 网络管理，控制节点状态机(初始化→预操作→操作→停止)
  - **SDO (Service Data Object)**: 服务数据对象，可靠的客户端-服务器属性访问(类似Fibre的端点操作)
  - **PDO (Process Data Object)**: 过程数据对象，高效的生产者-消费者实时数据交换(1~8字节)
  - **Object Dictionary**: 对象字典(0x1000~0x9FFF)，标准化的16位索引+8位子索引地址空间
  - **Heartbeat/Node Guarding**: 心跳/节点保护，周期性状态报告
  - **EMCY (Emergency)**: 紧急报文，异常状态上报

`
CANopen CiA402 状态机:
                    ┌─── (2) ──►  Ready to     ── (3) ──►  Switched
  Not ready         │              Switch on                  on
  to switch on ─(1)─┘                                         │
      ▲                                                       │ (4)
      │                                                       ▼
      │                                                    Operation
      │                                                    enabled
      │                                                       │
      └──────────────────── (7,8,9,10) ───────────────────────┘
                              Fault
`

### 7.2 ODrive CAN Simple vs CiA402对比表

| 维度 | CANopen CiA402 | ODrive CAN Simple |
|------|---------------|-------------------|
| 网络管理 | NMT完整状态机 | 无NMT(通过set_axis_requested_state) |
| 对象字典 | 16-bit索引标准字典 | JSON描述符(通过Fibre端点0) |
| 数据访问 | SDO(分段传输>8字节) | 无(只支持8字节帧) |
| 实时数据 | PDO(映射可配置) | 固定周期Rate参数发送 |
| 错误处理 | EMCY紧急报文(8字节) | Heartbeat帧含错误字段 |
| 节点ID | 1~127 (7-bit) | 0~63 (6-bit), 通过SET_AXIS_NODE_ID |
| 心跳 | CANopen标准心跳(状态1字节) | 8字节紧凑心跳(错误+状态+标志) |
| 同步 | SYNC对象(周期同步) | 无(控制循环本地时钟) |
| 标准兼容 | CiA301+402完全兼容 | 部分ID兼容(CANopen NMT/Heartbeat ID预留) |
| 复杂度 | ~1000页规范 | ~500行代码 |
| 适用场景 | 工业自动化集成 | 快速原型、小微系统 |

### 7.3 CAN Simple的简化设计哲学

> **"Simple"的含义**：
> 1. **单一帧语义**：每个CAN ID对应一个明确的操作(读或写一个属性)。不会出现SDO的多帧分段传输或PDO的动态映射。
> 2. **固定编码**：每种帧的数据字节布局由代码硬编码，不需要对象字典查询。
> 3. **无状态协议**：主机可以随时发出任何命令，不需要先进入预操作状态(NMT)。
> 4. **周期性推送**：固件主动按配置速率发送数据，主机只需监听，无需轮询。
> 5. **RTR/0长度约定**：Get类命令使用CAN RTR帧或0长度数据帧触发响应，简单直观。
>
> **代价**：无法与标准CANopen主站(如Beckhoff TwinCAT, Linux CANopen master)即插即用。
> 但对于需要快速原型或简化集成的场景，500行代码 vs 上万行CANopen协议栈的维护成本
> 是巨大的优势。

---

## 8. 竞品通信方案对比

### 8.1 VESC (CAN + UART)

VESC (Benjamin Vedder设计) 使用两套并行的通信协议：
- **CAN**: 支持CANopen兼容的子集，使用类似PDO的周期数据帧
- **UART**: 自定义二进制包协议(基于\PACKET_MAX_PL_LEN=512\字节大包)

`
VESC包格式:
┌──────┬────────┬──────────┬───────┬──────┐
│ 0x02 │ length │ payload  │ CRC16 │ 0x03 │
│ STX  │ 1byte  │ variable │ 2bytes│ ETX  │
└──────┴────────┴──────────┴───────┴──────┘
`

> **与ODrive对比**：
> - VESC的二进制协议面向嵌入式主控(Arduino/NRF)，没有PC端的Python客户端
> - VESC CAN协议更接近CANopen(支持PDO映射)，而ODrive CAN Simple更简单直接
> - VESC包协议512字节载荷 vs ODrive Fibre 127字节(USB原生)或MTU-8
> - VESC的UART使用DMA类似ODrive，但不区分CDC/ASCII/Native三层

### 8.2 MESC (USB CDC)

MESC (Motor Efficient Sensorless Controller) 仅使用USB CDC虚拟串口：
- 无CAN支持
- 无独立的二进制协议——所有通信通过CDC的自定义文本/二进制混合格式
- 无多路复用——CDC只用于单一协议

### 8.3 SimpleFOC (Commander)

SimpleFOC使用"Commander"接口：
- 树莓派/Arduino端运行Python/C++ Commander库
- 通信层可切换: Serial / I2C / SPI / CAN
- 命令格式: 纯文本ASCII(类似ODrive ASCII但功能更丰富)
- 支持步进/速度/角度/力矩控制命令以及PID参数修改
- 无自描述发现机制

### 8.4 四方案综合对比表

| 特性 | ODrive | VESC | MESC | SimpleFOC |
|------|--------|------|------|-----------|
| USB CDC ASCII | ✅ | ❌ | ✅(混合) | ✅ |
| USB Bulk二进制 | ✅ Fibre | ❌ | ❌ | ❌ |
| CAN | ✅ CAN Simple | ✅ CANopen-like | ❌ | ✅(可选) |
| UART ASCII | ✅ | ❌ | ❌ | ✅ |
| UART二进制 | ❌ | ✅ 自定义包 | ✅ | ❌ |
| I2C | ❌(废弃) | ❌ | ❌ | ✅ |
| SPI | ❌ | ❌ | ❌ | ✅ |
| JSON自发现 | ✅ | ❌ | ❌ | ❌ |
| 属性树访问 | ✅(Fibre+ASCII) | ✅(仅部分) | ❌ | ✅(Commander) |
| Python客户端 | ✅ odrivetool | ✅ pyVESC | ✅(基本) | ✅(Python Commander) |
| 协议栈代码量 | ~2000行 | ~3000行 | ~500行 | ~1500行 |
| 多协议复用 | ✅ Multiplexer | ❌ | ❌ | ❌ |
| 看门狗机制 | ✅(每Axis独立) | ❌ | ❌ | ❌ |

> **ODrive通信栈的核心竞争力**：
> 1. **多协议并行无冲突**：三套协议在FreeRTOS上独立运行，通过Multiplexer和事件队列解耦
> 2. **JSON自描述发现**：这是所有对比方案中特有的设计，使得PC端工具完全动态化
> 3. **统一的反射系统**：ASCII和Fibre共享同一套Property/Introspectable/autogen基础设施

---

## 9. 完整通信数据流示例

### 9.1 ASCII: "v 0 1000 0" → 电机旋转

`
Step 1: 用户通过串口终端发送 "v 0 1000 0\r\n"

Step 2: UART DMA环形缓冲区接收
  dma_rx_buffer: [ 'v',' ','0',' ','1','0','0','0',' ','0','\r','\n', ... ]
  
Step 3: uart_poll() (控制循环 @ 8kHz)
  → osMessagePut(uart_event_queue, 1, 0)
  
Step 4: uart_server_thread 被唤醒
  → new_rcv_idx = 64 - NDTR = 12 (收到12字节)
  → uart_rx_stream.did_receive(dma_rx_buffer, 12)
  → ascii_over_uart.on_read_finished({kStreamOk, rx_buf_ + 12})

Step 5: on_read_finished()
  → std::find_if → 找到 '\r' 位置
  → process_line({rx_buf_, rx_buf_ + 11})  // "v 0 1000 0"

Step 6: process_line()
  → 扫描校验和: 无 '*' → use_checksum = false
  → cmd[0] = 'v' → switch → cmd_set_velocity(cmd, false)

Step 7: cmd_set_velocity()
  → sscanf("v 0 1000 0", "v %u %f %f", &motor_number, &vel_setpoint, &torque_feed_forward)
  → motor_number=0, vel_setpoint=1000.0, torque_feed_forward=0.0
  → axes[0].controller_.config_.control_mode = CONTROL_MODE_VELOCITY_CONTROL
  → axes[0].controller_.input_vel_ = 1000.0f
  → axes[0].watchdog_feed()

Step 8: 下一次control_loop_cb() (最多125μs后)
  → controller_.update() 读取 input_vel_ = 1000
  → 速度闭环PID计算
  → 电机开始旋转
`

`
时序图:
  用户终端     UART DMA      uart_thread    ASCII协议     Axis控制器
    │            │              │              │              │
    │ "v 0.."    │              │              │              │
    │───────────►│              │              │              │
    │            │              │              │              │
    │            │  uart_poll() │              │              │
    │            │◄─────────────│              │              │
    │            │  event(1)    │              │              │
    │            │─────────────►│              │              │
    │            │              │ did_receive()│              │
    │            │              │─────────────►│              │
    │            │              │              │ process_line │
    │            │              │              │─────────────►│
    │            │              │              │              │ set vel=1000
    │            │              │              │              │─┐
    │            │              │              │              │ │ 8kHz 控制循环
    │            │              │              │              │◄┘
    │            │              │              │              │ 电机启动
`

### 9.2 CAN: set_input_pos → 位置控制

`
Step 1: 主机发送CAN帧
  CAN ID = (node_id << 5) | MSG_SET_INPUT_POS = (0 << 5) | 0x0C = 0x0C
  CAN Data[8] = {
    float32(pos=10.0) @ bit 0:   0x00, 0x00, 0x20, 0x41
    int16(vel_ff=500, *0.001) @ bit 32:  0xF4, 0x01  → raw=500
    int16(torque_ff=0, *0.001) @ bit 48: 0x00, 0x00
  }

Step 2: bxCAN硬件过滤器匹配
  → 消息进入CAN_RX_FIFO0
  → HAL_CAN_RxFifo0MsgPendingCallback释放sem_can

Step 3: can_server_thread被唤醒
  → process_rx_fifo(CAN_RX_FIFO0)
  → HAL_CAN_GetRxMessage → can_Message_t {id=0x0C, len=8, ...}
  → 遍历subscriptions_找到匹配的回调
  → handle_can_message(msg)

Step 4: handle_can_message()
  → nodeID = msg.id >> 5 = 0
  → 遍历axes: axis[0].config_.can.node_id == 0 → 匹配
  → do_command(axis[0], msg)

Step 5: do_command()
  → cmd = msg.id & 0x1F = 0x0C → MSG_SET_INPUT_POS
  → axis.watchdog_feed()
  → set_input_pos_callback(axis, msg)

Step 6: set_input_pos_callback()
  → pos = can_getSignal<float>(msg, 0, 32, true) → 10.0f
  → vel_ff = can_getSignal<int16_t>(msg, 32, 16, true, 0.001f, 0) → 500*.001=0.5f
  → torque_ff = can_getSignal<int16_t>(msg, 48, 16, true, 0.001f, 0) → 0
  → axis.controller_.set_input_pos_and_steps(10.0f)
  → axis.controller_.input_vel_ = 0.5f
  → axis.controller_.input_torque_ = 0.0f
  → axis.controller_.input_pos_updated()

Step 7: 下一次控制循环
  → controller_.update() → 位置闭环PID → 电机移动到pos=10.0
`

### 9.3 Fibre: odrv0.axis0.controller.input_pos = 1.0

`
Step 1: odrivetool Python代码
  >>> odrv0.axis0.controller.input_pos = 1.0

Step 2: Python端 endpoint查找
  → 查询JSON描述符: endpoint_id for "axis0.controller.input_pos" = 0x0042 (示例)
  → 编码: Codec<float>::encode(1.0) → [0x00, 0x00, 0x80, 0x3F] (IEEE754)

Step 3: LegacyProtocolPacketBased.start_endpoint_operation()
  → seqno = 0x0081 (bit15=0, bit7=1)
  → endpoint_id = 0x0042 | 0x8000 (bit15=1 → 期望响应)
  → rx_len = 8 (期望8字节响应)
  → payload = [0x00, 0x00, 0x80, 0x3F] (float32=1.0)
  → trailer = json_crc_ (端点ID≠0)

Step 4: PacketWrapper.start_write()
  → header = [0xAA, 0x08, CRC8]  (8字节载荷)
  → payload = [0x81, 0x00, 0x42, 0x80, 0x08, 0x00, 0x00, 0x00, 0x80, 0x3F, CRC16_H, CRC16_L]
  → FSM: SendingHeader → SendingPayload → SendingTrailer

Step 5: USB Bulk EP6 OUT传输 (3次USB事务)
  USB Host → ODrive:
    ① SETUP token → 3字节 Header
    ② OUT token   → 8字节 Payload (最大Bulk包64字节，8字节一次完成)
    ③ OUT token   → 2字节 Trailer

Step 6: ODrive firmware端
  → PacketUnwrapper: 接收Header(验证0xAA+CRC8) → Payload → Trailer(验证CRC16)
  → LegacyProtocolPacketBased.on_read_finished()
  → seqno=0x0081, endpoint_id=0x0042, expect_response=true
  → endpoint_handler(0x0042, input, output)
  → 在autogen的dispatch表中查找: endpoint 0x0042 → set_input_pos
  → 写入 axes[0].controller_.input_pos_ = 1.0f
  → 生成响应: output = [旧值: 0x00,0x00,0x00,0x00]

Step 7: 发送ACK响应
  → tx_buf_[0:2] = 0x8081 (seqno|0x8000)
  → tx_buf_[2:6] = [旧position值]
  → PacketWrapper: 封装 → USB Bulk EP5 IN传输

Step 8: Python端接收ACK
  → PacketUnwrapper解封装 → 匹配expected_acks_[0x0081]
  → callback.invoke({kStreamOk, tx_end, rx_end})
  → Python收到确认: 属性已设置为1.0
`

---

## 参考文献

| 序号 | 来源 | 内容 |
|------|------|------|
| 1 | ODrive Firmware源码 | Firmware/communication/ 全部文件 |
| 2 | ODrive Firmware源码 | Firmware/fibre-cpp/legacy_protocol.{hpp,cpp} |
| 3 | ODrive Firmware源码 | Firmware/fibre-cpp/protocol.hpp |
| 4 | ODrive Firmware源码 | Firmware/MotorControl/main.cpp (§Queue/Semaphore初始化) |
| 5 | ODrive Firmware源码 | Firmware/freertos_vars.h (全局RTOS对象声明) |
| 6 | ODrive文档 | docs/ascii-protocol.md (ASCII协议参考) |
| 7 | ODrive文档 | docs/can-protocol.md (CAN Simple协议参考) |
| 8 | CiA CANopen规范 | CiA 301 v4.2.0 (CANopen应用层) |
| 9 | CiA CANopen规范 | CiA 402 v4.1.0 (驱动与运动控制设备行规) |
| 10 | STMicroelectronics | RM0090: STM32F405/415 Reference Manual (§32 bxCAN) |
| 11 | STMicroelectronics | UM1734: STM32Cube USB Device Library User Manual |
| 12 | Koopman, P. | "CRC Polynomial Zoo" — CRC多项式选择参考 |
| 13 | VESC Project | github.com/vedderb/bldc — VESC通信协议实现 |
| 14 | SimpleFOC | github.com/simplefoc/Arduino-FOC — Commander接口实现 |
| 15 | MESC | github.com/davidmartinez/MESC — MESC固件通信层 |
| 16 | FreeRTOS | FreeRTOS Reference Manual v10.x — 队列/信号量/任务API |

---

> **全文总结**：ODrive的通信协议栈是一个精心设计的多层系统，体现了嵌入式系统设计中"简单够用"和"可扩展"
> 之间的平衡。ASCII协议面向人类交互(终端调试)、CAN Simple面向实时控制总线、Fibre RPC面向功能丰富
> 的PC客户端。三层协议共享反射系统和属性树基础设施，通过FreeRTOS事件驱动架构实现完全无阻塞的并行
> 通信，确保8kHz FOC控制循环不受通信任务干扰。

> **文档版本**: v1.0 | **最后更新**: 基于ODrive v0.5.x firmware | **总字数**: ~40KB | **代码引用行数**: ~3000行
