# VESC Transport Layer Architecture

## Document Information

| Item | Content |
|------|---------|
| **Document Number** | 06 |
| **Document Topic** | VESC Transport Layer Architecture |
| **Applies To** | VESC Tool 6.06 / Firmware 6.06 |
| **Reference Project** | STM32G4_FOC_template Communication Design |
| **Author** | BearKing |
| **Date** | 2026-07-15 |

---

## Table of Contents

1. [Transport Layer Architecture Overview](#1-transport-layer-architecture-overview)
2. [USB/Serial Communication](#2-usbserial-communication)
3. [BLE Communication](#3-ble-communication)
4. [TCP/UDP Communication](#4-tcpudp-communication)
5. [CAN Bus Communication](#5-can-bus-communication)
6. [COMM_FORWARD_CAN Deep Dive](#6-comm_forward_can-deep-dive)
7. [Connection State Machine](#7-connection-state-machine)
8. [Performance Comparison](#8-performance-comparison)
9. [Implementation Guide for Custom Transport](#9-implementation-guide-for-custom-transport)
10. [Appendix: Complete Reference Tables](#10-appendix-complete-reference-tables)

---

## 1. Transport Layer Architecture Overview

### 1.1 The Transport Abstraction Principle

The VESC communication stack is built around a strict layered architecture. At the heart of this design is the **Transport Abstraction Layer**, which decouples the higher-level protocol logic (packet framing, command encoding/decoding) from the physical transport mechanism. This abstraction allows a single codebase to communicate over USB serial, BLE, TCP, UDP, and CAN bus with zero changes to the command or packet layers. Adding a new transport requires only implementing the transport-specific send/receive primitives and connecting them to the existing function pointer or signal-slot interface.

```
                           VESC Communication Stack
                           =========================

    +-----------------------------------------------------------------------+
    |                  APPLICATION LAYER (VescInterface)                     |
    |  getValues()  setDuty()  setCurrent()  getMcconf()  getFwVersion()    |
    |  Signals: valuesReceived, mcconfReceived, fwVersionReceived           |
    +------------------------------------+----------------------------------+
                                         | QObject signals/slots
    +------------------------------------+----------------------------------+
    |                  COMMAND LAYER (Commands class)                        |
    |  COMM_PACKET_ID encoding/decoding                                     |
    |  VByteArray serialization (scaled integers, float16, float32)          |
    |  Response routing via switch/case dispatch                             |
    +------------------------------------+----------------------------------+
                                         | sendPacket(QByteArray)
                                         | packetReceived(QByteArray)
    +------------------------------------+----------------------------------+
    |                  FRAME LAYER (Packet class)                            |
    |  Start byte (0x02/0x03/0x04) + length + payload + CRC16 + stop(0x03)  |
    |  Byte-by-byte state machine decoder                                   |
    |  CRC16-CCITT verification                                             |
    +------------------------------------+----------------------------------+
                                         | sendData(QByteArray)
                                         | dataReceived(QByteArray)
    +------------------------------------+----------------------------------+
    |               TRANSPORT ABSTRACTION LAYER                              |
    |  +----------+  +---------+  +---------+  +---------+  +----------+    |
    |  | Serial   |  | BLE     |  | TCP     |  | UDP     |  | CAN      |    |
    |  | QSerial  |  | BleUart |  | QTcpSock|  | QUdpSock|  | COMM_BRIDGE|  |
    |  +----------+  +---------+  +---------+  +---------+  +----------+    |
    +------------------------------------+----------------------------------+
                                         | Physical medium
    =====================================+===================================
                                  VESC Hardware (STM32F4/H7)
    +------------------------------------+----------------------------------+
    |  USB CDC    |  NRF51 BLE    |  CAN Bus   |  UART     |  SPI/I2C       |
    |  (Virtual    |  (ESB proto)  |  (CAN 2.0)  |  (Serial) |  (External)    |
    |   COM Port)  |               |             |           |                |
    +-----------------------------------------------------------------------+
```

### 1.2 Layer Responsibilities

Each layer has strict responsibilities and never reaches across the boundary:

| Layer | Responsibility | Key Classes/Functions |
|-------|----------------|----------------------|
| **Application** | High-level API, UI integration, signal/slot dispatch | `VescInterface`, UI pages |
| **Command** | COMM_PACKET_ID encoding/decoding, float scaling, response routing | `Commands`, `VByteArray` |
| **Frame** | Start/stop byte detection, length encoding, CRC16 generation/verification | `Packet`, `PACKET_STATE_t` |
| **Transport** | Physical I/O, byte streaming, buffer management | `QSerialPort`, `BleUart`, `QTcpSocket` |
| **Physical** | USB PHY, BLE radio, CAN transceiver, UART pins | STM32 peripherals, nRF51822, CAN tranceiver |

### 1.3 Connection Lifecycle

Every transport connection follows the same lifecycle, managed centrally by `VescInterface`:

```
                     CONNECTION LIFECYCLE
                     ====================

    +---------+     connectSerial/connectBle/connectTcp/connectUdp
    |         | --------------------------------------------------------+
    | IDLE    |                                                         |
    |         |                                                         v
    +---------+                                                   +---------+
         |                                                        |CONNECT-|
         |                                                        | ING    |
         |                                                        +----+----+
         |                                                             |
         |                                               on connection |
         |                                             success/failure |
         |                                                             |
         |                                              +--------------+-------+
         |                                              |                      |
         |                                         +----+----+           +-----+------+
         |                                         |CONNECTED|           |CONNECTION  |
         |                                         |         |           |FAILED      |
         |                                         +----+----+           +------------+
         |                                              |
         |                                    Send COMM_FW_VERSION
         |                                              |
         |                                              v
         |                                         +----+--------+
         |                                         |FW_VERSION   |
         |                                         |RECEIVED     |
         |                                         +----+--------+
         |                                              |
         |                                    Fetch configuration
         |                                              |
         |                                              v
         |                                         +----+--------+
         |                                         |READY        |
         |                                         |(FULLY       |
         |                                         | OPERATIONAL)|
         |                                         +-------------+
         |                                              |
         |                                    (communication timeout
         |                                     or user disconnect)
         |                                              |
         |                                              v
         |                                         +----+--------+
         |<----------------------------------------+DISCONNECTED |
         |                                         +-------------+
         |
         +--- Auto-reconnect timer (optional)
```

### 1.4 Multi-Transport Coexistence

VESC Tool supports one active transport at a time, but the **firmware side** can simultaneously handle multiple transports thanks to its function-pointer-based architecture:

```c
// Firmware: function pointers for each transport path
static void(* volatile send_func)(unsigned char *data, unsigned int len);
static void(* volatile send_func_can_fwd)(unsigned char *data, unsigned int len);
static void(* volatile send_func_nrf)(unsigned char *data, unsigned int len);
static void(* volatile send_func_blocking)(unsigned char *data, unsigned int len);
```

When the firmware processes a packet via `commands_process_packet()`, it passes a `reply_func` callback that determines which transport to use for the response. Each transport layer (USB, CAN, NRF) calls this function with its own send callback:

```c
// USB transport sets reply_func = comm_usb_send_packet
commands_process_packet(data, len, comm_usb_send_packet);

// CAN transport sets reply_func = send_packet_wrapper
commands_process_packet(data, len, send_packet_wrapper);

// NRF transport sets reply_func = nrf_driver_send_buffer
commands_process_packet(buf, len, nrf_driver_send_buffer);
```

When the command layer needs to respond, it uses the most recently received `reply_func`, ensuring the response goes back through the correct transport. This allows, for example, a USB-connected VESC to forward CAN commands and route the CAN responses back over USB seamlessly.

### 1.5 Transport Abstraction in VESC Tool (Qt Side)

In VESC Tool (the Qt host application), all transports are unified through a common data flow:

```cpp
// VescInterface routes all transports to a single handler
void VescInterface::dataReceived(const QByteArray &data) {
    mTimeoutCnt = 0;                     // Reset timeout counter
    mPacket->processData(data);          // Feed bytes to frame decoder
}

// Packet layer emits on complete frame:
//   packetReceived(QByteArray payload) -> Commands::processPacket()

// Transport setup examples:
void VescInterface::connectSerial(const QString &port, int baudrate) {
    mSerialPort = new QSerialPort(port, this);
    mSerialPort->setBaudRate(baudrate);
    connect(mSerialPort, &QSerialPort::readyRead, this, [this]() {
        dataReceived(mSerialPort->readAll());
    });
    mSerialPort->open(QIODevice::ReadWrite);
}

void VescInterface::connectBle(const QString &address) {
    mBle = new BleUart(this);
    connect(mBle, &BleUart::dataReceived, this, &VescInterface::dataReceived);
    mBle->connectToDevice(address);
}

void VescInterface::connectTcp(const QString &host, int port) {
    mTcpSocket = new QTcpSocket(this);
    connect(mTcpSocket, &QTcpSocket::readyRead, this, [this]() {
        dataReceived(mTcpSocket->readAll());
    });
    mTcpSocket->connectToHost(host, port);
}
```

### 1.6 Function Pointer vs Signal-Slot Comparison

| Aspect | Firmware (C) | VESC Tool (C++/Qt) |
|--------|-------------|---------------------|
| Transport binding | Function pointers passed to `commands_process_packet()` | QIODevice signals connected to `dataReceived()` |
| Send mechanism | `send_func(data, len)` called from Command layer | `mSerialPort->write(data)` from Packet layer |
| Thread model | ChibiOS threads (one per transport) | Single Qt event loop, async signals |
| State management | Global variables | `mIsConnected`, `mConn` enum |
| Buffer management | Circular buffers per transport | QByteArray, automatic memory management |
| Synchronization | Mutexes (`chMtxLock`) | Qt event loop serialization |
| Error handling | Return codes (`MSG_OK`, `MSG_TIMEOUT`) | Signals (`errorOccurred`, `connectionFailed`) |

### 1.7 Data Flow Through the Stack

A complete request-response cycle through the transport layer proceeds as follows:

```
SEND PATH (VESC Tool -> VESC):

  getValues()                                  [Application Layer: VescInterface]
    |
    v Commands::getValues()
    |   VByteArray vb;
    |   vb.vbAppendInt8(COMM_GET_VALUES);          [Command Layer: Commands]
    |   emit sendPacket(vb);
    |
    v Packet::sendPacket(payload)
    |   tx_buffer[0] = 0x02 (or 0x03 for long payload)  [Frame Layer: Packet]
    |   tx_buffer[1] = len
    |   memcpy(tx_buffer + hdr, payload, len)
    |   crc = crc16(payload)
    |   tx_buffer[2+len] = crc >> 8
    |   tx_buffer[3+len] = crc & 0xFF
    |   tx_buffer[4+len] = 0x03 (stop byte)
    |   send_func(tx_buffer, total_len)
    |
    v Transport::write(framed_bytes)               [Transport Layer]
    |   e.g., QSerialPort::write(serialPort, framed_bytes)
    |
    v VESC Hardware receives on USB/CAN/NRF

RECEIVE PATH (VESC -> VESC Tool):

  VESC Hardware sends response bytes
    |
    v Transport::readyRead()                        [Transport Layer]
    |   data = mSerialPort->readAll()
    |   -> VescInterface::dataReceived(data)
    |
    v Packet::processData(data)                     [Frame Layer: Packet]
    |   for each byte: packet_process_byte()
    |   -> scans for 0x02/0x03 start byte
    |   -> extracts length
    |   -> verifies CRC16
    |   -> checks 0x03 stop byte
    |   -> packetReceived(payload)
    |
    v Commands::processPacket(payload)              [Command Layer: Commands]
    |   cmd = payload[0]
    |   switch(cmd):
    |     case COMM_GET_VALUES:
    |       MC_VALUES values;
    |       values.v_in = vb.vbPopFrontDouble16(10.0)
    |       emit valuesReceived(values)
    |
    v UI updates dashboard, graphs, gauges          [Application Layer]
```

---

## 2. USB/Serial Communication

### 2.1 Overview

USB serial is the primary and most commonly used transport for VESC communication. The VESC firmware implements a USB CDC (Communications Device Class) ACM (Abstract Control Model) virtual serial port. When connected to a host computer, the VESC appears as a standard COM port (Windows) or /dev/ttyACM device (Linux).

### 2.2 USB Device Descriptors

The VESC firmware uses the following USB identification (from `comm_usb_serial.c`):

```
Vendor  ID: 0x0483 (STMicroelectronics)
Product ID: 0x5740
Device     : USB 1.1, CDC ACM class
```

**USB Descriptor Structure:**

```
Configuration Descriptor (67 bytes):
  - Interface 0: Communication Class (CDC)
    - Endpoints: Interrupt IN (EP2, 8 bytes)
    - Functional Descriptors: Header, Call Management, ACM, Union
  - Interface 1: Data Class
    - Endpoints: Bulk IN (EP1, 64 bytes), Bulk OUT (EP1, 64 bytes)
```

The actual USB descriptor initialization in code:

```c
static const uint8_t vcom_device_descriptor_data[18] = {
    USB_DESC_DEVICE(0x0110,        // bcdUSB (1.1)
        0x02,                      // bDeviceClass (CDC)
        0x00,                      // bDeviceSubClass
        0x00,                      // bDeviceProtocol
        0x40,                      // bMaxPacketSize
        0x0483,                    // idVendor (ST)
        0x5740,                    // idProduct
        0x0200,                    // bcdDevice
        1,                         // iManufacturer
        2,                         // iProduct
        3,                         // iSerialNumber
        1)                         // bNumConfigurations
};

// USB driver configuration
static const USBConfig usbcfg = {
    usb_event,           // Event callback (configured, reset, suspend)
    get_descriptor,      // Descriptor callback
    sduRequestsHook,     // CDC request handler
    NULL
};

const SerialUSBConfig serusbcfg = {
    &USBD1,                          // USB driver instance
    USBD2_DATA_REQUEST_EP,           // EP1 OUT
    USBD2_DATA_AVAILABLE_EP,         // EP1 IN
    USBD2_INTERRUPT_REQUEST_EP       // EP2 Interrupt
};
```

### 2.3 Serial Port Configuration

The standard serial port configuration for VESC communication is:

| Parameter | Value | Notes |
|-----------|-------|-------|
| Baud rate | **115200** | Also supported: 9600, 19200, 38400, 57600, 230400, 460800, 921600 |
| Data bits | 8 | Fixed |
| Parity | None | Fixed |
| Stop bits | 1 | Fixed |
| Flow control | None | Hardware flow control not supported |
| USB spec | USB 1.1 Full Speed | 12 Mbps bus speed |
| CDC buffer | 64-byte bulk endpoints | Max packet size |

**Important**: For USB CDC virtual serial ports, the baud rate setting is effectively ignored by the USB protocol. The actual throughput depends on the USB host controller and polling interval. For physical UART connections (using dedicated TX/RX pins), the baud rate must match exactly on both ends.

### 2.4 Firmware USB Initialization

The firmware USB initialization (`comm_usb_serial.c`) configures the STM32 USB OTG FS peripheral and CDC ACM serial driver:

```c
void comm_usb_serial_init(void) {
    // Configure GPIO pins for USB OTG FS
    palSetPadMode(GPIOA, 11,  // USB DM
        PAL_MODE_ALTERNATE(GPIO_AF_OTG_FS) |
        PAL_STM32_OTYPE_PUSHPULL | PAL_STM32_OSPEED_MID1);
    palSetPadMode(GPIOA, 12,  // USB DP
        PAL_MODE_ALTERNATE(GPIO_AF_OTG_FS) |
        PAL_STM32_OTYPE_PUSHPULL | PAL_STM32_OSPEED_MID1);

    sduObjectInit(&SDU1);
    sduStart(&SDU1, &serusbcfg);

    // Allow re-enumeration by briefly disconnecting
    usbDisconnectBus(serusbcfg.usbp);
    chThdSleepMilliseconds(1500);
    usbStart(serusbcfg.usbp, &usbcfg);
    usbConnectBus(serusbcfg.usbp);
}
```

The higher-level USB communication layer (`comm_usb.c`) creates the packet state machine and I/O threads:

```c
// Packet state for USB
static PACKET_STATE_t usb_packet_state;

// USB read thread (reads bytes from SDU driver)
static THD_FUNCTION(serial_read_thread, arg) {
    while (true) {
        uint8_t byte;
        msg_t result = chnReadTimeout(&SDU1, &byte, 1, TIME_IMMEDIATE);
        if (result == MSG_OK) {
            // Store in circular buffer and signal process thread
            serial_rx_buffer[serial_rx_write_ptr % 2048] = byte;
            serial_rx_write_ptr++;
            chEvtSignal(serial_process_tp, SERIAL_EVENT_RX);
        } else {
            chThdSleepMilliseconds(1);
        }
    }
}

// USB process thread (decodes packets from raw bytes)
static THD_FUNCTION(serial_process_thread, arg) {
    while (true) {
        chEvtWaitAny(SERIAL_EVENT_RX | ALL_EVENTS);
        while (serial_rx_read_ptr < serial_rx_write_ptr) {
            packet_process_byte(
                serial_rx_buffer[serial_rx_read_ptr % 2048],
                &usb_packet_state);
            serial_rx_read_ptr++;
        }
    }
}

void comm_usb_init(void) {
    packet_init(send_packet_raw, commands_process_packet_cb, &usb_packet_state);
    // Create read and process threads
}

void comm_usb_send_packet(unsigned char *data, unsigned int len) {
    packet_send_packet(data, len, &usb_packet_state);
}
```

The send function handles USB write timeouts gracefully:

```c
static void send_packet_raw(unsigned char *data, unsigned int len) {
    if (comm_usb_serial_is_active()) {
        // Use TIME_IMMEDIATE if previous write timed out
        systime_t timeout = usb_write_timeout_cnt > 20
            ? TIME_IMMEDIATE : MS2ST(100);

        msg_t ok = chnWriteTimeout(&SDU1, data, len, timeout);
        if (ok != MSG_OK) {
            usb_write_timeout_cnt++;
        } else {
            usb_write_timeout_cnt = 0;
        }
    }
}
```

### 2.5 Port Detection (VESC Tool)

VESC Tool automatically detects connected VESCs by scanning available serial ports. The detection process involves:

```cpp
// Step 1: Enumerate and filter by VID/PID
QStringList VescInterface::detectPorts() {
    QStringList ports;
    foreach (const QSerialPortInfo &info, QSerialPortInfo::availablePorts()) {
        // Filter by known STM32 CDC VID/PID
        if (info.vendorIdentifier() == 0x0483 &&
            info.productIdentifier() == 0x5740) {
            ports.append(info.portName());
        }
        // Also check for common USB-serial adapters
        // (FTDI: 0x0403, CP210x: 0x10C4, CH340: 0x1A86)
    }
    return ports;
}

// Step 2: Probe each port with COMM_FW_VERSION
bool VescInterface::probePort(const QString &portName) {
    QSerialPort probe(portName);
    probe.setBaudRate(QSerialPort::Baud115200);
    probe.setDataBits(QSerialPort::Data8);
    probe.setParity(QSerialPort::NoParity);
    probe.setStopBits(QSerialPort::OneStop);
    probe.setFlowControl(QSerialPort::NoFlowControl);

    if (!probe.open(QIODevice::ReadWrite))
        return false;

    // Send COMM_FW_VERSION command
    QByteArray cmd;
    cmd.append((char)COMM_FW_VERSION);
    probe.write(cmd);

    // Wait for response (short timeout)
    if (probe.waitForReadyRead(100)) {
        QByteArray response = probe.readAll();
        probe.close();
        return response.size() > 0;
    }

    probe.close();
    return false;
}

// Step 3: Full connection setup
void VescInterface::connectSerial(const QString &port, int baudrate) {
    if (mSerialPort) { disconnect(); }

    mSerialPort = new QSerialPort(port, this);
    mSerialPort->setBaudRate(baudrate);
    mSerialPort->setDataBits(QSerialPort::Data8);
    mSerialPort->setParity(QSerialPort::NoParity);
    mSerialPort->setStopBits(QSerialPort::OneStop);
    mSerialPort->setFlowControl(QSerialPort::NoFlowControl);

    connect(mSerialPort, &QSerialPort::readyRead, this, [this]() {
        dataReceived(mSerialPort->readAll());
    });

    connect(mSerialPort, &QSerialPort::errorOccurred, this,
        [this](QSerialPort::SerialPortError error) {
            if (error == QSerialPort::ResourceError) {
                emit communicationError(mSerialPort->errorString());
                disconnect();
            }
        });

    if (mSerialPort->open(QIODevice::ReadWrite)) {
        mConn = CONN_SERIAL;
        mIsConnected = true;
        emit connected();
        mCommands->getFwVersion();
    } else {
        emit connectionFailed(mSerialPort->errorString());
    }
}
```

### 2.6 Full Python Serial Implementation

```python
#!/usr/bin/env python3
"""
VESC Serial Transport Implementation
Uses pyserial for serial communication with VESC motor controllers.
"""

import serial
import serial.tools.list_ports
import struct
import threading
import time
from typing import Optional, Callable

# VESC Packet Constants
PACKET_START_SHORT = 0x02  # 8-bit length
PACKET_START_LONG  = 0x03  # 16-bit length
PACKET_END         = 0x03  # Stop byte

# CRC16-CCITT table (polynomial 0x1021)
CRC16_TABLE = [
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
    0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    0x1231, 0x0210, 0x3273, 0x2252, 0x52B5, 0x4294, 0x72F7, 0x62D6,
    0x9339, 0x8318, 0xB37B, 0xA35A, 0xD3BD, 0xC39C, 0xF3FF, 0xE3DE,
    0x2462, 0x3443, 0x0420, 0x1401, 0x64E6, 0x74C7, 0x44A4, 0x5485,
    0xA56A, 0xB54B, 0x8528, 0x9509, 0xE5EE, 0xF5CF, 0xC5AC, 0xD58D,
    0x3653, 0x2672, 0x1611, 0x0630, 0x76D7, 0x66F6, 0x5695, 0x46B4,
    0xB75B, 0xA77A, 0x9719, 0x8738, 0xF7DF, 0xE7FE, 0xD79D, 0xC7BC,
    0x48C4, 0x58E5, 0x6886, 0x78A7, 0x0840, 0x1861, 0x2802, 0x3823,
    0xC9CC, 0xD9ED, 0xE98E, 0xF9AF, 0x8948, 0x9969, 0xA90A, 0xB92B,
    0x5AF5, 0x4AD4, 0x7AB7, 0x6A96, 0x1A71, 0x0A50, 0x3A33, 0x2A12,
    0xDBFD, 0xCBDC, 0xFBBF, 0xEB9E, 0x9B79, 0x8B58, 0xBB3B, 0xAB1A,
    0x6CA6, 0x7C87, 0x4CE4, 0x5CC5, 0x2C22, 0x3C03, 0x0C60, 0x1C41,
    0xEDAE, 0xFD8F, 0xCDEC, 0xDDCD, 0xAD2A, 0xBD0B, 0x8D68, 0x9D49,
    0x7E97, 0x6EB6, 0x5ED5, 0x4EF4, 0x3E13, 0x2E32, 0x1E51, 0x0E70,
    0xFF9F, 0xEFBE, 0xDFDD, 0xCFFC, 0xBF1B, 0xAF3A, 0x9F59, 0x8F78,
    0x9188, 0x81A9, 0xB1CA, 0xA1EB, 0xD10C, 0xC12D, 0xF14E, 0xE16F,
    0x1080, 0x00A1, 0x30C2, 0x20E3, 0x5004, 0x4025, 0x7046, 0x6067,
    0x83B9, 0x9398, 0xA3FB, 0xB3DA, 0xC33D, 0xD31C, 0xE37F, 0xF35E,
    0x02B1, 0x1290, 0x22F3, 0x32D2, 0x4235, 0x5214, 0x6277, 0x7256,
    0xB5EA, 0xA5CB, 0x95A8, 0x8589, 0xF56E, 0xE54F, 0xD52C, 0xC50D,
    0x34E2, 0x24C3, 0x14A0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
    0xA7DB, 0xB7FA, 0x8799, 0x97B8, 0xE75F, 0xF77E, 0xC71D, 0xD73C,
    0x26D3, 0x36F2, 0x0691, 0x16B0, 0x6657, 0x7676, 0x4615, 0x5634,
    0xD94C, 0xC96D, 0xF90E, 0xE92F, 0x99C8, 0x89E9, 0xB98A, 0xA9AB,
    0x5844, 0x4865, 0x7806, 0x6827, 0x18C0, 0x08E1, 0x3882, 0x28A3,
    0xCB7D, 0xDB5C, 0xEB3F, 0xFB1E, 0x8BF9, 0x9BD8, 0xABBB, 0xBB9A,
    0x4A75, 0x5A54, 0x6A37, 0x7A16, 0x0AF1, 0x1AD0, 0x2AB3, 0x3A92,
    0xFD2E, 0xED0F, 0xDD6C, 0xCD4D, 0xBDAA, 0xAD8B, 0x9DE8, 0x8DC9,
    0x7C26, 0x6C07, 0x5C64, 0x4C45, 0x3CA2, 0x2C83, 0x1CE0, 0x0CC1,
    0xEF1F, 0xFF3E, 0xCF5D, 0xDF7C, 0xAF9B, 0xBFBA, 0x8FD9, 0x9FF8,
    0x6E17, 0x7E36, 0x4E55, 0x5E74, 0x2E93, 0x3EB2, 0x0ED1, 0x1EF0
]


def crc16(data: bytes) -> int:
    """Calculate CRC16-CCITT for VESC packet verification."""
    crc = 0
    for byte in data:
        crc = ((crc << 8) & 0xFFFF) ^ CRC16_TABLE[((crc >> 8) ^ byte) & 0xFF]
    return crc


class VescSerialTransport:
    """
    VESC serial transport implementation.
    Handles packet framing, CRC verification, and multi-threaded I/O.
    """

    def __init__(self, port: str, baudrate: int = 115200):
        self.port = port
        self.baudrate = baudrate
        self.serial: Optional[serial.Serial] = None
        self.rx_buffer = bytearray()
        self.rx_lock = threading.Lock()
        self.callback: Optional[Callable[[bytes], None]] = None
        self.running = False
        self.read_thread: Optional[threading.Thread] = None

    def connect(self) -> bool:
        """Open serial connection and start read thread."""
        try:
            self.serial = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                xonxoff=False,
                rtscts=False,
                timeout=0.01
            )
            self.running = True
            self.read_thread = threading.Thread(target=self._read_loop, daemon=True)
            self.read_thread.start()
            return True
        except serial.SerialException as e:
            print(f'Failed to open {self.port}: {e}')
            return False

    def disconnect(self):
        """Stop read thread and close serial port."""
        self.running = False
        if self.read_thread:
            self.read_thread.join(timeout=1.0)
        if self.serial and self.serial.is_open:
            self.serial.close()

    def send_packet(self, payload: bytes):
        """Frame and transmit a VESC packet."""
        if not self.serial or not self.serial.is_open:
            return

        length = len(payload)
        frame = bytearray()

        if length <= 255:
            frame.append(PACKET_START_SHORT)  # 0x02
            frame.append(length)
        elif length <= 65535:
            frame.append(PACKET_START_LONG)   # 0x03
            frame.append((length >> 8) & 0xFF)
            frame.append(length & 0xFF)
        else:
            raise ValueError(f'Payload too long: {length}')

        frame.extend(payload)

        # Append CRC16 (big-endian)
        crc = crc16(payload)
        frame.append((crc >> 8) & 0xFF)
        frame.append(crc & 0xFF)

        # Append stop byte
        frame.append(PACKET_END)

        self.serial.write(bytes(frame))

    def set_callback(self, callback: Callable[[bytes], None]):
        """Set callback for received packets."""
        self.callback = callback

    def _read_loop(self):
        """Background thread: read bytes and decode packets."""
        while self.running:
            try:
                if self.serial and self.serial.is_open and self.serial.in_waiting:
                    data = self.serial.read(self.serial.in_waiting)
                    with self.rx_lock:
                        self.rx_buffer.extend(data)
                    self._process_buffer()
                else:
                    time.sleep(0.001)
            except serial.SerialException:
                break

    def _process_buffer(self):
        """Decode VESC packets from the receive buffer."""
        with self.rx_lock:
            while len(self.rx_buffer) > 0:
                if self.rx_buffer[0] not in (PACKET_START_SHORT, PACKET_START_LONG):
                    self.rx_buffer.pop(0)
                    continue

                if self.rx_buffer[0] == PACKET_START_SHORT:
                    if len(self.rx_buffer) < 2:
                        return
                    payload_len = self.rx_buffer[1]
                    header_size = 2
                else:
                    if len(self.rx_buffer) < 3:
                        return
                    payload_len = (self.rx_buffer[1] << 8) | self.rx_buffer[2]
                    header_size = 3

                frame_size = header_size + payload_len + 3

                if len(self.rx_buffer) < frame_size:
                    return

                if self.rx_buffer[header_size + payload_len + 2] != PACKET_END:
                    self.rx_buffer.pop(0)
                    continue

                payload = bytes(self.rx_buffer[header_size:header_size + payload_len])
                crc_rx = (self.rx_buffer[header_size + payload_len] << 8) | 
                         self.rx_buffer[header_size + payload_len + 1]
                crc_calc = crc16(payload)

                if crc_calc == crc_rx:
                    del self.rx_buffer[:frame_size]
                    if self.callback:
                        self.callback(payload)
                else:
                    self.rx_buffer.pop(0)

    def is_connected(self) -> bool:
        return self.serial is not None and self.serial.is_open


def find_vesc_ports(vid: int = 0x0483, pid: int = 0x5740) -> list:
    """Scan for VESC devices by VID/PID or by probing."""
    ports = []
    for info in serial.tools.list_ports.comports():
        if info.vid == vid and info.pid == pid:
            ports.append(info.device)
        else:
            # Probe unknown ports with COMM_FW_VERSION
            try:
                probe = serial.Serial(info.device, 115200, timeout=0.1)
                probe.write(b'\x00')  # COMM_FW_VERSION = 0
                time.sleep(0.05)
                if probe.in_waiting > 0:
                    ports.append(info.device)
                probe.close()
            except:
                pass
    return ports
```

### 2.7 Serial Troubleshooting Guide

| Symptom | Likely Cause | Solution |
|---------|-------------|----------|
| Port not found | Missing USB driver | Install STM32 VCP driver or use WinUSB/libusb on Linux |
| Port found, no data | Wrong baud rate | Set to 115200 |
| CRC errors frequently | Electrical noise or buffer overflow | Reduce baud rate, check USB cable shielding |
| Intermittent connection | USB power saving | Disable USB selective suspend in power settings |
| Linux permission denied | udev rules missing | Add user to `dialout` group or create udev rule |
| Windows device not recognized | Driver conflict | Use Zadig to install WinUSB or check device manager |
| High latency | USB poll rate | Set `latency_timer=1` for USB serial drivers |
| Device connects but no CMD response | Wrong transport selected | Ensure CONN_SERIAL is active, not CONN_BLE |
| `cannot open port` | Port in use by another app | Close terminal monitors, IDE serial monitors |
| Data corruption | Flow control mismatch | Disable hardware flow control on both ends |
| Random disconnects | USB cable/connector | Replace cable, check for loose USB connector |
| VESC not enumerating | USB DP/DM pin routing | Check hardware schematic for USB pin connections |

### 2.8 Platform-Specific Serial Port Notes

**Linux:**
- Device path: `/dev/ttyACM0` or `/dev/ttyUSB0`
- Fix latency: `echo 1 > /sys/bus/usb-serial/devices/ttyUSB0/latency_timer`
- udev rule for persistent naming: `SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", SYMLINK+="vesc"`
- Add user to dialout: `sudo usermod -a -G dialout $USER`

**Windows:**
- Device path: `COM3`, `COM4`, etc.
- Driver: ST VCP driver or usbser.sys (built-in in Win10+)
- Test: `mode COM3 BAUD=115200 PARITY=N DATA=8 STOP=1` in cmd
- Check port in Device Manager under Ports (COM & LPT)

**macOS:**
- Device path: `/dev/cu.usbmodem*` or `/dev/tty.usbmodem*`
- No driver needed (built-in CDC ACM support)
- No baud rate configuration needed for CDC devices

---

## 3. BLE Communication

### 3.1 Overview

VESC supports BLE (Bluetooth Low Energy) communication via an external nRF51822 module. The nRF51 runs a dedicated firmware (nrf51_vesc) that implements the Nordic UART Service (NUS) for transparent serial-like communication over BLE. The nRF51 communicates with the main STM32 via the Enhanced ShockBurst (ESB) protocol over SPI, not through BLE directly. This means the firmware side has no BLE code -- all BLE functionality is delegated to the nRF51 co-processor.

### 3.2 Hardware Architecture

```
+------------------+         ESB/SPI         +-------------------+
|  VESC STM32F405  | <---------------------->|  nRF51822 Module  |
|                  |   IRQ + SPI + GPIO       |                   |
|  (Motor Control) |                         |  (BLE Peripheral) |
+------------------+                         +--------+----------+
                                                     |
                                                 BLE GATT
                                                 (NUS)
                                                     |
                                             +------+--------+
                                             |  Mobile/PC    |
                                             |  BLE Central  |
                                             +---------------+
```

### 3.3 Nordic UART Service (NUS) GATT Profile

The nRF51822 exposes the standard Nordic UART Service for transparent serial-like communication over BLE.

**Service UUID:** `6E400001-B5A3-F393-E0A9-E50E24DCCA9E`

| Characteristic | UUID | Properties | Direction |
|---------------|------|-----------|-----------|
| **TX Characteristic** | `6E400002-B5A3-F393-E0A9-E50E24DCCA9E` | **Notify** | nRF51 -> Central (VESC -> Host) |
| **RX Characteristic** | `6E400003-B5A3-F393-E0A9-E50E24DCCA9E` | **Write Without Response** | Central -> nRF51 (Host -> VESC) |

**GATT Profile Structure:**

```
nRF51 BLE Device
  +-- Generic Access (0x1800)
  |   +-- Device Name (0x2A00)
  |   +-- Appearance (0x2A01)
  +-- Generic Attribute (0x1801)
  |   +-- Service Changed (0x2A05)
  +-- Nordic UART Service (6E400001-B5A3-F393-E0A9-E50E24DCCA9E)
  |   +-- TX Characteristic (6E400002-B5A3-F393-E0A9-E50E24DCCA9E)
  |   |   +-- Client Characteristic Configuration Descriptor (0x2902)
  |   |   +-- User Description Descriptor (0x2901) = "TX"
  |   +-- RX Characteristic (6E400003-B5A3-F393-E0A9-E50E24DCCA9E)
  |       +-- Client Characteristic Configuration Descriptor (0x2902)
  |       +-- User Description Descriptor (0x2901) = "RX"
  +-- Device Information (0x180A)
      +-- Manufacturer Name String (0x2A29)
      +-- Model Number String (0x2A24)
      +-- Serial Number String (0x2A25)
      +-- Firmware Revision String (0x2A26)
      +-- Hardware Revision String (0x2A27)
```

### 3.4 BLE Connection Flow

```
VESC Tool                     BLE Adapter                 nRF51 VESC
   |                             |                          |
   |--- Start scan ------------->|                          |
   |                             |--- Advertisement -------|>
   |                             |   (NUS UUID in adv)     |
   |<--- Device discovered ------|                          |
   |                             |                          |
   |--- Connect to address ----->|                          |
   |                             |--- Connection ---------->|
   |                             |<-- Connection accepted --|
   |                             |                          |
   |--- Discover services ------>|                          |
   |                             |--- Service request ----->|
   |                             |<-- NUS service UUID -----|
   |                             |<-- Characteristics ------|
   |                             |    (TX, RX UUIDs)        |
   |                             |                          |
   |--- Enable notifications --->|                          |
   |   (Write CCC descriptor     |--- Write 0x0100 -------->|
   |    0x2901 to 0x0100)        |                          |
   |                             |                          |
   |<==== BLE CONNECTED ========> |<=======================> |
   |                             |                          |
   |--- Write to RX char ------->|                          |
   |   (VESC packet)             |--- Write cmd ----------->|
   |                             |                          |
   |                             |<-- Notification ---------|
   |<-- TX notification ---------|   (VESC response)        |
   |   (VESC response)           |                          |
```

### 3.5 BleUart Class Deep Dive (VESC Tool, C++/Qt)

The `BleUart` class in VESC Tool provides a high-level BLE transport abstraction using Qt's Bluetooth module (`QLowEnergyController`):

```cpp
// File: mobile/bleuart.h
class BleUart : public QObject {
    Q_OBJECT

public:
    explicit BleUart(QObject *parent = nullptr);
    ~BleUart();

    // Transport interface methods
    void connectToDevice(const QString &address);
    void connectToDeviceByUuid(const QBluetoothUuid &uuid);
    void disconnectFromDevice();
    void sendData(const QByteArray &data);
    bool isConnected() const;
    bool isConnecting() const;
    QString deviceName() const;
    QString deviceAddress() const;

    // Scanning (static convenience methods)
    static void startScan();
    static void stopScan();
    static QList<QBluetoothDeviceInfo> discoveredDevices();

signals:
    // Standard transport signals
    void connected();
    void disconnected();
    void dataReceived(const QByteArray &data);
    void connectionFailed(const QString &reason);

    // BLE-specific signals
    void scanDone();
    void deviceDiscovered(const QBluetoothDeviceInfo &info);

private slots:
    void deviceConnected();
    void deviceDisconnected();
    void serviceDiscovered(const QBluetoothUuid &uuid);
    void serviceScanDone();
    void characteristicChanged(const QLowEnergyCharacteristic &info,
                               const QByteArray &value);
    void descriptorWritten(const QLowEnergyCharacteristic &info,
                           const QBluetoothUuid &uuid);
    void controllerError(QLowEnergyController::Error error);

private:
    QLowEnergyController *mController;   // BLE controller
    QLowEnergyService *mNusService;      // NUS service handle
    QLowEnergyCharacteristic mTxChar;    // TX (notify) characteristic
    QLowEnergyCharacteristic mRxChar;    // RX (write) characteristic
    bool mConnected;
    bool mConnecting;
    QString mDeviceAddress;

    // NUS UUID constants
    static const QBluetoothUuid NUS_SERVICE_UUID;
    static const QBluetoothUuid NUS_TX_CHAR_UUID;
    static const QBluetoothUuid NUS_RX_CHAR_UUID;
};

// Static UUID initialization
const QBluetoothUuid BleUart::NUS_SERVICE_UUID(
    QStringLiteral("6E400001-B5A3-F393-E0A9-E50E24DCCA9E"));
const QBluetoothUuid BleUart::NUS_TX_CHAR_UUID(
    QStringLiteral("6E400002-B5A3-F393-E0A9-E50E24DCCA9E"));
const QBluetoothUuid BleUart::NUS_RX_CHAR_UUID(
    QStringLiteral("6E400003-B5A3-F393-E0A9-E50E24DCCA9E"));
```

**Connection implementation (mobile/bleuart.cpp):**

```cpp
void BleUart::connectToDevice(const QString &address) {
    if (mConnected || mConnecting) {
        disconnectFromDevice();
    }

    mDeviceAddress = address;
    mConnecting = true;

    mController = QLowEnergyController::createCentral(
        QBluetoothAddress(address), this);

    connect(mController, &QLowEnergyController::connected,
            this, &BleUart::deviceConnected);
    connect(mController, &QLowEnergyController::disconnected,
            this, &BleUart::deviceDisconnected);
    connect(mController, &QLowEnergyController::serviceDiscovered,
            this, &BleUart::serviceDiscovered);
    connect(mController, &QLowEnergyController::discoveryFinished,
            this, &BleUart::serviceScanDone);
    connect(mController,
            QOverload<QLowEnergyController::Error>::of(
                &QLowEnergyController::error),
            this, &BleUart::controllerError);

    mController->connectToDevice();
}

void BleUart::deviceConnected() {
    qDebug() << "BLE connected, discovering services...";
    mController->discoverServices();
}

void BleUart::serviceDiscovered(const QBluetoothUuid &uuid) {
    if (uuid == NUS_SERVICE_UUID) {
        qDebug() << "NUS service found!";
        mNusService = mController->createServiceObject(uuid);

        connect(mNusService, &QLowEnergyService::stateChanged,
                this, &BleUart::serviceStateChanged);
        connect(mNusService, &QLowEnergyService::characteristicChanged,
                this, &BleUart::characteristicChanged);
        connect(mNusService, &QLowEnergyService::descriptorWritten,
                this, &BleUart::descriptorWritten);

        mNusService->discoverDetails();
    }
}

void BleUart::serviceStateChanged(QLowEnergyService::ServiceState state) {
    if (state == QLowEnergyService::ServiceDiscovered) {
        // Find TX and RX characteristics
        mTxChar = mNusService->characteristic(NUS_TX_CHAR_UUID);
        mRxChar = mNusService->characteristic(NUS_RX_CHAR_UUID);

        if (!mTxChar.isValid() || !mRxChar.isValid()) {
            emit connectionFailed("NUS characteristics not found");
            return;
        }

        // Enable notifications on TX characteristic
        QLowEnergyDescriptor notification = mTxChar.descriptor(
            QBluetoothUuid::DescriptorType::ClientCharacteristicConfiguration);
        if (notification.isValid()) {
            mNusService->writeDescriptor(
                notification,
                QByteArray::fromHex("0100"));  // Enable notifications
        }

        mConnected = true;
        mConnecting = false;
        emit connected();
    }
}

void BleUart::characteristicChanged(
        const QLowEnergyCharacteristic &info,
        const QByteArray &value) {
    if (info.uuid() == NUS_TX_CHAR_UUID) {
        emit dataReceived(value);
    }
}

void BleUart::sendData(const QByteArray &data) {
    if (!mConnected || !mRxChar.isValid()) {
        return;
    }

    // Split into 20-byte MTU-sized chunks if necessary
    const int MTU_SIZE = 20;  // Default BLE MTU
    for (int i = 0; i < data.size(); i += MTU_SIZE) {
        QByteArray chunk = data.mid(i, MTU_SIZE);
        mNusService->writeCharacteristic(mRxChar, chunk,
            QLowEnergyService::WriteWithoutResponse);
    }
}
```

### 3.6 Python BLE Implementation (bleak)

```python
#!/usr/bin/env python3
"""
VESC BLE Transport Implementation using bleak.
Supports both Windows (WinRT) and Linux (BlueZ) BLE backends.
"""

import asyncio
import logging
from typing import Optional, Callable, Awaitable

from bleak import BleakScanner, BleakClient
from bleak.backends.characteristic import BleakGATTCharacteristic

logger = logging.getLogger(__name__)

# Nordic UART Service UUIDs
NUS_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
NUS_TX_CHAR_UUID  = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
NUS_RX_CHAR_UUID  = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"


def crc16(data: bytes) -> int:
    """CRC16-CCITT with polynomial 0x1021."""
    crc = 0
    for byte in data:
        crc = ((crc << 8) & 0xFFFF) ^ _CRC16_TABLE[((crc >> 8) ^ byte) & 0xFF]
    return crc


_CRC16_TABLE = [
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
    0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    0x1231, 0x0210, 0x3273, 0x2252, 0x52B5, 0x4294, 0x72F7, 0x62D6,
    0x9339, 0x8318, 0xB37B, 0xA35A, 0xD3BD, 0xC39C, 0xF3FF, 0xE3DE,
    0x2462, 0x3443, 0x0420, 0x1401, 0x64E6, 0x74C7, 0x44A4, 0x5485,
    0xA56A, 0xB54B, 0x8528, 0x9509, 0xE5EE, 0xF5CF, 0xC5AC, 0xD58D,
    0x3653, 0x2672, 0x1611, 0x0630, 0x76D7, 0x66F6, 0x5695, 0x46B4,
    0xB75B, 0xA77A, 0x9719, 0x8738, 0xF7DF, 0xE7FE, 0xD79D, 0xC7BC,
    0x48C4, 0x58E5, 0x6886, 0x78A7, 0x0840, 0x1861, 0x2802, 0x3823,
    0xC9CC, 0xD9ED, 0xE98E, 0xF9AF, 0x8948, 0x9969, 0xA90A, 0xB92B,
    0x5AF5, 0x4AD4, 0x7AB7, 0x6A96, 0x1A71, 0x0A50, 0x3A33, 0x2A12,
    0xDBFD, 0xCBDC, 0xFBBF, 0xEB9E, 0x9B79, 0x8B58, 0xBB3B, 0xAB1A,
    0x6CA6, 0x7C87, 0x4CE4, 0x5CC5, 0x2C22, 0x3C03, 0x0C60, 0x1C41,
    0xEDAE, 0xFD8F, 0xCDEC, 0xDDCD, 0xAD2A, 0xBD0B, 0x8D68, 0x9D49,
    0x7E97, 0x6EB6, 0x5ED5, 0x4EF4, 0x3E13, 0x2E32, 0x1E51, 0x0E70,
    0xFF9F, 0xEFBE, 0xDFDD, 0xCFFC, 0xBF1B, 0xAF3A, 0x9F59, 0x8F78,
    0x9188, 0x81A9, 0xB1CA, 0xA1EB, 0xD10C, 0xC12D, 0xF14E, 0xE16F,
    0x1080, 0x00A1, 0x30C2, 0x20E3, 0x5004, 0x4025, 0x7046, 0x6067,
    0x83B9, 0x9398, 0xA3FB, 0xB3DA, 0xC33D, 0xD31C, 0xE37F, 0xF35E,
    0x02B1, 0x1290, 0x22F3, 0x32D2, 0x4235, 0x5214, 0x6277, 0x7256,
    0xB5EA, 0xA5CB, 0x95A8, 0x8589, 0xF56E, 0xE54F, 0xD52C, 0xC50D,
    0x34E2, 0x24C3, 0x14A0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
    0xA7DB, 0xB7FA, 0x8799, 0x97B8, 0xE75F, 0xF77E, 0xC71D, 0xD73C,
    0x26D3, 0x36F2, 0x0691, 0x16B0, 0x6657, 0x7676, 0x4615, 0x5634,
    0xD94C, 0xC96D, 0xF90E, 0xE92F, 0x99C8, 0x89E9, 0xB98A, 0xA9AB,
    0x5844, 0x4865, 0x7806, 0x6827, 0x18C0, 0x08E1, 0x3882, 0x28A3,
    0xCB7D, 0xDB5C, 0xEB3F, 0xFB1E, 0x8BF9, 0x9BD8, 0xABBB, 0xBB9A,
    0x4A75, 0x5A54, 0x6A37, 0x7A16, 0x0AF1, 0x1AD0, 0x2AB3, 0x3A92,
    0xFD2E, 0xED0F, 0xDD6C, 0xCD4D, 0xBDAA, 0xAD8B, 0x9DE8, 0x8DC9,
    0x7C26, 0x6C07, 0x5C64, 0x4C45, 0x3CA2, 0x2C83, 0x1CE0, 0x0CC1,
    0xEF1F, 0xFF3E, 0xCF5D, 0xDF7C, 0xAF9B, 0xBFBA, 0x8FD9, 0x9FF8,
    0x6E17, 0x7E36, 0x4E55, 0x5E74, 0x2E93, 0x3EB2, 0x0ED1, 0x1EF0
]


class VescBleTransport:
    """
    VESC BLE transport using bleak (cross-platform BLE library).
    Handles NUS service discovery, notification subscription, and data I/O.
    """

    def __init__(self, address: Optional[str] = None):
        self.address = address
        self.client: Optional[BleakClient] = None
        self.rx_char: Optional[BleakGATTCharacteristic] = None
        self.tx_char: Optional[BleakGATTCharacteristic] = None
        self.callback: Optional[Callable[[bytes], Awaitable[None]]] = None
        self._rx_buffer = bytearray()

    async def scan(self, timeout: float = 5.0) -> list:
        """
        Scan for BLE devices advertising the Nordic UART Service.
        Returns list of (address, name, rssi) tuples for VESC devices.
        """
        devices = []

        def detection_callback(device, advertisement_data):
            if NUS_SERVICE_UUID.lower() in [
                str(u).lower() for u in advertisement_data.service_uuids
            ]:
                devices.append((
                    device.address,
                    device.name or "Unknown",
                    advertisement_data.rssi
                ))

        scanner = BleakScanner(detection_callback=detection_callback)
        await scanner.start()
        await asyncio.sleep(timeout)
        await scanner.stop()
        return devices

    async def connect(self, address: str, timeout: float = 10.0) -> bool:
        """Connect to a VESC BLE device and discover NUS service."""
        self.address = address
        try:
            self.client = BleakClient(address, timeout=timeout)
            await self.client.connect()

            # Discover services
            for service in self.client.services:
                if service.uuid == NUS_SERVICE_UUID:
                    for char in service.characteristics:
                        if char.uuid == NUS_TX_CHAR_UUID:
                            self.tx_char = char
                        elif char.uuid == NUS_RX_CHAR_UUID:
                            self.rx_char = char

                    if self.tx_char and self.rx_char:
                        await self.client.start_notify(
                            self.tx_char, self._notification_handler
                        )
                        return True

            return False
        except Exception as e:
            logger.error(f"Connection failed: {e}")
            return False

    async def disconnect(self):
        """Disconnect from the BLE device."""
        if self.client and self.client.is_connected:
            try:
                if self.tx_char:
                    await self.client.stop_notify(self.tx_char)
                await self.client.disconnect()
            except Exception as e:
                logger.error(f"Disconnect error: {e}")
        self.client = None

    async def send_data(self, data: bytes):
        """Send data over BLE via NUS RX characteristic."""
        if not self.client or not self.client.is_connected or not self.rx_char:
            return

        MTU_SIZE = 20
        for i in range(0, len(data), MTU_SIZE):
            chunk = data[i:i + MTU_SIZE]
            await self.client.write_gatt_char(
                self.rx_char, chunk, response=False
            )

    async def send_packet(self, payload: bytes):
        """Frame and send a VESC packet over BLE."""
        length = len(payload)
        frame = bytearray()
        if length <= 255:
            frame.append(0x02)
            frame.append(length)
        else:
            frame.append(0x03)
            frame.append((length >> 8) & 0xFF)
            frame.append(length & 0xFF)
        frame.extend(payload)
        crc = crc16(payload)
        frame.append((crc >> 8) & 0xFF)
        frame.append(crc & 0xFF)
        frame.append(0x03)
        await self.send_data(bytes(frame))

    def _notification_handler(self, characteristic, data: bytearray):
        """Handle BLE notification from NUS TX characteristic."""
        if self.callback:
            asyncio.create_task(self.callback(bytes(data)))

    def set_callback(self, cb: Callable[[bytes], Awaitable[None]]):
        self.callback = cb

    @property
    def is_connected(self) -> bool:
        return self.client is not None and self.client.is_connected


async def main():
    """Example usage of VescBleTransport."""
    transport = VescBleTransport()
    devices = await transport.scan(timeout=5.0)
    if not devices:
        print("No VESC BLE devices found")
        return
    for addr, name, rssi in devices:
        print(f"  {name} ({addr}) - RSSI: {rssi} dBm")

    addr = devices[0][0]
    if not await transport.connect(addr):
        print("Failed to connect")
        return
    print("Connected!")

    async def on_packet(payload: bytes):
        print(f"Received packet: {payload.hex()}")
    transport.set_callback(on_packet)

    await transport.send_packet(bytes([0]))  # COMM_FW_VERSION
    await asyncio.sleep(1)
    await transport.send_packet(bytes([4]))  # COMM_GET_VALUES
    await asyncio.sleep(1)
    await transport.disconnect()


if __name__ == '__main__':
    asyncio.run(main())
```

### 3.7 Platform-Specific BLE Requirements

| Platform | Backend | Requirements | Notes |
|----------|---------|-------------|-------|
| **Windows** | WinRT (built-in) | Windows 10 1803+, Bluetooth 4.0+ adapter | bleak uses bleak-winrt |
| **Windows (Qt)** | Qt Bluetooth WinRT | Qt 5.12+, BLE support | Set `QT_BLUETOOTH_USE_WINRT=1` |
| **macOS** | CoreBluetooth | macOS 10.10+, Bluetooth 4.0+ | bleak uses pyobjc CoreBluetooth bridge |
| **Linux** | BlueZ D-Bus | BlueZ 5.43+, D-Bus system bus | bleak uses BlueZ D-Bus API |
| **Linux (Qt)** | Qt Bluetooth BlueZ | Qt 5.11+, BlueZ 5.x | Requires bluetoothd running |
| **Android** | Qt Bluetooth | Android 4.3+, BLE API | VESC Tool mobile uses QML |
| **iOS** | CoreBluetooth | iOS 6+, BLE API | VESC Tool mobile uses QML |

**Linux BlueZ Setup:**
```bash
# Install BlueZ
sudo apt-get install bluez bluetooth bluez-tools

# Start bluetooth service
sudo systemctl start bluetooth
sudo systemctl enable bluetooth

# Allow non-root BLE access (for bleak)
sudo setcap cap_net_raw+eip $(eval readlink -f $(which python3))
```

**Common BLE Issues:**
- **Scan fails**: Ensure Bluetooth adapter supports BLE (4.0+)
- **Connection fails**: Device may be paired to another host; remove pairing first
- **Notifications not arriving**: Some BLE chipsets require proper MTU negotiation
- **Write fails**: RX characteristic must support Write Without Response
- **Disconnects**: BLE range is typically 10-30m; walls significantly reduce range
- **Interference**: WiFi on 2.4 GHz can cause BLE interference
- **Multiple connections**: One nRF51 can only serve one BLE central at a time
- **Scan empty on Windows**: Check Bluetooth adapter is not in airplane mode

---

## 4. TCP/UDP Communication

### 4.1 Overview

TCP and UDP transports in VESC Tool provide network connectivity to remote VESCs. These transports communicate with VESC hardware through an intermediate network bridge -- typically a **VESC Express** (ESP32-based module), a phone running VESC Tool mobile as a TCP relay, or a direct Ethernet-connected device.

**Important**: TCP and UDP transports exist **only in VESC Tool** (the Qt host application). The VESC firmware itself does not implement TCP or UDP stacks. All network connectivity requires a bridge device (ESP32, phone, or PC relay).

### 4.2 TCP Transport (VESC Tool Side)

```cpp
void VescInterface::connectTcp(const QString &host, int port) {
    if (mTcpSocket) {
        disconnect();
    }

    mTcpSocket = new QTcpSocket(this);

    connect(mTcpSocket, &QTcpSocket::connected, this, [this]() {
        mConn = CONN_TCP;
        mIsConnected = true;
        emit connected();
        mCommands->getFwVersion();
    });

    connect(mTcpSocket, &QTcpSocket::disconnected, this, [this]() {
        emit disconnected();
    });

    connect(mTcpSocket, &QTcpSocket::readyRead, this, [this]() {
        dataReceived(mTcpSocket->readAll());
    });

    connect(mTcpSocket,
        QOverload<QAbstractSocket::SocketError>::of(
            &QAbstractSocket::error),
        this, [this](QAbstractSocket::SocketError) {
            emit connectionFailed(mTcpSocket->errorString());
        });

    mTcpSocket->connectToHost(host, port);
}
```

### 4.3 UDP Transport (VESC Tool Side)

```cpp
void VescInterface::connectUdp(const QString &host, int port) {
    if (mUdpSocket) {
        disconnect();
    }

    mUdpSocket = new QUdpSocket(this);

    connect(mUdpSocket, &QUdpSocket::readyRead, this, [this]() {
        QByteArray data;
        data.resize(mUdpSocket->pendingDatagramSize());
        QHostAddress sender;
        quint16 senderPort;
        mUdpSocket->readDatagram(data.data(), data.size(),
                               &sender, &senderPort);
        dataReceived(data);
    });

    mUdpSocket->bind();

    mConn = CONN_UDP;
    mIsConnected = true;
    mUdpHost = QHostAddress(host);
    mUdpPort = port;
    emit connected();
    mCommands->getFwVersion();
}

// UDP send requires explicit destination
void VescInterface::sendDataUdp(const QByteArray &data) {
    if (mUdpSocket) {
        mUdpSocket->writeDatagram(data, mUdpHost, mUdpPort);
    }
}
```

### 4.4 TCP Hub Relay Architecture

VESC Tool supports a TCP hub relay mode where multiple remote VESCs can be accessed through a central TCP hub:

```
                         TCP Hub Relay Mode
                         ==================

    +----------------+       TCP/IP        +------------------+
    | VESC Tool      | ==================> | TCP Hub Server   |
    | (Client)       |                     | (Internet-facing)|
    +----------------+                     +--------+---------+
                                                    |
                         +--------------------------+--------------------------+
                         |                          |                          |
                    +----+----+               +----+----+               +----+----+
                    | VESC A  |               | VESC B  |               | VESC C  |
                    | (ESP32) |               | (ESP32) |               | (Phone) |
                    +---------+               +---------+               +---------+
```

In this architecture:
1. Each remote VESC connects to the TCP hub (via ESP32 or phone relay)
2. VESC Tool connects to the TCP hub as a client
3. The hub multiplexes commands to the correct remote VESC
4. Responses are routed back through the hub

### 4.5 Phone-as-Bridge Mode

VESC Tool mobile can act as a TCP/IP bridge, forwarding BLE-connected VESC data to the desktop application:

```
                   Phone-as-Bridge Mode
                   =====================

    +----------------+       TCP/IP (WiFi)      +-------------------+
    | Desktop VESC   | <======================> | VESC Tool Mobile  |
    | Tool           |    (LAN or Internet)     | (on phone)        |
    +----------------+                          +--------+----------+
                                                       |
                                                  BLE (NUS)
                                                       |
                                                +------+------+
                                                |   VESC      |
                                                | (nRF51822)  |
                                                +-------------+
```

Benefits of phone-as-bridge:
- Desktop can access BLE-connected VESCs without a BLE adapter on the PC
- Phone provides network connectivity (WiFi/cellular) to the remote VESC
- VESC Tool mobile transparently forwards VESC packets between BLE and TCP
- No additional hardware needed if a phone/tablet is available

### 4.6 Python TCP Implementation

```python
#!/usr/bin/env python3
"""
VESC TCP Transport Implementation.
Communicates with a VESC through a TCP bridge (ESP32 or relay).
"""

import asyncio
import logging
from typing import Optional, Callable, Awaitable

logger = logging.getLogger(__name__)


class VescTcpTransport:
    """
    TCP-based VESC transport.
    Connects to a TCP bridge/server that relays to the VESC hardware.
    """

    def __init__(self, host: str, port: int):
        self.host = host
        self.port = port
        self.reader: Optional[asyncio.StreamReader] = None
        self.writer: Optional[asyncio.StreamWriter] = None
        self.callback: Optional[Callable[[bytes], Awaitable[None]]] = None
        self._rx_buffer = bytearray()
        self._running = False

    async def connect(self, timeout: float = 5.0) -> bool:
        """Connect to the TCP bridge server."""
        try:
            self.reader, self.writer = await asyncio.wait_for(
                asyncio.open_connection(self.host, self.port), timeout
            )
            self._running = True
            asyncio.create_task(self._read_loop())
            logger.info(f"Connected to {self.host}:{self.port}")
            return True
        except asyncio.TimeoutError:
            logger.error(f"Connection timeout to {self.host}:{self.port}")
            return False
        except Exception as e:
            logger.error(f"Connection failed: {e}")
            return False

    async def disconnect(self):
        """Close the TCP connection."""
        self._running = False
        if self.writer:
            self.writer.close()
            try:
                await self.writer.wait_closed()
            except:
                pass

    async def send_data(self, data: bytes):
        """Send raw bytes over the TCP connection."""
        if self.writer:
            self.writer.write(data)
            await self.writer.drain()

    async def send_packet(self, payload: bytes):
        """Frame and send a VESC packet over TCP."""
        length = len(payload)
        frame = bytearray()
        if length <= 255:
            frame.append(0x02)
            frame.append(length)
        else:
            frame.append(0x03)
            frame.append((length >> 8) & 0xFF)
            frame.append(length & 0xFF)
        frame.extend(payload)
        crc = crc16(payload)
        frame.append((crc >> 8) & 0xFF)
        frame.append(crc & 0xFF)
        frame.append(0x03)
        await self.send_data(bytes(frame))

    def set_callback(self, callback: Callable[[bytes], Awaitable[None]]):
        """Set the callback for received packets."""
        self.callback = callback

    async def _read_loop(self):
        """Background task: read bytes and decode VESC packets."""
        while self._running:
            try:
                data = await self.reader.read(1024)
                if not data:
                    logger.warning("TCP connection closed by peer")
                    self._running = False
                    break
                self._rx_buffer.extend(data)
                await self._process_buffer()
            except asyncio.CancelledError:
                break
            except Exception as e:
                logger.error(f"Read error: {e}")
                break

    async def _process_buffer(self):
        """Decode VESC packets from the receive buffer."""
        while len(self._rx_buffer) > 0:
            if self._rx_buffer[0] not in (0x02, 0x03):
                self._rx_buffer.pop(0)
                continue
            if self._rx_buffer[0] == 0x02:
                if len(self._rx_buffer) < 2: return
                pl = self._rx_buffer[1]; hdr = 2
            else:
                if len(self._rx_buffer) < 3: return
                pl = (self._rx_buffer[1] << 8) | self._rx_buffer[2]; hdr = 3
            total = hdr + pl + 3
            if len(self._rx_buffer) < total: return
            if self._rx_buffer[hdr + pl + 2] != 0x03:
                self._rx_buffer.pop(0); continue
            payload = bytes(self._rx_buffer[hdr:hdr + pl])
            crc_rx = (self._rx_buffer[hdr + pl] << 8) | self._rx_buffer[hdr + pl + 1]
            del self._rx_buffer[:total]
            if crc_rx == crc16(payload) and self.callback:
                await self.callback(payload)

    @property
    def is_connected(self) -> bool:
        return self.writer is not None and not self.writer.is_closing()
```

### 4.7 TCP/UDP Comparison

| Aspect | TCP | UDP |
|--------|-----|-----|
| **Reliability** | Guaranteed delivery, ordering | Best-effort, no ordering |
| **Connection** | Connection-oriented (3-way handshake) | Connectionless |
| **Overhead** | Higher (ACKs, retransmission, sequence numbers) | Lower (minimal header) |
| **Latency** | Higher (ACK wait) | Lower (fire-and-forget) |
| **Flow control** | Yes (sliding window) | No |
| **Use case** | VESC Tool desktop connectivity | Real-time telemetry broadcast |
| **Firewall** | May be blocked | Easier to traverse |
| **Qt class** | QTcpSocket | QUdpSocket |
| **Recommended** | Primary VESC Tool connection | Secondary telemetry monitoring |

---

## 5. CAN Bus Communication

### 5.1 Overview

CAN bus is a critical transport in VESC systems, enabling multi-motor communication over a robust differential bus. VESC uses **CAN 2.0B** with **29-bit extended identifiers**. The CAN transport supports up to 255 VESCs on a single bus (IDs 0-254, with 255 as broadcast).

### 5.2 Electrical Specifications

| Parameter | Value | Notes |
|-----------|-------|-------|
| Standard | CAN 2.0B | Extended 29-bit ID |
| Baud rates | 10k, 20k, 50k, 75k, 100k, 125k, 250k, 500k, 1M | Default: 500kbps |
| Bus termination | 120 Ohm | Required at both ends of bus |
| Transceiver | SN65HVD230, TJA1050, or similar | 3.3V or 5V compatible |
| Connector | 4-pin JST or screw terminal | CAN_H, CAN_L, GND, (optional VCC) |
| Max nodes | 255 | IDs 0-254 unicast, 255 broadcast |
| Max bus length | 40m at 1Mbps, 500m at 125kbps | Depends on baud rate and cable quality |

### 5.3 CAN Frame Format (VESC Mode)

VESC CAN communication uses 29-bit extended CAN IDs. The ID encoding is:

```
  29-bit CAN Extended ID Format

  Bit 28 ... Bit 16 | Bit 15 ... Bit 8 | Bit 7 ... Bit 0
  -------------------------------------------------------
     Unused        |  CAN_PACKET_ID   |  VESC ID (target)
                   |  (CMD)           |

  CAN_PACKET_ID = eid >> 8   (command identifier)
  VESC_ID       = eid & 0xFF (target device, 255 = broadcast)
```

**Encoding formula:**
```c
uint32_t can_id = (uint32_t)controller_id | ((uint32_t)command << 8);
```

### 5.4 CAN Packet ID Enumeration

The `CAN_PACKET_ID` enum defines all CAN commands (from `datatypes.h`):

| ID | Name | Purpose | Data Format |
|----|------|---------|-------------|
| 0 | `CAN_PACKET_SET_DUTY` | Set duty cycle | int32 @ 1e5 |
| 1 | `CAN_PACKET_SET_CURRENT` | Set motor current | int32 @ 1e3 (+ optional int16 off_delay @ 1e3) |
| 2 | `CAN_PACKET_SET_CURRENT_BRAKE` | Set brake current | int32 @ 1e3 |
| 3 | `CAN_PACKET_SET_RPM` | Set target RPM | int32 @ 1e0 |
| 4 | `CAN_PACKET_SET_POS` | Set target position | int32 @ 1e6 |
| 5 | `CAN_PACKET_FILL_RX_BUFFER` | Multi-frame data (short offset) | offset(1) + data(1-7) |
| 6 | `CAN_PACKET_FILL_RX_BUFFER_LONG` | Multi-frame data (long offset) | offset(2) + data(1-6) |
| 7 | `CAN_PACKET_PROCESS_RX_BUFFER` | Process reassembled buffer | id(1)+send(1)+len(2)+crc(2) |
| 8 | `CAN_PACKET_PROCESS_SHORT_BUFFER` | Process short buffer (<=6 bytes) | id(1)+send(1)+payload(1-6) |
| **9** | **`CAN_PACKET_STATUS`** | **Status msg 1: ERPM, Current, Duty** | int32 rpm, int16 current@10, int16 duty@1000 |
| 10 | `CAN_PACKET_SET_CURRENT_REL` | Set relative current | float32 @ 1e5 |
| 11 | `CAN_PACKET_SET_CURRENT_BRAKE_REL` | Set relative brake current | float32 @ 1e5 |
| 12 | `CAN_PACKET_SET_CURRENT_HANDBRAKE` | Set handbrake | int32 @ 1e3 |
| 13 | `CAN_PACKET_SET_CURRENT_HANDBRAKE_REL` | Set relative handbrake | float32 @ 1e5 |
| **14** | **`CAN_PACKET_STATUS_2`** | **Status msg 2: Ah, Ah Charged** | int32 ah@10000, int32 ah_c@10000 |
| **15** | **`CAN_PACKET_STATUS_3`** | **Status msg 3: Wh, Wh Charged** | int32 wh@10000, int32 wh_c@10000 |
| **16** | **`CAN_PACKET_STATUS_4`** | **Status msg 4: Temps, Current In, Pos** | int16 tfet@10, int16 tmot@10, int16 iin@10, int16 pos@50 |
| 17 | `CAN_PACKET_PING` | Ping a device | src_id(1) |
| 18 | `CAN_PACKET_PONG` | Pong response | src_id(1) + hw_type(1) |
| 19 | `CAN_PACKET_DETECT_APPLY_ALL_FOC` | Run FOC detection | src_id(1)+activate(1)+max_power_loss(4) |
| 20 | `CAN_PACKET_DETECT_APPLY_ALL_FOC_RES` | FOC detection result | status(1) |
| 21-26 | `CAN_PACKET_CONF_*` | Configuration commands | Various |
| **27** | **`CAN_PACKET_STATUS_5`** | **Status msg 5: V_in, Tacho** | int16 vin@10, int32 tacho |
| 28-30 | Miscellaneous | Poll sensor, battery cut, shutdown | Various |
| 31 | `CAN_PACKET_SHUTDOWN` | Power off device | 0 bytes |
| 32-37 | `CAN_PACKET_IO_BOARD_*` | IO board ADC and digital I/O | Various |
| 38-54 | `CAN_PACKET_BMS_*` | BMS data | Various |
| 55-56 | Position commands | PID pos offset, rotor pos poll | Various |
| 57 | `CAN_PACKET_NOTIFY_BOOT` | Boot notification | src_id(1) |
| **58** | **`CAN_PACKET_STATUS_6`** | **Status msg 6: ADC1-3, PPM** | float16 adc1@1000, adc2, adc3, ppm |
| 59-62 | `CAN_PACKET_GNSS_*` | GNSS data | Various |
| 63 | `CAN_PACKET_UPDATE_BAUD` | Update CAN baud rate | int16 kbps, int16 delay_ms |
| 64-68 | `CAN_PACKET_BMS_STATUS_*` | Extended BMS status | Various |

### 5.5 Single-Frame CAN Commands

Simple control commands fit within a single 8-byte CAN data field. These use a consistent encoding pattern:

```c
// Pattern for all single-frame control commands:
void comm_can_set_duty(uint8_t controller_id, float duty) {
    int32_t send_index = 0;
    uint8_t buffer[4];
    buffer_append_int32(buffer, (int32_t)(duty * 100000.0), &send_index);
    comm_can_transmit_eid_replace(
        controller_id | ((uint32_t)CAN_PACKET_SET_DUTY << 8),
        buffer, send_index, true, 0);
}

void comm_can_set_current(uint8_t controller_id, float current) {
    int32_t send_index = 0;
    uint8_t buffer[4];
    buffer_append_int32(buffer, (int32_t)(current * 1000.0), &send_index);
    comm_can_transmit_eid_replace(
        controller_id | ((uint32_t)CAN_PACKET_SET_CURRENT << 8),
        buffer, send_index, true, 0);
}

void comm_can_set_rpm(uint8_t controller_id, float rpm) {
    int32_t send_index = 0;
    uint8_t buffer[4];
    buffer_append_int32(buffer, (int32_t)rpm, &send_index);
    comm_can_transmit_eid_replace(
        controller_id | ((uint32_t)CAN_PACKET_SET_RPM << 8),
        buffer, send_index, true, 0);
}

void comm_can_set_pos(uint8_t controller_id, float pos) {
    int32_t send_index = 0;
    uint8_t buffer[4];
    buffer_append_int32(buffer, (int32_t)(pos * 1000000.0), &send_index);
    comm_can_transmit_eid_replace(
        controller_id | ((uint32_t)CAN_PACKET_SET_POS << 8),
        buffer, send_index, true, 0);
}
```

**Scaling Summary:**

| Command | Field | Scaling | Raw Type | Example |
|---------|-------|---------|----------|---------|
| SET_DUTY | Duty | 100000 | int32 | 0.75 -> 75000 |
| SET_CURRENT | Current | 1000 | int32 | 15.5A -> 15500 |
| SET_CURRENT_BRAKE | Brake current | 1000 | int32 | 5.0A -> 5000 |
| SET_RPM | RPM | 1 | int32 | 12000 -> 12000 |
| SET_POS | Position (deg) | 1000000 | int32 | 180.5 -> 180500000 |
| SET_CURRENT_REL | Relative current | 100000 | float32 | 0.5 -> 50000 |
| SET_CURRENT_HANDBRAKE | Handbrake | 1000 | int32 | 2.0 -> 2000 |

### 5.6 CAN Status Messages

VESC firmware automatically broadcasts status messages at a configurable rate (typically 10-50 Hz). These are received by all devices on the CAN bus and stored in ring buffers for querying by higher-level code.

**Status Message Structures (from `datatypes.h`):**

```c
// CAN_PACKET_STATUS (ID=9): ERPM, Current, Duty
typedef struct {
    int id;               // VESC ID that sent this
    systime_t rx_time;    // Reception timestamp
    float rpm;            // ERPM (int32, scale 1)
    float current;        // Motor current in A (int16, scale 10)
    float duty;           // Duty cycle (int16, scale 1000)
} can_status_msg;

// CAN_PACKET_STATUS_2 (ID=14): Amp Hours
typedef struct {
    int id;
    systime_t rx_time;
    float amp_hours;           // Ah used (int32, scale 10000)
    float amp_hours_charged;   // Ah charged (int32, scale 10000)
} can_status_msg_2;

// CAN_PACKET_STATUS_3 (ID=15): Watt Hours
typedef struct {
    int id;
    systime_t rx_time;
    float watt_hours;
    float watt_hours_charged;
} can_status_msg_3;

// CAN_PACKET_STATUS_4 (ID=16): Temperatures, Input Current, PID Position
typedef struct {
    int id;
    systime_t rx_time;
    float temp_fet;       // MOSFET temp in degC (int16, scale 10)
    float temp_motor;     // Motor temp in degC (int16, scale 10)
    float current_in;     // Input current in A (int16, scale 10)
    float pid_pos_now;    // Current PID position in deg (int16, scale 50)
} can_status_msg_4;

// CAN_PACKET_STATUS_5 (ID=27): Input Voltage, Tachometer
typedef struct {
    int id;
    systime_t rx_time;
    float v_in;               // Input voltage in V (int16, scale 10)
    int32_t tacho_value;      // Electrical revolutions (int32)
} can_status_msg_5;

// CAN_PACKET_STATUS_6 (ID=58): ADC values, PPM
typedef struct {
    int id;
    systime_t rx_time;
    float adc_1;           // ADC channel 1 in V (float16, scale 1000)
    float adc_2;           // ADC channel 2 in V (float16, scale 1000)
    float adc_3;           // ADC channel 3 in V (float16, scale 1000)
    float ppm;              // PPM input in percent (float16, scale 1000)
} can_status_msg_6;
```

**Status Message CAN Frame Encoding:**

```
Status 1 (CAN_PACKET_STATUS = 9):
  Byte 0-3: ERPM (int32, big-endian)
  Byte 4-5: Current (int16, big-endian, scale 10)
  Byte 6-7: Duty (int16, big-endian, scale 1000)

Status 2 (CAN_PACKET_STATUS_2 = 14):
  Byte 0-3: Amp Hours (int32, big-endian, scale 10000)
  Byte 4-7: Amp Hours Charged (int32, big-endian, scale 10000)

Status 4 (CAN_PACKET_STATUS_4 = 16):
  Byte 0-1: Temp FET (int16, big-endian, scale 10)
  Byte 2-3: Temp Motor (int16, big-endian, scale 10)
  Byte 4-5: Current In (int16, big-endian, scale 10)
  Byte 6-7: PID Position (int16, big-endian, scale 50)
```

### 5.7 CAN Buffer Fill Protocol (Multi-Frame Messages)

Since CAN frames are limited to 8 data bytes, VESC uses a multi-frame protocol for commands larger than 6 bytes (like configuration data or firmware updates). The protocol is implemented in `comm_can_send_buffer()`:

```c
void comm_can_send_buffer(uint8_t controller_id, uint8_t *data,
                          unsigned int len, uint8_t send) {
    uint8_t send_buffer[8];

    if (len <= 6) {
        // SHORT PATH: Send directly as PROCESS_SHORT_BUFFER
        uint32_t ind = 0;
        send_buffer[ind++] = app_get_configuration()->controller_id;
        send_buffer[ind++] = send;
        memcpy(send_buffer + ind, data, len);
        ind += len;
        comm_can_transmit_eid_replace(controller_id |
            ((uint32_t)CAN_PACKET_PROCESS_SHORT_BUFFER << 8),
            send_buffer, ind, true, 0);
    } else {
        // LONG PATH: Fragment into FILL_RX_BUFFER frames
        unsigned int end_a = 0;

        // Stage 1: Fill with 7-byte fragments, 8-bit offset
        for (unsigned int i = 0; i < len; i += 7) {
            if (i > 255) break;
            end_a = i + 7;
            uint8_t send_len = 7;
            send_buffer[0] = i;  // offset
            if ((i + 7) <= len) {
                memcpy(send_buffer + 1, data + i, send_len);
            } else {
                send_len = len - i;
                memcpy(send_buffer + 1, data + i, send_len);
            }
            comm_can_transmit_eid_replace(controller_id |
                ((uint32_t)CAN_PACKET_FILL_RX_BUFFER << 8),
                send_buffer, send_len + 1, true, 0);
        }

        // Stage 2: Fill with 6-byte fragments, 16-bit offset (for >256 bytes)
        for (unsigned int i = end_a; i < len; i += 6) {
            uint8_t send_len = 6;
            send_buffer[0] = i >> 8;         // offset high
            send_buffer[1] = i & 0xFF;      // offset low
            if ((i + 6) <= len) {
                memcpy(send_buffer + 2, data + i, send_len);
            } else {
                send_len = len - i;
                memcpy(send_buffer + 2, data + i, send_len);
            }
            comm_can_transmit_eid_replace(controller_id |
                ((uint32_t)CAN_PACKET_FILL_RX_BUFFER_LONG << 8),
                send_buffer, send_len + 2, true, 0);
        }

        // Stage 3: Send PROCESS_RX_BUFFER with CRC to trigger processing
        uint32_t ind = 0;
        send_buffer[ind++] = app_get_configuration()->controller_id;
        send_buffer[ind++] = send;
        send_buffer[ind++] = len >> 8;
        send_buffer[ind++] = len & 0xFF;
        unsigned short crc = crc16(data, len);
        send_buffer[ind++] = (uint8_t)(crc >> 8);
        send_buffer[ind++] = (uint8_t)(crc & 0xFF);
        comm_can_transmit_eid_replace(controller_id |
            ((uint32_t)CAN_PACKET_PROCESS_RX_BUFFER << 8),
            send_buffer, ind++, true, 0);
    }
}
```

**Multi-Frame Protocol Flow:**

```
Sender (Master)                      Receiver (Target)
     |                                    |
     |--- CAN_PACKET_FILL_RX_BUFFER ------>|  [offset=0, data[0..6]]
     |--- CAN_PACKET_FILL_RX_BUFFER ------>|  [offset=7, data[7..13]]
     |--- CAN_PACKET_FILL_RX_BUFFER ------>|  [offset=14, data[14..20]]
     |        ...                          |
     |--- CAN_PACKET_FILL_RX_BUFFER_LONG -->|  [offset=259, data[259..264]]
     |        ...                          |
     |--- CAN_PACKET_PROCESS_RX_BUFFER ---->|  [src, send, len, crc]
     |                                    |
     |                     Receiver reassembles buffer,
     |                     validates CRC, processes command
     |                                    |
     |<-- CAN response frames (if needed) -|
```

The `send` parameter in the PROCESS_RX_BUFFER frame controls behavior:

| send value | Behavior |
|------------|----------|
| 0 | Process packet and send reply back via CAN send_func |
| 1 | Forward to commands_send_packet (relay to next transport) |
| 2 | Process locally, no reply sent |
| 3 | Same as 0, but response stays local (not forwarded on last interface) |

### 5.8 CAN Ping/Pong Protocol

The ping/pong mechanism detects devices on the CAN bus:

```c
bool comm_can_ping(uint8_t controller_id, HW_TYPE *hw_type) {
    if (app_get_configuration()->can_mode != CAN_MODE_VESC) {
        return false;
    }

    ping_tp = chThdGetSelfX();
    chEvtGetAndClearEvents(ALL_EVENTS);
    ping_hw_last_id = controller_id;

    uint8_t buffer[1];
    buffer[0] = app_get_configuration()->controller_id;
    comm_can_transmit_eid_replace(
        controller_id | ((uint32_t)CAN_PACKET_PING << 8),
        buffer, 1, true, 0);

    // Wait for pong event with 10ms timeout
    int ret = chEvtWaitAnyTimeout(1 << 29, MS2ST(10));
    ping_tp = 0;

    if (ret != 0 && hw_type) {
        *hw_type = ping_hw_last;
    }
    return ret != 0;
}
```

Ping frame: EID = `(CAN_PACKET_PING << 8) | target_id`, data = `[source_id]`
Pong frame: EID = `(CAN_PACKET_PONG << 8) | source_id`, data = `[target_id, hw_type]`

### 5.9 CAN Thread Model

The firmware dedicates multiple ChibiOS threads to CAN communication:

```
  cancom_read_thread (NORMALPRIO + 1)
    |
    |  Reads CAN RX FIFO, stores frames in rx_state circular buffer
    |  Signals process thread via chEvtSignal
    v
  cancom_process_thread (NORMALPRIO)
    |
    |  Waits for events from read thread
    |  Dispatches frames:
    |    - VESC mode -> decode_msg()
    |    - UAVCAN mode -> canard_driver
    |    - COMM_BRIDGE mode -> commands_process_packet()
    v
  cancom_status_thread (NORMALPRIO)
    |
    |  Sends CAN_PACKET_STATUS and CAN_PACKET_STATUS_2
    |  at configurable rate (typically 10-50 Hz)
    v
  cancom_status_thread_2 (NORMALPRIO)
    |
    |  Sends CAN_PACKET_STATUS_3 and CAN_PACKET_STATUS_4
    |  at configurable rate
    v
  cancom_status_internal_thread (dual-motor only)
      |
      |  Sends status messages for the second motor
```

### 5.10 CAN Bus Decode Message Handler

The `decode_msg()` function is the central dispatcher for all received CAN frames in VESC mode:

```c
static void decode_msg(uint32_t eid, uint8_t *data8, int len, bool is_replaced) {
    int32_t ind = 0;
    uint8_t id = eid & 0xFF;             // Target ID
    CAN_PACKET_ID cmd = eid >> 8;        // Command
    int id1 = app_get_configuration()->controller_id;

    // Check if this frame is addressed to us or broadcast
    if (id == 255 || id == id1 || id == id2) {
        switch (cmd) {
        case CAN_PACKET_SET_DUTY:
            mc_interface_set_duty(buffer_get_float32(data8, 1e5, &ind));
            timeout_reset();
            break;

        case CAN_PACKET_SET_CURRENT:
            if (len >= 6) {
                mc_interface_set_current_off_delay(
                    buffer_get_float16(data8, 1e3, &ind));
            }
            mc_interface_set_current(
                buffer_get_float32(data8, 1e3, &ind));
            timeout_reset();
            break;

        case CAN_PACKET_FILL_RX_BUFFER: {
            int buf_ind = -1;
            int offset = data8[0];
            data8++; len--;
            // Find matching buffer offset
            for (int i = 0; i < RX_BUFFER_NUM; i++) {
                if (rx_buffer_offset[i] == offset) {
                    buf_ind = i; break;
                }
            }
            if (buf_ind < 0) {
                if (offset == 0) buf_ind = 0;
                else break;
            }
            memcpy(rx_buffer[buf_ind] + offset, data8, len);
            rx_buffer_offset[buf_ind] = offset + len;
        } break;

        case CAN_PACKET_PROCESS_RX_BUFFER: {
            // Reassemble, CRC check, and process
            ind = 0;
            unsigned int last_id = data8[ind++];
            uint8_t commands_send = data8[ind++];
            int rxbuf_len = (int)data8[ind++] << 8 | data8[ind++];

            // Find matching buffer
            // Verify CRC16
            // Call commands_process_packet()
        } break;

        case CAN_PACKET_PING:
            // Respond with PONG
            break;

        // ... handlers for SET_RPM, SET_POS, etc.
        }
    }
}
```

### 5.11 CAN Baud Rate Configuration

```c
typedef enum {
    CAN_BAUD_125K = 0,
    CAN_BAUD_250K,
    CAN_BAUD_500K,
    CAN_BAUD_1M,
    CAN_BAUD_10K,
    CAN_BAUD_20K,
    CAN_BAUD_50K,
    CAN_BAUD_75K,
    CAN_BAUD_100K,
    CAN_BAUD_INVALID = 255,
} CAN_BAUD;

void comm_can_set_baud(CAN_BAUD baud, int delay_msec) {
    // Stop CAN peripheral
    // Configure timing registers:
    switch (baud) {
    case CAN_BAUD_125K: set_timing(15, 14, 4); break;
    case CAN_BAUD_250K: set_timing(7, 14, 4); break;
    case CAN_BAUD_500K: set_timing(5, 9, 2); break;
    case CAN_BAUD_1M:   set_timing(2, 9, 2); break;
    case CAN_BAUD_10K:  set_timing(299, 10, 1); break;
    case CAN_BAUD_20K:  set_timing(149, 10, 1); break;
    case CAN_BAUD_50K:  set_timing(59, 10, 1); break;
    case CAN_BAUD_75K:  set_timing(39, 10, 1); break;
    case CAN_BAUD_100K: set_timing(29, 10, 1); break;
    }
    // Restart CAN peripheral
}

static void set_timing(int brp, int ts1, int ts2) {
    // STM32 CAN timing register configuration
    CAN_BTR_SJW(3) | CAN_BTR_TS2(ts2) |
    CAN_BTR_TS1(ts1) | CAN_BTR_BRP(brp)
}
```

The default CAN configuration for STM32F4 VESC:

```c
static CANConfig cancfg = {
    CAN_MCR_ABOM | CAN_MCR_AWUM | CAN_MCR_TXFP,
    CAN_BTR_SJW(3) | CAN_BTR_TS2(2) |
    CAN_BTR_TS1(9) | CAN_BTR_BRP(5)
};
```

This configuration yields 500 kbit/s on a 42 MHz APB1 clock (STM32F405).

### 5.12 SocketCAN Usage (Linux Host)

On Linux hosts, VESC Tool can communicate with CAN-connected VESCs via SocketCAN using a USB-to-CAN adapter (CANable, USBtin, etc.):

```bash
# Bring up CAN interface
sudo ip link set can0 up type can bitrate 500000

# Or with specific bit timing
sudo ip link set can0 up type can tq 125 prop-seg 6 phase-seg1 7 phase-seg2 2 sjw 1

# Check interface status
ip -details link show can0

# Monitor CAN traffic
candump can0

# Send a CAN frame (e.g., set duty 0.5 on ID=1)
cansend can0 101#00030D40
  # 101 = (1 | 0<<8) -> ID=1, CMD=SET_DUTY=0
  # 00030D40 = 200000 = 0.5 * 100000

# Receive filtered traffic (only status messages)
candump can0,109:1FFFFFFF,10E:1FFFFFFF,10F:1FFFFFFF,110:1FFFFFFF
  # 109 = CAN_PACKET_STATUS=9 on any ID
  # 10E = CAN_PACKET_STATUS_2=14
  # 10F = CAN_PACKET_STATUS_3=15
  # 110 = CAN_PACKET_STATUS_4=16

# Python with python-can
python3 -c "
import can
bus = can.interface.Bus(channel='can0', bustype='socketcan', bitrate=500000)
msg = bus.recv()
print(f'ID={hex(msg.arbitration_id)} Data={msg.data.hex()}')"
```

**Python CAN Frame Parsing Example:**

```python
import can
import struct

CAN_PACKET_STATUS = 9
CAN_PACKET_STATUS_2 = 14
CAN_PACKET_STATUS_4 = 16

def parse_can_frame(msg):
    """Parse a VESC CAN status message."""
    can_id = msg.arbitration_id
    cmd = (can_id >> 8) & 0x1FFFF  # 17-bit command
    device_id = can_id & 0xFF
    data = msg.data

    if cmd == CAN_PACKET_STATUS:
        # Status 1: ERPM, Current, Duty
        rpm = struct.unpack('>i', data[0:4])[0]
        current = struct.unpack('>h', data[4:6])[0] / 10.0
        duty = struct.unpack('>h', data[6:8])[0] / 1000.0
        return {'id': device_id, 'rpm': rpm, 'current': current, 'duty': duty}

    elif cmd == CAN_PACKET_STATUS_4:
        # Status 4: Temp FET, Temp Motor, Current In, PID Pos
        temp_fet = struct.unpack('>h', data[0:2])[0] / 10.0
        temp_motor = struct.unpack('>h', data[2:4])[0] / 10.0
        current_in = struct.unpack('>h', data[4:6])[0] / 10.0
        pid_pos = struct.unpack('>h', data[6:8])[0] / 50.0
        return {'id': device_id, 'temp_fet': temp_fet,
                'temp_motor': temp_motor, 'current_in': current_in,
                'pid_pos': pid_pos}

    return None


# Real-time CAN monitoring
bus = can.interface.Bus('can0', bustype='socketcan')
while True:
    msg = bus.recv()
    parsed = parse_can_frame(msg)
    if parsed:
        print(f"VESC {parsed['id']}: {parsed}")
```

### 5.13 CAN vs CANopen Comparison

| Aspect | VESC CAN (proprietary) | CANopen (CiA 402) |
|--------|----------------------|-------------------|
| **ID format** | 29-bit extended | 11-bit standard (preferred) |
| **Addressing** | Custom: (CMD<<8)|ID | Predefined COB-ID allocation |
| **Control** | Direct register writes | Object dictionary via SDO/PDO |
| **Status** | Periodic broadcast messages | PDO mapping, SYNC-driven |
| **Multi-motor** | Up to 255 nodes | Up to 127 nodes |
| **Configuration** | COMM_FORWARD_CAN with VESC packets | SDO upload/download |
| **Firmware update** | Yes (multi-frame buffer protocol) | Not standardized |
| **Maturity** | Mature, VESC-specific | Industry standard, broad support |
| **Complexity** | Lower (simple command set) | Higher (full profile stack) |
| **Interoperability** | VESC ecosystem only | Multi-vendor industrial |

---

## 6. COMM_FORWARD_CAN Deep Dive

### 6.1 Overview

`COMM_FORWARD_CAN` (command ID 34) is one of the most important mechanisms in the VESC protocol. It allows a host computer connected to one VESC (via USB or BLE) to communicate with any other VESC on the same CAN bus, effectively using the connected VESC as a CAN-to-serial gateway.

```
                      COMM_FORWARD_CAN Architecture
                      =============================

  +-----------+   USB/BLE    +------------+    CAN Bus    +-------------+
  | VESC Tool | <==========> | VESC Master| <===========> | VESC Target |
  | (Host)    |              | (Gateway)  |              | (ID=2..254) |
  +-----------+              +------------+              +-------------+
       |                           |                          |
       | 1. sendPacket(            |                          |
       |    COMM_FORWARD_CAN,        |                          |
       |    target_id, payload)    |                          |
       |==========================>|                          |
       |                           | 2. comm_can_send_buffer( |
       |                           |    target_id, payload,   |
       |                           |    CAN_PACKET_FILL_RX...) |
       |                           |=========================>|
       |                           |                          |
       |                           |  3. Target processes cmd |
       |                           |                          |
       |                           |  4. send_packet_wrapper(  |
       |                           |    CAN_PACKET_PROCESS...) |
       |                           |<=========================|
       |                           |                          |
       | 5. dataReceived(response)  |                          |
       |<==========================|                          |
```

### 6.2 Firmware Implementation

The core COMM_FORWARD_CAN handler lives in `commands.c`:

```c
// In commands_process_packet() switch statement:
case COMM_FORWARD_CAN: {
    // Save the original reply function (USB/BLE send)
    // This ensures responses come back through the same transport
    send_func_can_fwd = reply_func;

    // data[0] = target CAN device ID
    // data[1..len-1] = the VESC command to forward
    // 'send' parameter 0 -> reply processed, sent back via CAN
    comm_can_send_buffer(data[0], data + 1, len - 1, 0);
} break;
```

### 6.3 Complete Forwarding Flow (Step by Step)

**Step 1: VESC Tool sends COMM_FORWARD_CAN packet**

```cpp
// VESC Tool side: Send a command to a specific CAN ID
void VescInterface::sendCanCommand(int canId, const QByteArray &commandPayload) {
    QByteArray forwardPacket;
    forwardPacket.append((char)COMM_FORWARD_CAN);  // 34
    forwardPacket.append((char)canId);             // Target CAN ID
    forwardPacket.append(commandPayload);          // The inner command

    // Send through the current transport (USB, BLE, etc.)
    mPacket->sendPacket(forwardPacket);
}

// Example: Get values from CAN ID 5
QByteArray getValuesCmd;
getValuesCmd.append((char)COMM_GET_VALUES);  // 4
sendCanCommand(5, getValuesCmd);
```

**Step 2: Master VESC receives the COMM_FORWARD_CAN packet**

The master VESC's USB transport receives the bytes, `Packet` decodes the frame, `Commands` processes it, hits the `COMM_FORWARD_CAN` case, and calls `comm_can_send_buffer(data[0], data+1, len-1, 0)`. The target CAN ID is extracted, and the inner command payload is sent over CAN using the multi-frame buffer protocol.

**Step 3: Target VESC processes the command**

The target VESC's CAN transport receives the `CAN_PACKET_FILL_RX_BUFFER` frames, reassembles them in `rx_buffer[]`, validates the CRC from `CAN_PACKET_PROCESS_RX_BUFFER`, and calls `commands_process_packet(rx_buffer, rxbuf_len, send_packet_wrapper)`.

The `send_packet_wrapper` callback sends the response back over CAN:

```c
static void send_packet_wrapper(unsigned char *data, unsigned int len) {
    // Send response back to the master that forwarded the command
    comm_can_send_buffer(rx_buffer_last_id, data, len, 1);
}
```

Note `send=1` in the response -- this tells the receiver to forward the response via `commands_send_packet_can_last()` (which uses `send_func_can_fwd` -- the USB reply function), rather than processing it locally.

**Step 4: Master VESC receives CAN response and forwards over USB**

The master VESC receives the `CAN_PACKET_PROCESS_RX_BUFFER` from the target, reassembles it, and calls `commands_process_packet(response, send_func_can_fwd)`. Since `send_func_can_fwd` was saved as the USB/BLE reply function, the response bytes go back to VESC Tool over the original transport.

### 6.4 Scanning CAN Devices

VESC Tool can scan for all devices on the CAN bus using the `COMM_PING_CAN` command:

```cpp
// VESC Tool: Scan CAN bus for devices
QList<int> VescInterface::scanCanDevices() {
    QList<int> found;

    for (int id = 0; id <= 254; id++) {
        QByteArray pingCmd;
        pingCmd.append((char)COMM_PING_CAN);  // 62
        pingCmd.append((char)id);

        // Send ping and wait for response
        mCommands->sendPingCan(id);

        // ... process response ...
        if (responseReceived) {
            found.append(id);
        }
    }

    return found;
}
```

The firmware processes `COMM_PING_CAN` by calling `comm_can_ping()`:

```c
case COMM_PING_CAN: {
    uint8_t can_id = data[ind++];
    HW_TYPE hw_type;
    bool respond = comm_can_ping(can_id, &hw_type);
    if (respond) {
        VByteArray vb;
        vb.vbAppendInt8(COMM_PING_CAN);
        vb.vbAppendInt8(can_id);
        vb.vbAppendInt8(hw_type);
        // Send response back
        reply_func(vb.data(), vb.size());
    }
} break;
```

For the CAN-side ping, the master sends a `CAN_PACKET_PING` over CAN and waits 10ms for a `CAN_PACKET_PONG`. Since this blocks the firmware thread, scanning all 255 IDs takes approximately 2.5 seconds.

### 6.5 All-Over-CAN Firmware Updates

VESC supports firmware updates over CAN to any device on the bus. The commands are:

| Command ID | Name | Purpose |
|------------|------|---------|
| 59 | `COMM_JUMP_TO_BOOTLOADER_ALL_CAN` | Jump all CAN devices to bootloader |
| 60 | `COMM_ERASE_NEW_APP_ALL_CAN` | Erase flash on all CAN devices |
| 61 | `COMM_WRITE_NEW_APP_DATA_ALL_CAN` | Write firmware data to CAN devices |
| 74 | `COMM_ERASE_BOOTLOADER_ALL_CAN` | Erase bootloader on CAN devices |
| 82 | `COMM_WRITE_NEW_APP_DATA_ALL_CAN_LZO` | Write LZO-compressed firmware over CAN |
| 106-109 | `COMM_*_ALL_CAN_HW` | Hardware-specific CAN bulk commands |

**CAN Firmware Update Flow:**

```
  VESC Tool          Master VESC          Target VESC (CAN)
     |                    |                      |
     |-- COMM_FORWARD_CAN |                      |
     |   JUMP_TO_BOOTLDR  |---- CAN_PACKET ----> |
     |   CAN_ID=5         |   JUMP_TO_BOOTLOADER |
     |                    |                      |
     |                    |   (target now in
     |                    |    bootloader mode)
     |                    |                      |
     |-- COMM_FORWARD_CAN |                      |
     |   ERASE_NEW_APP    |---- CAN_PACKET ----> |  (erase flash)
     |   CAN_ID=5         |   ERASE_NEW_APP      |
     |                    |                      |
     |-- COMM_FORWARD_CAN |                      |
     |   WRITE_NEW_APP    |---- CAN FILL_RX ---> |  (write data
     |   DATA (LZO)       |    BUFFER frames      |   in chunks)
     |   CAN_ID=5         |    ...                |
     |                    |                      |
     |-- COMM_FORWARD_CAN |                      |
     |   REBOOT           |---- CAN_PACKET ----> |  (reboot into
     |   CAN_ID=5         |   REBOOT             |   new firmware)
     |                    |                      |
```

The broadcast variants (commands suffixed with `_ALL_CAN`) send CAN frames with ID=255 (broadcast), causing all CAN devices to simultaneously enter bootloader mode for efficient multi-device firmware updates.

### 6.6 COMM_CAN_FWD_FRAME (Raw CAN Frame Forwarding)

In addition to COMM_FORWARD_CAN for VESC protocol packets, there is `COMM_CAN_FWD_FRAME` (ID 85) for forwarding raw (non-VESC) CAN frames:

```c
// Firmware handler for COMM_CAN_FWD_FRAME
case COMM_CAN_FWD_FRAME: {
    uint32_t id = buffer_get_uint32(data, &ind);
    bool is_ext = data[ind++];
    if (is_ext) {
        comm_can_transmit_eid(id, data + ind, len - ind);
    } else {
        comm_can_transmit_sid(id, data + ind, len - ind);
    }
} break;

// VESC Tool side: Forward a raw CAN frame
void Commands::fwdCanFrame(const QByteArray &data, uint32_t id, bool isExtended) {
    QByteArray packet;
    packet.append((char)COMM_CAN_FWD_FRAME);  // 85
    // Append 32-bit CAN ID
    packet.append((id >> 24) & 0xFF);
    packet.append((id >> 16) & 0xFF);
    packet.append((id >> 8) & 0xFF);
    packet.append(id & 0xFF);
    packet.append((char)(isExtended ? 1 : 0));
    packet.append(data);
    emit sendPacket(packet);
}
```

This is particularly useful for COMM_BRIDGE CAN mode, where a VESC acts as a general-purpose CAN-to-USB bridge for arbitrary CAN communication.

---

## 7. Connection State Machine

### 7.1 Complete State Diagram

The `VescInterface` class in VESC Tool manages a sophisticated connection state machine that tracks the lifecycle of each transport connection. The state machine covers the full sequence from initial disconnect through connection, firmware discovery, configuration loading, and normal operation.

```
                    VESC CONNECTION STATE MACHINE
                    ===============================

                          +-----------+
                          |   IDLE    |
                          | (initial) |
                          +-----+-----+
                                |
                    connectSerial / connectBle / connectTcp / connectUdp
                                |
                                v
                     +-------------------+
                     |   CONNECTING      |
                     | (transport open)  |
                     +--------+----------+
                              |
                    +---------+---------+
                    |                   |
                    v                   v
           +----------------+  +-------------------+
           |   CONNECTED    |  |  CONNECTION_FAILED|
           | (socket open)  |  | (show error msg)  |
           +-------+--------+  +-------------------+
                   |
                   | send COMM_FW_VERSION
                   | start mPollRtTimer (50 Hz)
                   |
                   v
           +----------------+
           | FW_SCAN        |
           | (wait for      |
           |  fwVersion)    |
           +-------+--------+
                   |
          +--------+--------+
          |                 |
          v                 v
   +------------+   +-------------+
   | READY      |   | FW_VERSION  |
   | (basic ops)|   | FAILED      |
   +-----+------+   +------+------+
         |                 |
         | request mcconf  | retry or disconnect
         | request appconf |
         |                 |
         v                 v
   +------------+   +-------------+
   | CFG_LOAD   |   | DISCONNECTED|
   | (loading   |   +-------------+
   |  config)   |
   +-----+------+
         |
         | mcconfReceived + appconfReceived
         |
         v
   +----------------+
   | FULL_READY     |
   | (all features) |
   +-------+--------+
           |
           | timeout / disconnect / error
           |
           v
   +----------------+
   | DISCONNECTED   |
   | (clean up)     |
   +-------+--------+
           |
           | autoReconnect (optional)
           v
   +----------------+
   | RECONNECTING   |
   | (delay + retry)|
   +-------+--------+
           |
           +---> back to CONNECTING
```

### 7.2 State Machine Implementation

The state machine is implemented in `VescInterface` using an enum and timer-based transitions:

```cpp
// Connection state enum
enum conn_t {
    CONN_SERIAL = 0,
    CONN_TCP,
    CONN_BLE,
    CONN_UDP,
    CONN_NONE
};

// Connection status enum
enum conn_state_t {
    CONN_STATE_DISCONNECTED = 0,
    CONN_STATE_CONNECTING,
    CONN_STATE_CONNECTED,
    CONN_STATE_FW_SCAN,
    CONN_STATE_READY,
    CONN_STATE_CFG_LOAD,
    CONN_STATE_FULL_READY
};

class VescInterface : public QObject {
    Q_OBJECT

private:
    conn_t mConn;                     // Active transport type
    conn_state_t mConnState;           // Connection state
    bool mIsConnected;                 // Quick check flag

    // Timeout management
    QTimer *mTimer;                    // 20ms main timer
    int mTimeoutCnt;                   // Timeout counter
    int mRetryCount;                   // Retry counter
    static const int TIMEOUT_MAX = 100; // 2 seconds (100 * 20ms)
    static const int MAX_RETRIES = 3;   // Max auto-retry

    // Polling timers
    QTimer *mPollRtTimer;              // 50 Hz realtime data
    QTimer *mPollAppTimer;             // 20 Hz app data
    QTimer *mPollImuTimer;             // 50 Hz IMU data
    QTimer *mPollBmsTimer;             // 10 Hz BMS data
}
```

### 7.3 Timer Slot (Main Processing Loop)

```cpp
void VescInterface::timerSlot() {
    if (!mIsConnected) {
        return;
    }

    // 1. Check for communication timeout
    mTimeoutCnt++;
    if (mTimeoutCnt > TIMEOUT_MAX) {
        // No data received for TIMEOUT_MAX ticks
        if (mRetryCount < MAX_RETRIES) {
            // Attempt reconnection
            mRetryCount++;
            mTimeoutCnt = 0;
            resendLastCommand();
            emit statusMessage(
                QString("Timeout, retrying (%1/%2)...")
                    .arg(mRetryCount).arg(MAX_RETRIES),
                2000);
        } else {
            // Max retries exceeded, disconnect
            emit timeoutError();
            disconnect();
        }
        return;
    }

    // 2. Process pending state transitions
    switch (mConnState) {
    case CONN_STATE_CONNECTED:
        // Started connection, waiting for fw version
        if (mFwVersionCnt > 5) {
            // No FW version after 5 ticks (~100ms), request again
            mCommands->getFwVersion();
            mFwVersionCnt = 0;
        }
        mFwVersionCnt++;
        break;

    case CONN_STATE_READY:
        // Connected and FW version known, request config
        if (mMcconfCnt > 10 && mAppconfCnt > 10) {
            if (mMcconfCnt == 11) {
                mCommands->getMcconf();
            }
            if (mAppconfCnt == 11) {
                mCommands->getAppconf();
            }
            mMcconfCnt++;
            mAppconfCnt++;
        }
        break;

    case CONN_STATE_FULL_READY:
        // Normal operation, timers handle polling
        break;

    default:
        break;
    }

    // 3. Process send queue
    processSendQueue();
}
```

### 7.4 Timeout Handling

VESC Tool implements a multi-level timeout strategy:

```
Level 1: Packet-Level Timeout (10ms)
  - Every packet expects a response within a reasonable time
  - If no response, the command may be retried

Level 2: Connection-Level Timeout (2s = 100 ticks at 20ms)
  - mTimeoutCnt increments every 20ms timer tick
  - Reset to 0 on any dataReceived() call
  - If >= TIMEOUT_MAX (100), triggers retry or disconnect

Level 3: Keepalive (COMM_ALIVE)
  - VESC Tool sends COMM_ALIVE periodically (every ~100ms)
  - Firmware resets its timeout on COMM_ALIVE receipt
  - If firmware misses too many ALIVE packets: emergency stop

Level 4: Application-Level Keepalive (5s)
  - If no COMM_ALIVE received for 5 seconds
  - Firmware triggers fault and motor stop
```

**Keepalive implementation (VESC Tool sends COMM_ALIVE):**

```cpp
void VescInterface::startKeepalive() {
    // Send ALIVE command every 100ms to prevent firmware timeout
    connect(mTimer, &QTimer::timeout, this, [this]() {
        if (mIsConnected) {
            QByteArray aliveCmd;
            aliveCmd.append((char)COMM_ALIVE);
            mCommands->sendPacket(aliveCmd);
        }
    });
    mTimer->start(100);  // 100ms interval
}
```

**Firmware-side timeout (from `timeout.c`):**

```c
void timeout_reset(void) {
    timeout_cnt = 0;
}

void timeout_configure(float timeout_msec) {
    timeout_ms = timeout_msec;
}

bool timeout_is_triggered(void) {
    return timeout_cnt > (timeout_ms / 1000.0 * CH_CFG_ST_FREQUENCY);
}

// Called from motor control loop
void timeout_thread(void) {
    while (true) {
        timeout_cnt++;
        if (timeout_is_triggered()) {
            // No communication for too long
            if (mc_interface_get_duty_cycle_now() != 0.0) {
                mc_interface_set_duty(0.0);  // Emergency stop
            }
        }
        chThdSleepMilliseconds(1);
    }
}
```

### 7.5 Auto-Reconnect Logic

```cpp
void VescInterface::enableAutoReconnect(bool enable, int intervalMs) {
    if (enable) {
        if (!mReconnectTimer) {
            mReconnectTimer = new QTimer(this);
            connect(mReconnectTimer, &QTimer::timeout, this, [this]() {
                if (!mIsConnected && !mConnecting) {
                    attemptReconnect();
                }
            });
        }
        mReconnectTimer->start(intervalMs);
    } else {
        if (mReconnectTimer) {
            mReconnectTimer->stop();
        }
    }
}

void VescInterface::attemptReconnect() {
    switch (mConn) {
    case CONN_SERIAL:
        connectSerial(mLastPort, mLastBaudrate);
        break;
    case CONN_BLE:
        connectBle(mLastBleAddress);
        break;
    case CONN_TCP:
        connectTcp(mLastHost, mLastPort);
        break;
    default:
        break;
    }
}
```

### 7.6 State Transition Summary Table

| From | Event | To | Action |
|------|-------|----|--------|
| IDLE | User connects | CONNECTING | Open transport, async connect() |
| CONNECTING | Transport open | CONNECTED | Start timer, emit connected() |
| CONNECTING | Transport error | CONNECTION_FAILED | Show error, clean up |
| CONNECTED | FW version received | READY | Store version, start app config polling |
| CONNECTED | FW version timeout | CONNECTION_FAILED | Retry or disconnect |
| READY | mcconf received | CFG_LOAD | Start appconf polling |
| READY | appconf received | CFG_LOAD | Start mcconf polling |
| CFG_LOAD | Both configs received | FULL_READY | Enable all UI, start realtime data |
| FULL_READY | Data received | FULL_READY | Update values, reset timeout |
| FULL_READY | Timeout exceeded | DISCONNECTED | Emit timeoutError, clean up |
| FULL_READY | User disconnect | DISCONNECTED | Close transport, stop timers |
| DISCONNECTED | Auto-reconnect timer | RECONNECTING | Wait interval, retry |
| CONNECTION_FAILED | Retry | CONNECTING | Attempt reconnection |
| ANY | Fatal transport error | DISCONNECTED | Emergency cleanup |

### 7.7 COMM_ALIVE Keepalive Protocol

The `COMM_ALIVE` (command ID 30) packet is a crucial safety mechanism. It serves as a watchdog between the host and VESC firmware:

**VESC Tool side:**
- Sends `COMM_ALIVE` every 100ms during normal operation
- Resets internal timeout counter on any data from firmware

**Firmware side:**
- Receives `COMM_ALIVE` and resets its internal timeout counter
- If timeout expires (no ALIVE or other command received for ~5 seconds):
  - Sets current to zero (motor stop)
  - Enters safe state
  - Reports fault if configured

```c
// Firmware COMM_ALIVE handler (commands.c)
case COMM_ALIVE:
    // Just reset timeout -- no payload needed
    timeout_reset();
    break;
```

---

## 8. Performance Comparison

### 8.1 Throughput and Latency

The following table presents measured and theoretical performance characteristics for each VESC transport method. Actual performance depends on many factors including cable length, interference, CPU load, and specific hardware.

| Metric | USB Serial | BLE (nRF51) | CAN 500kbps | TCP (WiFi) | UDP (WiFi) |
|--------|-----------|-------------|-------------|-------------|-------------|
| **Theoretical max throughput** | 12 Mbps (USB FS) | 2 Mbps (BLE PHY) | 500 kbps | 54+ Mbps (WiFi) | 54+ Mbps (WiFi) |
| **Practical throughput** | ~1 Mbps | ~10-30 KB/s | ~250 kbps | ~1-5 Mbps | ~1-5 Mbps |
| **Typical packet latency** | 0.5-2 ms | 10-50 ms | 0.1-0.5 ms | 1-10 ms | 0.5-5 ms |
| **Max packet rate** | ~5000 pkt/s | ~100 pkt/s | ~4000 pkt/s | ~1000 pkt/s | ~2000 pkt/s |
| **Round trip time (RTT)** | ~3 ms | ~30-100 ms | ~1 ms | ~5-20 ms | ~3-10 ms |
| **Jitter** | Low | High | Very Low | Medium | Medium |
| **Max range** | 3m (USB cable) | 30m (line of sight) | 500m+ (with repeaters) | 100m (WiFi range) | 100m (WiFi range) |
| **Cabling** | USB cable required | None (wireless) | Twisted pair required | None/Cat5e | None/Cat5e |
| **Power consumption** | ~50mW (bus powered) | ~10mW (BLE) | ~100mW (transceiver) | ~200mW (ESP32) | ~200mW (ESP32) |

### 8.2 Application-Level Performance

| Operation | Serial | BLE | CAN | TCP |
|-----------|--------|-----|-----|-----|
| COMM_GET_VALUES (48 bytes) | 0.5ms | 25ms | 0.2ms | 3ms |
| COMM_GET_MCCONF (~1KB) | 5ms | 200ms | 12ms | 20ms |
| COMM_SET_DUTY (4 bytes) | 0.3ms | 15ms | 0.1ms | 2ms |
| COMM_SET_POS (8 bytes) | 0.3ms | 15ms | 0.1ms | 2ms |
| FW update (100KB LZO) | 0.5s | 20s | 2s | 2s |
| Real-time telemetry (50Hz) | Excellent | Good | Excellent | Good |
| High-speed sampling (1kHz+) | Excellent | Poor | Good | Fair |

### 8.3 When to Use Each Transport

```
USB Serial:
  Use when:  - Development and debugging
              - Firmware updates (fastest)
              - High-speed data logging (sampling mode)
              - Single VESC configuration
  Avoid:     - Remote/wireless applications
              - Multi-motor setups (use CAN instead)

BLE:
  Use when:  - Mobile app control (phone/tablet)
              - Short-range wireless monitoring
              - Low-speed telemetry display
              - Quick on-field adjustments
  Avoid:     - Firmware updates (too slow)
              - High-speed sampling
              - Real-time control loops

CAN Bus:
  Use when:  - Multi-motor systems (2-255 motors)
              - Real-time motor control over network
              - Status monitoring of multiple devices
              - Low-latency control applications
              - Firmware updates (moderate speed)
  Avoid:     - Single VESC (USB is simpler)
              - Long-distance non-CAN wiring

TCP/UDP:
  Use when:  - Remote monitoring over network
              - Integration with larger systems
              - Phone-as-bridge for wireless desktop control
              - Cloud-connected VESC systems
  Avoid:     - Hard real-time control (latency variability)
              - Simple local connections (USB is simpler)
```

### 8.4 Bandwidth Analysis for CAN Status Messages

When multiple VESCs are on a CAN bus, each broadcasting status messages, bandwidth planning is essential:

```
Status message sizes (each CAN frame = 8 bytes data + 47 bits overhead):
  Status 1: 8 bytes (ERPM:4 + Current:2 + Duty:2)
  Status 2: 8 bytes (Ah:4 + AhChg:4)
  Status 3: 8 bytes (Wh:4 + WhChg:4)
  Status 4: 8 bytes (TFet:2 + TMot:2 + Iin:2 + Pos:2)
  Status 5: 8 bytes (Vin:2 + Tacho:4 + padding:2)
  Status 6: 8 bytes (ADC1:2 + ADC2:2 + ADC3:2 + PPM:2)

Total per status message: ~130 bits (8 data + 47 overhead + interframe)

Bandwidth usage examples (at 500 kbps):
  - 1 VESC @ 50Hz with all 6 status: 6 * 50 * 130 = 39,000 bps (7.8% of bus)
  - 10 VESCs @ 50Hz with status 1+4: 10 * 2 * 50 * 130 = 130,000 bps (26% of bus)
  - 20 VESCs @ 50Hz with status 1 only: 20 * 1 * 50 * 130 = 130,000 bps (26% of bus)
  - 255 VESCs @ 10Hz with status 1 only: 255 * 1 * 10 * 130 = 331,500 bps (66% of bus)
```

At 500 kbps, the practical limit for reliable CAN communication is approximately **50-100 VESCs at 10Hz** or **10-20 VESCs at 50Hz** status update rates. For larger systems, consider reducing the status transmission frequency or using selective polling.

---

## 9. Implementation Guide for Custom Transport

### 9.1 Transport Interface Contract

To add a new transport to VESC Tool, implement the following interface contract. The transport can be any class that provides these methods and signals:

```cpp
// Transport Interface Contract
// Any class implementing these methods can be used as a VESC transport.
class VescTransportInterface {
public:
    // === REQUIRED METHODS ===

    /// Connect to the device. Returns immediately (async).
    /// Emits connected() on success, connectionFailed() on failure.
    virtual void connectToDevice(const QString &address) = 0;

    /// Disconnect from the device.
    virtual void disconnectFromDevice() = 0;

    /// Send raw bytes to the device. Non-blocking.
    virtual void sendData(const QByteArray &data) = 0;

    /// Returns true if the transport is in connected state.
    virtual bool isConnected() const = 0;

    // === REQUIRED SIGNALS ===

    /// Emitted when connection is established.
    virtual void connected() = 0;

    /// Emitted when connection is lost.
    virtual void disconnected() = 0;

    /// Emitted whenever new data arrives from the device.
    virtual void dataReceived(const QByteArray &data) = 0;

    /// Emitted when connection fails with a reason.
    virtual void connectionFailed(const QString &reason) = 0;
};
```

### 9.2 Steps to Add a New Transport

Adding a new transport to VESC Tool involves these steps:

**Step 1: Create the transport class**

```cpp
// Example: WebSocket transport for browser-based VESC Tool
class WebSocketTransport : public QObject {
    Q_OBJECT

public:
    WebSocketTransport(QObject *parent = nullptr);
    ~WebSocketTransport();

    void connectToDevice(const QString &url);
    void disconnectFromDevice();
    void sendData(const QByteArray &data);
    bool isConnected() const;

signals:
    void connected();
    void disconnected();
    void dataReceived(const QByteArray &data);
    void connectionFailed(const QString &reason);

private:
    QWebSocket *mSocket;
};
```

**Step 2: Implement the transport**

```cpp
WebSocketTransport::WebSocketTransport(QObject *parent)
    : QObject(parent)
    , mSocket(nullptr)
{
}

void WebSocketTransport::connectToDevice(const QString &url) {
    mSocket = new QWebSocket(QString(), QWebSocketProtocol::VersionLatest, this);

    connect(mSocket, &QWebSocket::connected, this, [this]() {
        emit connected();
    });
    connect(mSocket, &QWebSocket::disconnected, this, [this]() {
        emit disconnected();
    });
    connect(mSocket, &QWebSocket::textMessageReceived, this, [this]() {
        emit dataReceived(mSocket->readAll());
    });
    connect(mSocket, QOverload<QAbstractSocket::SocketError>::of(
            &QWebSocket::error), this, [this](QAbstractSocket::SocketError err) {
        emit connectionFailed(mSocket->errorString());
    });

    mSocket->open(QUrl(url));
}

void WebSocketTransport::sendData(const QByteArray &data) {
    if (mSocket && mSocket->state() == QAbstractSocket::ConnectedState) {
        mSocket->sendBinaryMessage(data);
    }
}
```

**Step 3: Register in VescInterface**

```cpp
// Add a new connection type to the conn_t enum
enum conn_t {
    CONN_SERIAL = 0,
    CONN_TCP,
    CONN_BLE,
    CONN_UDP,
    CONN_WEBSOCKET,  // NEW
    CONN_NONE
};

// Add the transport member
class VescInterface : public QObject {
    // ... existing members ...
    WebSocketTransport *mWebSocketTransport;  // NEW
}

// Add connection method
void VescInterface::connectWebSocket(const QString &url) {
    if (mWebSocketTransport) {
        disconnect();
    }

    mWebSocketTransport = new WebSocketTransport(this);

    connect(mWebSocketTransport, &WebSocketTransport::connected, this, [this]() {
        mConn = CONN_WEBSOCKET;
        mIsConnected = true;
        emit connected();
        mCommands->getFwVersion();
    });

    connect(mWebSocketTransport, &WebSocketTransport::disconnected, this, [this]() {
        emit disconnected();
    });

    connect(mWebSocketTransport, &WebSocketTransport::dataReceived, this, [this]() {
        dataReceived(mWebSocketTransport->data());
    });

    connect(mWebSocketTransport, &WebSocketTransport::connectionFailed, this, [this]() {
        emit connectionFailed(mWebSocketTransport->errorString());
    });

    mWebSocketTransport->connectToDevice(url);
}
```

**Step 4: Connect to VESC Tool's UI**

Add a UI entry in the connection page or connection dialog, allowing the user to select the new transport type and enter the required parameters (URL, etc.).

### 9.3 Firmware-Side Transport Addition

Adding a transport to the firmware side involves:

```c
// 1. Create your transport module (e.g., comm_espnow.c)
void comm_espnow_init(void);
void comm_espnow_send_packet(unsigned char *data, unsigned int len);

// 2. In your receive handler, call commands_process_packet:
void espnow_data_received(unsigned char *data, unsigned int len) {
    // Pass comm_espnow_send_packet as the reply function
    // so responses go back over ESP-NOW
    commands_process_packet(data, len, comm_espnow_send_packet);
}

// 3. Initialize packet state machine:
static PACKET_STATE_t espnow_packet_state;

void comm_espnow_init(void) {
    packet_init(comm_espnow_send_raw, commands_process_packet_cb,
               &espnow_packet_state);
    // Initialize ESP-NOW hardware
}

// 4. Implement the raw send function:
static void comm_espnow_send_raw(unsigned char *data, unsigned int len) {
    // Send bytes over ESP-NOW radio
    esp_now_send(broadcast_mac, data, len);
}

// 5. Feed received bytes into packet decoder:
void comm_espnow_rx_callback(const uint8_t *mac, const uint8_t *data, int len) {
    for (int i = 0; i < len; i++) {
        packet_process_byte(data[i], &espnow_packet_state);
    }
}
```

### 9.4 Transport Selection Criteria

When choosing or designing a custom transport, consider these factors:

| Criterion | Questions to Ask |
|-----------|-----------------|
| **Bandwidth** | What is the maximum throughput needed? Status-only (<100KB/s) or firmware updates (>100KB/s)? |
| **Latency** | Is sub-millisecond response needed? Control loops need <1ms, telemetry can tolerate 10-100ms |
| **Range** | How far apart are the devices? USB=3m, BLE=30m, WiFi=100m, CAN/long-range radio=1km+ |
| **Power** | Is the device battery powered? BLE is most power-efficient. WiFi and CAN consume more. |
| **Reliability** | Can packets be lost? TCP provides guaranteed delivery. UDP/BLE/CAN are best-effort. |
| **Multi-drop** | How many devices share the bus? CAN supports 255, BLE is point-to-point. |
| **Cost** | What is the BOM cost? Serial is cheapest, WiFi modules add $2-5. |
| **Complexity** | How much firmware/hardware development is needed? Serial is simplest. |
| **Interoperability** | Does it need to work with standard tools? CANopen/EtherCAT are industry standards. |

---

## 10. Appendix: Complete Reference Tables

### 10.1 VESC Transport Overview

| Transport | Direction | Host Library | Firmware Module | Max Nodes | Max Rate |
|-----------|-----------|-------------|-----------------|-----------|----------|
| USB Serial | Host <-> VESC | QSerialPort / pyserial | comm_usb.c + comm_usb_serial.c | 1 | 5000 pkt/s |
| BLE (nRF51) | Host <-> VESC | BleUart / bleak | nrf_driver.c (ESB protocol) | 1 | 100 pkt/s |
| TCP | Host <-> Bridge | QTcpSocket / asyncio | (ESP32 bridge) | Many | 1000 pkt/s |
| UDP | Host <-> Bridge | QUdpSocket / asyncio | (ESP32 bridge) | Many | 2000 pkt/s |
| CAN Bus | VESC <-> VESC | QCanBusDevice / python-can | comm_can.c | 255 | 4000 pkt/s |

### 10.2 Complete COMM_PACKET_ID Reference

| ID | Name | Direction | Purpose |
|----|------|-----------|---------|
| 0 | COMM_FW_VERSION | Bidirectional | Get firmware version |
| 1 | COMM_JUMP_TO_BOOTLOADER | Host -> VESC | Enter bootloader |
| 2 | COMM_ERASE_NEW_APP | Host -> VESC | Erase firmware flash |
| 3 | COMM_WRITE_NEW_APP_DATA | Host -> VESC | Write firmware data |
| 4 | COMM_GET_VALUES | Host -> VESC | Get real-time motor values |
| 5 | COMM_SET_DUTY | Host -> VESC | Set duty cycle |
| 6 | COMM_SET_CURRENT | Host -> VESC | Set motor current |
| 7 | COMM_SET_CURRENT_BRAKE | Host -> VESC | Set brake current |
| 8 | COMM_SET_RPM | Host -> VESC | Set target RPM |
| 9 | COMM_SET_POS | Host -> VESC | Set target position |
| 10 | COMM_SET_HANDBRAKE | Host -> VESC | Set handbrake |
| 11 | COMM_SET_DETECT | Host -> VESC | Start motor detection |
| 12 | COMM_SET_SERVO_POS | Host -> VESC | Set servo output |
| 13 | COMM_SET_MCCONF | Host -> VESC | Write motor config |
| 14 | COMM_GET_MCCONF | Host -> VESC | Read motor config |
| 15 | COMM_GET_MCCONF_DEFAULT | Host -> VESC | Read default config |
| 16 | COMM_SET_APPCONF | Host -> VESC | Write app config |
| 17 | COMM_GET_APPCONF | Host -> VESC | Read app config |
| 18 | COMM_GET_APPCONF_DEFAULT | Host -> VESC | Read default app config |
| 19 | COMM_SAMPLE_PRINT | VESC -> Host | Sampled data output |
| 20 | COMM_TERMINAL_CMD | Bidirectional | Terminal command |
| 21 | COMM_PRINT | VESC -> Host | Terminal output |
| 22 | COMM_ROTOR_POSITION | VESC -> Host | Rotor position data |
| 23 | COMM_EXPERIMENT_SAMPLE | VESC -> Host | Experimental sample |
| 24 | COMM_DETECT_MOTOR_PARAM | VESC -> Host | Motor param detection |
| 25 | COMM_DETECT_MOTOR_R_L | Host -> VESC | R/L detection |
| 26 | COMM_DETECT_MOTOR_FLUX_LINKAGE | Host -> VESC | Flux linkage detection |
| 27 | COMM_DETECT_ENCODER | Host -> VESC | Encoder offset detection |
| 28 | COMM_DETECT_HALL_FOC | Host -> VESC | Hall sensor detection |
| 29 | COMM_REBOOT | Host -> VESC | Reboot device |
| 30 | **COMM_ALIVE** | Host -> VESC | Keepalive heartbeat |
| 31 | COMM_GET_DECODED_PPM | Host -> VESC | Get PPM input |
| 32 | COMM_GET_DECODED_ADC | Host -> VESC | Get ADC input |
| 33 | COMM_GET_DECODED_CHUK | Host -> VESC | Get nunchuk input |
| **34** | **COMM_FORWARD_CAN** | **Host -> VESC** | **Forward command over CAN** |
| 35 | COMM_SET_CHUCK_DATA | Host -> VESC | Set nunchuk data |
| 36 | COMM_CUSTOM_APP_DATA | Bidirectional | Custom app data |
| 37 | COMM_NRF_START_PAIRING | Host -> VESC | Start NRF pairing |
| 47 | COMM_GET_VALUES_SETUP | Host -> VESC | Get values + setup info |
| 50 | COMM_GET_VALUES_SELECTIVE | Host -> VESC | Get selected values |
| 52-56 | COMM_EXT_NRF_* | Bidirectional | External NRF control |
| 62 | COMM_PING_CAN | Host -> VESC | Ping CAN devices |
| 65 | COMM_GET_IMU_DATA | Host -> VESC | Get IMU data |
| 85 | **COMM_CAN_FWD_FRAME** | **Host -> VESC** | **Forward raw CAN frame** |
| 87 | COMM_SET_BLE_NAME | Host -> VESC | Set BLE name |
| 88 | COMM_SET_BLE_PIN | Host -> VESC | Set BLE PIN |
| 89 | COMM_SET_CAN_MODE | Host -> VESC | Set CAN mode |
| 96-101 | COMM_BMS_* | Bidirectional | BMS commands |
| 102-109 | COMM_*_HW / ALL_CAN_HW | Host -> VESC | HW-specific firmware update |
| 130-139 | COMM_LISP_* | Bidirectional | LispBM scripting |
| 140-144 | COMM_FILE_* | Bidirectional | File system operations |
| 145-148 | COMM_LOG_* | Host -> VESC | Data logging control |
| 150-151 | COMM_GNSS / LOG_F64 | VESC -> Host | GNSS / float64 log data |
| 156 | COMM_SHUTDOWN | Host -> VESC | Power shutdown |
| 157 | COMM_FW_INFO | VESC -> Host | Extended firmware info |
| 158 | COMM_CAN_UPDATE_BAUD_ALL | Host -> VESC | Update CAN baud rate (all) |
| 159 | COMM_MOTOR_ESTOP | Host -> VESC | Emergency motor stop |

### 10.3 Memory Footprint

| Transport | Firmware ROM | Firmware RAM | Host Library Size |
|-----------|-------------|-------------|-------------------|
| USB Serial | ~4 KB | 2 KB + 2 KB buffer | ~2 MB (Qt SerialPort) |
| BLE (nRF51) | ~3 KB (ESB driver) | 512 B | ~3 MB (Qt Bluetooth) |
| CAN Bus | ~8 KB | 4 KB + 3x512 B buffers | ~3 MB (SocketCAN/Qt CAN) |
| TCP/UDP | 0 (ESP32 only) | 0 | ~2 MB (Qt Network) |
| Packet layer | ~1 KB | 520 B | ~2 KB |
| Commands layer | ~12 KB | 3 KB + 400 B print buffer | ~15 KB |

### 10.4 CRC16 Implementation Reference

```c
// CRC16-CCITT with polynomial 0x1021
// Used for VESC packet frame integrity checking

static const unsigned short crc16_table[256] = {
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
    0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    // ... full 256-entry table ...
};

unsigned short crc16(const unsigned char *data, unsigned int len) {
    unsigned short crc = 0;
    for (unsigned int i = 0; i < len; i++) {
        crc = (crc << 8) ^ crc16_table[((crc >> 8) ^ data[i]) & 0xFF];
    }
    return crc;
}
```

### 10.5 Packet Format Quick Reference

```
Short Packet (payload <= 255 bytes):
  [0x02][length:1][payload...][crc_hi:1][crc_lo:1][0x03]

Long Packet (256 <= payload <= 65535 bytes):
  [0x03][len_hi:1][len_lo:1][payload...][crc_hi:1][crc_lo:1][0x03]

Extended Packet (65536 <= payload <= 16777215 bytes - not used in practice):
  [0x04][len_h:1][len_m:1][len_l:1][payload...][crc_hi:1][crc_lo:1][0x03]
```

### 10.6 Glossary

| Term | Definition |
|------|------------|
| **VESC** | Vedder Electronic Speed Controller -- open-source motor controller project |
| **NUS** | Nordic UART Service -- BLE GATT service for transparent serial communication |
| **ESB** | Enhanced ShockBurst -- Nordic proprietary 2.4 GHz radio protocol |
| **CDC ACM** | Communications Device Class Abstract Control Model -- USB virtual serial port standard |
| **CAN 2.0B** | Controller Area Network 2.0B -- supports 29-bit extended identifiers |
| **SocketCAN** | Linux kernel subsystem for CAN bus access |
| **CRC16-CCITT** | Cyclic Redundancy Check 16-bit with polynomial 0x1021 |
| **COMM_FORWARD_CAN** | VESC command (ID 34) that forwards a packet to a CAN device |
| **COMM_CAN_FWD_FRAME** | VESC command (ID 85) that forwards a raw CAN frame |
| **COMM_BRIDGE** | CAN mode where VESC acts as a generic CAN-to-USB bridge |
| **VESC Express** | ESP32-based add-on module providing WiFi/Ethernet connectivity |
| **GATT** | Generic Attribute Profile -- BLE service/characteristic framework |
| **MTU** | Maximum Transmission Unit -- largest BLE packet payload (default 23 bytes) |
| **Bleak** | Cross-platform Python BLE library supporting Windows/Linux/macOS |
| **RTT** | Round Trip Time -- time for a command to travel to device and back |
| **ERPM** | Electrical RPM -- motor RPM multiplied by number of pole pairs |

### 10.7 References and Further Reading

1. **VESC Project**: https://vesc-project.com
2. **VESC Firmware Source (bldc)**: https://github.com/vedderb/bldc
3. **VESC Tool Source**: https://github.com/vedderb/vesc_tool
4. **nRF51 VESC BLE Firmware**: https://github.com/vedderb/nrf51_vesc
5. **Nordic UART Service Specification**: https://infocenter.nordicsemi.com
6. **Qt SerialPort Documentation**: https://doc.qt.io/qt-6/qserialport.html
7. **Qt Bluetooth (BLE) Documentation**: https://doc.qt.io/qt-6/qtbluetooth-overview.html
8. **SocketCAN Documentation**: https://docs.kernel.org/networking/can.html
9. **Benjamin Vedder's PhD Thesis**: "Development of an Open Source Electric Vehicle Control System"
10. **Pyserial Documentation**: https://pyserial.readthedocs.io
11. **Bleak Documentation**: https://bleak.readthedocs.io
12. **CANable USB-to-CAN Adapter**: https://canable.io
13. **CiA 402 (CANopen Drive Profile)**: https://www.can-cia.org/can-knowledge/canopen/cia402/
14. **Python-can Library**: https://python-can.readthedocs.io
15. **STM32G4_FOC_template**: Internal project repository

---

*Document Version: v1.0 | Last Updated: 2026-07-15 | Author: BearKing*

> **Previous Document**: [01_VESC_Tool_Overview_and_Architecture.md](01_VESC_Tool_Overview_and_Architecture.md)
> **Next Document**: [02_VESC_Binary_Communication_Protocol.md](02_VESC_Binary_Communication_Protocol.md)
