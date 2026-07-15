# VESC 固件更新与 Bootloader 协议参考手册

## 文档信息

| 项目 | 内容 |
|------|------|
| **文档编号** | 10 |
| **文档主题** | VESC 固件更新与 Bootloader 协议 |
| **对标项目** | STM32G4_FOC_template 上位机开发 |
| **日期** | 2026-07-15 |

---

## 目录

1. [固件更新体系概述](#1-固件更新体系概述)
2. [Bootloader 更新](#2-bootloader-更新)
3. [标准固件更新流程](#3-标准固件更新流程)
4. [SWD 编程协议详解](#4-swd-编程协议详解)
5. [ESP32 编程](#5-esp32-编程)
6. [VESC Package 安装](#6-vesc-package-安装)
7. [CodeLoader 类详解](#7-codeloader-类详解)
8. [安全与验证机制](#8-安全与验证机制)
9. [故障恢复策略](#9-故障恢复策略)
10. [STM32G4 项目实现指南](#10-stm32g4-项目实现指南)

---

## 1. 固件更新体系概述

### 1.1 更新方式对比

VESC 支持多种固件更新方式：

| 方式 | 适用场景 | 速度 | 风险 | 需要条件 |
|------|----------|------|------|----------|
| **USB Bootloader** | 正常更新 | 快 (30s) | 低 | VESC 正常工作 |
| **SWD 编程** | 变砖恢复/初次烧录 | 中 (60s) | 中 | 第二个 VESC 或 SWD 编程器 |
| **CAN 转发更新** | 多 VESC 批量更新 | 慢 (5min+) | 低 | CAN 总线连接 |
| **ESP32 串口** | VESC Express 模块 | 快 (20s) | 低 | UART 连接 |
| **NRF 编程** | BLE 模块更新 | 中 | 中 | SWD 或专用编程器 |

### 1.2 固件文件格式

| 格式 | 扩展名 | 内容 | 解析器 |
|------|--------|------|--------|
| **Intel HEX** | `.hex` | 带地址的 ASCII 十六进制记录 | `parseIHex()` |
| **Raw Binary** | `.bin` | 原始二进制固件映像（无地址信息） | 直接使用 |
| **VESC Package** | `.vescpkg` | Lisp + QML + manifest + metadata | `CodeLoader` 解压+安装 |

### 1.3 硬件版本与固件对应

| 硬件 | MCU | 驱动芯片 | 固件标识 |
|------|-----|----------|----------|
| VESC 4.12 | STM32F405 | DRV8302 | 410 |
| VESC 6 MKIII-VI | STM32F405 | DRV8301 | 410/411 |
| VESC 75/300 | STM32F405 | DRV8301 | 410_o_411_o_75_300 |
| VESC 100/250 | STM32H7 | DRV8301 | hw_100_250 |
| VESC Express | ESP32-C3/S3 | - | vesc_express |
| Trampa VESC 6 | STM32F405 | DRV8301 | trampa |

---

## 2. Bootloader 更新

### 2.1 VESC Bootloader 架构

VESC 使用**自定义 Bootloader**（非 STM32 内置系统 Bootloader），位于 Flash 的起始扇区：

```
STM32 Flash 布局:
┌───────────────────────┐  0x08000000
│   Bootloader          │  ~16 KB (Sector 0)
│   - 通信初始化         │
│   - 固件验证          │
│   - 固件接收/烧写      │
│   - 跳转到应用         │
├───────────────────────┤  0x08004000
│   Application (APP)   │  ~400+ KB
│   - VESC 固件主体      │
│   - 电机控制逻辑       │
│   - 通信协议           │
├───────────────────────┤
│   Configuration (CFG) │  ~16 KB (最后扇区)
│   - MCCONF            │
│   - APPCONF           │
└───────────────────────┘
```

### 2.2 Bootloader 命令

```cpp
// Bootloader 命令（独立于主固件）
enum BOOTLOADER_CMD {
    BOOT_CMD_ERASE_APP = 0,        // 擦除 APP 区域
    BOOT_CMD_WRITE_APP_DATA = 1,   // 写入 APP 数据块
    BOOT_CMD_JUMP_TO_APP = 2,     // 跳转到应用程序
    BOOT_CMD_GET_VERSION = 3,      // 获取 Bootloader 版本
    BOOT_CMD_ERASE_BOOTLOADER = 4, // 擦除 Bootloader（危险！）
    BOOT_CMD_GET_HW_INFO = 5,     // 获取硬件信息
};

// 固件端的跳转到 Bootloader 命令
// COMM_JUMP_TO_BOOTLOADER (1): 主固件收到此命令后重启进入 Bootloader
```

### 2.3 Bootloader 更新流程

```
1. VESC Tool 连接到 VESC（正常固件模式）
2. 发送 COMM_JUMP_TO_BOOTLOADER (0x01)
3. VESC 重启 → Bootloader 检测到更新标志
4. Bootloader 启动并等待更新命令
5. VESC Tool:
   a. 发送 BOOT_CMD_ERASE_APP 擦除旧 APP
   b. 发送 BOOT_CMD_WRITE_APP_DATA 分块写入新固件
   c. 验证写入（回读校验）
6. 发送 BOOT_CMD_JUMP_TO_APP 跳转到新固件
7. VESC 重启 → 新固件运行
```

### 2.4 Bootloader 通信协议

```cpp
// Bootloader 使用相同的 VESC 帧协议，但命令集独立
void sendBootloaderCommand(BOOTLOADER_CMD cmd, const QByteArray &data = QByteArray()) {
    VByteArray vb;
    vb.vbAppendInt8(cmd);           // Bootloader 命令 ID
    vb.append(data);                 // 命令数据
    emit sendPacket(vb);
}

// 擦除 APP
void eraseApp() {
    sendBootloaderCommand(BOOT_CMD_ERASE_APP);
}

// 写入 APP 数据
void writeAppData(uint32_t address, const QByteArray &data) {
    VByteArray vb;
    vb.vbAppendInt8(BOOT_CMD_WRITE_APP_DATA);
    vb.vbAppendInt32(address);      // 写入地址
    vb.append(data);                 // 数据块（通常 256-1024 字节）
    emit sendPacket(vb);
}

// 跳转到 APP
void jumpToApp() {
    sendBootloaderCommand(BOOT_CMD_JUMP_TO_APP);
}
```

---

## 3. 标准固件更新流程

### 3.1 通过 VESC Tool 的固件更新流程

```
┌──────────────────────────────────────────────────────┐
│              标准固件更新流程                          │
├──────────────────────────────────────────────────────┤
│                                                      │
│  [1] VESC Tool → 连接 VESC                           │
│       ↓                                              │
│  [2] 读取当前固件版本和硬件名称                        │
│       ↓                                              │
│  [3] 固件页面 → 选择固件文件                           │
│       - 从内置列表选择匹配硬件的固件                    │
│       - 或加载自定义 .bin/.hex 文件                    │
│       ↓                                              │
│  [4] 点击 Upload → 确认对话框                         │
│       "This will erase the current firmware.         │
│        Make sure the device is powered. Continue?"   │
│       ↓                                              │
│  [5] VESC Tool 发送更新命令序列:                       │
│       a. 暂停所有定时器轮询                            │
│       b. COMM_JUMP_TO_BOOTLOADER                     │
│       c. 等待 VESC 断开并重新枚举为 Bootloader         │
│       d. 连接到 Bootloader                           │
│       e. BOOT_CMD_ERASE_APP                          │
│       f. 分块写入固件 (BOOT_CMD_WRITE_APP_DATA)       │
│       g. BOOT_CMD_JUMP_TO_APP                         │
│       ↓                                              │
│  [6] 等待 VESC 重启 (~30 秒)                          │
│       ↓                                              │
│  [7] 重新连接 VESC → 验证新固件版本                    │
│       ↓                                              │
│  [8] 完成                                             │
│                                                      │
│  重要注意事项:                                        │
│  ⚠ 更新期间不要断开电源或 USB!                        │
│  ⚠ 建议更新前备份配置                                │
│  ⚠ Bootloader 更新需单独操作                         │
│                                                      │
└──────────────────────────────────────────────────────┘
```

### 3.2 固件上传实现

```cpp
// CodeLoader::uploadFirmware()
bool CodeLoader::uploadFirmware(const QString &filename) {
    QFile file(filename);
    if (!file.open(QIODevice::ReadOnly)) {
        emit uploadError("Cannot open firmware file");
        return false;
    }

    QByteArray firmwareData;
    uint32_t baseAddress = 0x08004000;  // APP 起始地址

    if (filename.endsWith(".hex", Qt::CaseInsensitive)) {
        // 解析 Intel HEX
        if (!parseIHex(file.readAll(), firmwareData, baseAddress)) {
            emit uploadError("Invalid HEX file");
            return false;
        }
    } else {
        // 原始二进制
        firmwareData = file.readAll();
    }

    // 验证固件大小
    if (firmwareData.size() > MAX_APP_SIZE) {
        emit uploadError("Firmware too large for APP area");
        return false;
    }

    // 分块上传
    const int CHUNK_SIZE = 256;  // 每块 256 字节
    int totalChunks = (firmwareData.size() + CHUNK_SIZE - 1) / CHUNK_SIZE;

    for (int i = 0; i < totalChunks; i++) {
        int offset = i * CHUNK_SIZE;
        int size = qMin(CHUNK_SIZE, firmwareData.size() - offset);

        QByteArray chunk = firmwareData.mid(offset, size);
        uint32_t addr = baseAddress + offset;

        writeAppData(addr, chunk);

        // 报告进度
        int progress = (i + 1) * 100 / totalChunks;
        emit uploadProgress(progress);

        // 短暂延迟，给 Bootloader 时间处理
        QThread::msleep(5);
    }

    emit uploadComplete();
    return true;
}
```

### 3.3 Intel HEX 解析器

```cpp
bool CodeLoader::parseIHex(const QByteArray &hexData, QByteArray &binary, uint32_t &baseAddr) {
    QTextStream stream(hexData);
    uint32_t extendedAddr = 0;
    binary.clear();

    while (!stream.atEnd()) {
        QString line = stream.readLine().trimmed();

        if (!line.startsWith(':')) continue;  // 非记录行跳过

        // 解析 Intel HEX 记录
        bool ok;
        uint8_t byteCount = line.mid(1, 2).toUInt(&ok, 16);   // 数据字节数
        uint16_t address = line.mid(3, 4).toUInt(&ok, 16);     // 地址偏移
        uint8_t recordType = line.mid(7, 2).toUInt(&ok, 16);   // 记录类型

        switch (recordType) {
        case 0x00: {  // 数据记录
            uint32_t fullAddr = extendedAddr + address;
            QByteArray data = QByteArray::fromHex(line.mid(9, byteCount * 2).toLatin1());
            // 扩展 binary 缓冲区以容纳数据
            if (fullAddr + data.size() > (uint32_t)binary.size()) {
                binary.resize(fullAddr + data.size());
            }
            binary.replace(fullAddr, data.size(), data);
            break;
        }
        case 0x01:  // 文件结束记录
            return true;
        case 0x02:  // 扩展段地址
            extendedAddr = line.mid(9, 4).toUInt(&ok, 16) << 4;
            break;
        case 0x04:  // 扩展线性地址
            extendedAddr = line.mid(9, 4).toUInt(&ok, 16) << 16;
            break;
        case 0x05:  // 程序起始地址（忽略）
            break;
        default:
            qWarning() << "Unknown HEX record type:" << recordType;
            break;
        }
    }

    return !binary.isEmpty();
}
```

---

## 4. SWD 编程协议详解

### 4.1 SWD 概述

SWD (Serial Wire Debug) 是 ARM CoreSight 调试架构的一部分，仅需 2 根信号线（SWDIO + SWCLK）+ GND：

```
VESC "Doctor" (编程器)               Target "Patient" (被编程器件)
    SWDIO ───────────────────────→ SWDIO
    SWCLK ───────────────────────→ SWCLK
    GND   ───────────────────────→ GND
    (目标需要独立供电或由 Doctor 供电)
```

### 4.2 BlackMagic Debug 接口

VESC 固件集成了 BlackMagic Probe 的开源实现，使一个 VESC 可以作为 SWD 编程器：

```c
// bm_if.h - BlackMagic 接口（固件端）
void bm_init(void);
void bm_set_enabled(bool enabled);
bool bm_connect(void);
bool bm_erase_flash_all(void);
bool bm_write_flash(uint32_t addr, const uint8_t *data, int len);
bool bm_mem_read(uint32_t addr, uint8_t *data, int len);
void bm_reboot(void);
bool bm_halt_req(void);
void bm_change_swd_pins(int swdio_pin, int swclk_pin);
void bm_disconnect(void);
```

### 4.3 SWD 协议层（ADIv5）

SWD 协议分为三层：

```
Layer 3: BlackMagic Commands (高级操作: erase, write, read, reboot)
    ↓
Layer 2: ADIv5 DAP (Debug Access Port: 选择 AP, 读写 DP/AP 寄存器)
    ↓
Layer 1: SWD Bit-level (SWDIO/SWCLK 时序: 起始位, 方向, ACK, 数据, 校验位)
```

SWD 位级协议（每次传输）：

```
┌──────┬──────┬────┬────┬──────────┬────┬──────┐
│ Start│ APnDP│ R/W│ A[2:3]│ Parity│ Stop│ Park │
│  1b  │  1b  │ 1b │  2b  │   1b   │  1b │  1b  │
└──────┴──────┴────┴────┴──────────┴────┴──────┘
  ←── 请求阶段 (8 bits, host→target) ──→

┌──────┬──────────┬──────┐
│  ACK │   Data   │ Parity│
│  3b  │   32b    │   1b  │
└──────┴──────────┴──────┘
  ←── 响应阶段 (target→host 或 host→target) ──→
```

### 4.4 芯片识别

```cpp
// SWD 连接后读取 IDCODE 以识别目标芯片
struct ChipInfo {
    uint32_t idcode;
    QString family;
    QString driver;
    uint32_t flashBase;
    uint32_t flashSize;
};

QMap<uint32_t, ChipInfo> supportedChips = {
    {0x413, {"STM32F405/415", "STM32F40x", 0x08000000, 1024*1024}},
    {0x419, {"STM32F427/437", "STM32F40x", 0x08000000, 2048*1024}},
    {0x468, {"STM32G431/441", "STM32G4xx", 0x08000000, 128*1024}},
    {0x469, {"STM32G471", "STM32G4xx", 0x08000000, 512*1024}},
    {0x479, {"STM32G491", "STM32G4xx", 0x08000000, 512*1024}},
    {0x415, {"STM32L475/476", "STM32L47x", 0x08000000, 1024*1024}},
    {0x450, {"STM32H743/753", "STM32H7xx", 0x08000000, 2048*1024}},
};
```

### 4.5 SWD 编程流程

```cpp
void PageSwdProg::startProgramming(const QString &filename) {
    // 1. 读取固件文件
    QByteArray firmware = loadFirmwareFile(filename);
    if (firmware.isEmpty()) {
        emit error("Failed to load firmware file");
        return;
    }

    // 2. 连接到目标
    emit statusUpdate("Connecting to target...");
    if (!mBmIf->bm_connect()) {
        emit error("Failed to connect to target via SWD");
        return;
    }

    // 3. 读取目标 ID
    uint32_t idcode;
    mBmIf->bm_mem_read(0xE0042000, (uint8_t*)&idcode, 4);

    auto chip = supportedChips.find(idcode & 0xFFF);
    if (chip == supportedChips.end()) {
        emit error(QString("Unknown chip ID: 0x%1").arg(idcode, 8, 16));
        mBmIf->bm_disconnect();
        return;
    }

    emit statusUpdate(QString("Target: %1 (ID: 0x%2)")
                      .arg(chip->family)
                      .arg(idcode & 0xFFF, 3, 16));

    // 4. 暂停目标
    mBmIf->bm_halt_req();

    // 5. 解锁 Flash（如果被写保护）
    unlockFlash(chip->family);

    // 6. 擦除 Flash
    emit statusUpdate("Erasing flash...");
    if (!mBmIf->bm_erase_flash_all()) {
        emit error("Flash erase failed");
        mBmIf->bm_disconnect();
        return;
    }

    // 7. 写入 Flash
    emit statusUpdate("Writing firmware...");
    const int CHUNK_SIZE = 1024;  // 每次写入 1KB
    uint32_t addr = chip->flashBase;

    for (int i = 0; i < firmware.size(); i += CHUNK_SIZE) {
        int size = qMin(CHUNK_SIZE, firmware.size() - i);
        QByteArray chunk = firmware.mid(i, size);

        if (!mBmIf->bm_write_flash(addr + i, (const uint8_t*)chunk.constData(), size)) {
            emit error(QString("Write failed at address 0x%1").arg(addr + i, 8, 16));
            mBmIf->bm_disconnect();
            return;
        }

        int progress = (i + size) * 100 / firmware.size();
        emit progressUpdate(progress);
    }

    // 8. 验证
    emit statusUpdate("Verifying...");
    QByteArray verifyBuf(CHUNK_SIZE, Qt::Uninitialized);
    for (int i = 0; i < firmware.size(); i += CHUNK_SIZE) {
        int size = qMin(CHUNK_SIZE, firmware.size() - i);
        mBmIf->bm_mem_read(addr + i, (uint8_t*)verifyBuf.data(), size);

        if (memcmp(firmware.constData() + i, verifyBuf.constData(), size) != 0) {
            emit error(QString("Verification failed at address 0x%1").arg(addr + i, 8, 16));
            mBmIf->bm_disconnect();
            return;
        }
    }

    // 9. 重启目标
    emit statusUpdate("Rebooting target...");
    mBmIf->bm_reboot();
    mBmIf->bm_disconnect();

    emit complete();
}
```

---

## 5. ESP32 编程

### 5.1 ESP32 串行引导协议

ESP32 使用其内置的 ROM Bootloader 通过 UART 进行编程：

```
ESP32 进入下载模式:
1. GPIO0 拉低
2. 复位芯片 (EN 引脚低脉冲)
3. → ESP32 ROM Bootloader 启动
4. 发送同步帧 (0x07 0x07 0x12 0x20 + 32×0x55)
5. ROM Bootloader 响应
6. 开始按 ESP 串行协议传输固件
```

### 5.2 ESP32 刷写流程

```cpp
class Esp32Flash {
public:
    bool flashFirmware(const QString &portName,
                       const QString &bootloaderPath,
                       const QString &partitionPath,
                       const QString &appPath) {
        QSerialPort serial(portName);
        serial.setBaudRate(QSerialPort::Baud115200);
        if (!serial.open(QIODevice::ReadWrite)) {
            return false;
        }

        // 1. 同步
        if (!syncWithBootloader(serial)) {
            return false;
        }

        // 2. 切换到高速波特率
        changeBaudrate(serial, 460800);

        // 3. 读取芯片信息
        ChipInfo info = readChipInfo(serial);

        // 4. 擦除 Flash
        eraseFlash(serial);

        // 5. 写入 bootloader.bin (地址 0x1000)
        QByteArray bootloader = readFile(bootloaderPath);
        writeFlash(serial, 0x1000, bootloader);

        // 6. 写入 partition-table.bin (地址 0x8000)
        QByteArray partitions = readFile(partitionPath);
        writeFlash(serial, 0x8000, partitions);

        // 7. 写入 vesc_express.bin (地址 0x10000)
        QByteArray app = readFile(appPath);
        writeFlash(serial, 0x10000, app);

        // 8. 验证 MD5
        verifyMD5(serial);

        // 9. 重启
        hardReset(serial);

        serial.close();
        return true;
    }

private:
    bool syncWithBootloader(QSerialPort &serial) {
        // 发送同步序列
        const uint8_t syncSeq[] = {
            0x07, 0x07, 0x12, 0x20,
            0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55,
            0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55,
            0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55,
            0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55,
        };

        serial.write((const char*)syncSeq, sizeof(syncSeq));
        serial.waitForBytesWritten(1000);

        // 等待响应
        if (!serial.waitForReadyRead(5000)) {
            return false;
        }

        QByteArray response = serial.readAll();
        // 验证响应包含 0x02 (OK)
        return response.contains((char)0x02);
    }
};
```

---

## 6. VESC Package 安装

### 6.1 Package 格式

VESC Package (.vescpkg) 是一种用于分发 LispBM 脚本 + QML UI 的压缩格式：

```
myapp.vescpkg (ZIP 压缩)
├── manifest.json
│   {
│     "name": "MyMotorApp",
│     "description": "Custom motor control application",
│     "version": "1.0.0",
│     "author": "Developer Name",
│     "type": "application",    // "application" or "library"
│     "min_fw_version": "6.00",
│     "max_fw_version": "7.00"
│   }
├── script.lbm                  // LispBM 脚本
└── ui.qml                      // QML 用户界面
```

### 6.2 Package 安装流程

```cpp
bool CodeLoader::installPackage(const QString &packagePath) {
    // 1. 解压 .vescpkg (ZIP 格式)
    QuaZip zip(packagePath);
    if (!zip.open(QuaZip::mdUnzip)) {
        emit error("Cannot open package file");
        return false;
    }

    // 读取 manifest
    QJsonObject manifest;
    QByteArray lispCode, qmlCode;

    for (bool more = zip.goToFirstFile(); more; more = zip.goToNextFile()) {
        QuaZipFile file(&zip);
        file.open(QIODevice::ReadOnly);

        QString name = file.getActualFileName();
        if (name == "manifest.json") {
            manifest = QJsonDocument::fromJson(file.readAll()).object();
        } else if (name == "script.lbm") {
            lispCode = file.readAll();
        } else if (name == "ui.qml") {
            qmlCode = file.readAll();
        }

        file.close();
    }
    zip.close();

    // 2. 验证兼容性
    QString minFw = manifest["min_fw_version"].toString();
    QString maxFw = manifest["max_fw_version"].toString();
    if (!isFirmwareCompatible(mCurrentFwVersion, minFw, maxFw)) {
        emit error("Package not compatible with firmware " + mCurrentFwVersion);
        return false;
    }

    // 3. 擦除旧代码
    mCommands->lispEraseCode();

    // 4. 写入 LispBM 代码到 VESC
    const int CHUNK_SIZE = 512;
    for (int i = 0; i < lispCode.size(); i += CHUNK_SIZE) {
        QByteArray chunk = lispCode.mid(i, qMin(CHUNK_SIZE, lispCode.size() - i));
        mCommands->lispWriteCode(i, chunk);
    }

    // 5. 写入 QML 代码到 VESC
    mCommands->qmlErase();
    for (int i = 0; i < qmlCode.size(); i += CHUNK_SIZE) {
        QByteArray chunk = qmlCode.mid(i, qMin(CHUNK_SIZE, qmlCode.size() - i));
        mCommands->qmlWrite(i, chunk);
    }

    emit installComplete();
    return true;
}
```

---

## 7. CodeLoader 类详解

### 7.1 完整类接口

```cpp
class CodeLoader : public QObject {
    Q_OBJECT

public:
    explicit CodeLoader(VescInterface *vescIf);

    // 固件上传
    bool uploadFirmware(const QString &filename);
    bool uploadFirmwareFromResource(const QString &resourcePath);
    void cancelUpload();

    // Bootloader 更新
    bool updateBootloader(const QString &filename);

    // SWD 编程
    bool swdConnect();
    bool swdEraseFlash();
    bool swdWriteFlash(const QByteArray &data, uint32_t address);
    bool swdVerify(const QByteArray &expected, uint32_t address);
    void swdReboot();
    void swdDisconnect();

    // ESP32 编程
    bool espConnect(const QString &port);
    bool espFlash(const QString &fwPath);

    // VESC Package
    bool installPackage(const QString &packagePath);
    QStringList listInstalledPackages();
    bool removePackage(const QString &name);

    // NRF 编程
    bool nrfConnect();
    bool nrfProgram(const QString &hexPath);

    // 状态
    bool isBusy() const;
    QString lastError() const;

signals:
    void uploadProgress(int percent);
    void uploadComplete();
    void uploadError(const QString &error);
    void statusUpdate(const QString &status);
    void operationComplete();
    void operationFailed(const QString &reason);

private:
    VescInterface *mVescIf;
    Commands *mCommands;
    bool mBusy;
    QString mLastError;

    // 文件解析
    bool parseIHex(const QByteArray &hexData, QByteArray &binary, uint32_t &baseAddr);
    bool parseElf(const QByteArray &elfData, QByteArray &binary);

    // 压缩/解压
    QByteArray compressLzo(const QByteArray &data);
    QByteArray decompressLzo(const QByteArray &data);
};
```

---

## 8. 安全与验证机制

### 8.1 完整性校验

```cpp
// 固件校验方法
enum VerificationMethod {
    VERIFY_CRC32,      // CRC32 校验
    VERIFY_MD5,        // MD5 哈希
    VERIFY_READBACK,   // 读回原始数据逐字节比对
    VERIFY_CHECKSUM,   // 简单校验和
};

bool verifyFirmware(VerificationMethod method, const QByteArray &written, uint32_t addr) {
    switch (method) {
    case VERIFY_CRC32:
        return verifyCRC32(written, addr);
    case VERIFY_MD5:
        return verifyMD5(written, addr);
    case VERIFY_READBACK:
        return verifyReadback(written, addr);
    default:
        return false;
    }
}

bool verifyReadback(const QByteArray &written, uint32_t addr) {
    QByteArray readback(written.size(), Qt::Uninitialized);
    if (!readFlash(addr, readback)) {
        return false;
    }
    return memcmp(written.constData(), readback.constData(), written.size()) == 0;
}
```

### 8.2 安全措施

| 措施 | 描述 |
|------|------|
| **固件签名验证** | VESC 固件可包含数字签名，Bootloader 在跳转前验证签名 |
| **写保护** | 关键 Flash 扇区（Bootloader）可设置写保护 |
| **看门狗** | 更新过程中启用看门狗，防止固件卡死 |
| **断电保护** | Bootloader 在擦除前确保有足够电力完成操作 |
| **版本检查** | 防止降级到不兼容的旧版本 |
| **硬件匹配检查** | 防止烧写不匹配硬件的固件 |

---

## 9. 故障恢复策略

### 9.1 变砖恢复流程

```
设备变砖（无法正常启动）
    │
    ├── 尝试 1: USB Bootloader 恢复
    │   ├── 断开电源和 USB
    │   ├── 等待 10 秒
    │   ├── 重新连接 USB
    │   ├── 打开 VESC Tool
    │   └── 如果设备出现在列表中 → 重新烧写固件
    │
    ├── 尝试 2: STM32 系统 Bootloader
    │   ├── 将 BOOT0 引脚拉高（通常通过跳线或按键）
    │   ├── 复位
    │   ├── 使用 STM32CubeProgrammer 通过 USB/UART 烧写
    │   └── 烧写后恢复 BOOT0 → GND
    │
    ├── 尝试 3: SWD 编程
    │   ├── 准备第二个 VESC（作为 SWD 编程器）
    │   ├── 连接 SWD 线缆（SWDIO, SWCLK, GND）
    │   ├── 为被编程设备供电
    │   ├── VESC Tool → SWD PROG → Connect
    │   ├── 选择固件 → Upload
    │   └── 断开 → 重启
    │
    └── 尝试 4: 物理更换
        └── MCU 物理损坏 → 更换芯片或整个板子
```

### 9.2 常见更新失败原因

| 错误 | 原因 | 解决 |
|------|------|------|
| "Cannot enter bootloader" | USB 通信问题 | 检查 USB 线缆和驱动 |
| "Erase timeout" | Flash 写保护 | 通过 SWD 解锁 |
| "Write verification failed" | Flash 物理损坏 | 检查 Flash 健康状态 |
| "Firmware too large" | 固件超过 APP 区域 | 使用正确硬件的固件 |
| "Hardware mismatch" | 固件不匹配硬件 | 选择正确的固件文件 |
| 更新后设备无响应 | Bootloader 损坏 | SWD 恢复 |

---

## 10. STM32G4 项目实现指南

### 10.1 固件更新架构建议

为 STM32G4_FOC_template 推荐的固件更新架构：

```
STM32G4 Flash 布局:
┌───────────────────────┐  0x08000000
│   Bootloader (16 KB)  │  - 串口/CAN 通信
│                       │  - 固件接收和写入
│                       │  - 固件完整性校验
│                       │  - 看门狗保护
├───────────────────────┤  0x08004000
│   Application         │  - FOC 主固件
│   (剩余 Flash 空间)    │  - 电机控制逻辑
│                       │  - 通信协议栈
├───────────────────────┤
│   Configuration       │  - 参数存储
│   (最后 2-4 KB)       │  - 校准数据
└───────────────────────┘
```

### 10.2 Bootloader 实现要点

```c
// STM32G4 Bootloader 核心逻辑框架
// file: bootloader.c

#define APP_START_ADDR      0x08004000
#define BOOTLOADER_TIMEOUT  5000  // 5 秒无通信则跳转到 APP

typedef enum {
    BL_CMD_PING = 0,               // 存活检测
    BL_CMD_ERASE_APP = 1,          // 擦除 APP
    BL_CMD_WRITE_DATA = 2,         // 写入数据块
    BL_CMD_VERIFY = 3,             // 校验
    BL_CMD_JUMP_TO_APP = 4,        // 跳转 APP
    BL_CMD_GET_VERSION = 5,        // 获取版本
    BL_CMD_GET_CHIP_ID = 6,        // 获取芯片 ID
    BL_CMD_ERASE_CONFIG = 7,       // 擦除配置区
    BL_CMD_WRITE_CONFIG = 8,       // 写入配置
} bl_command_t;

// Bootloader 主循环
void bootloader_main(void) {
    uint32_t timeout = systick_get_ms() + BOOTLOADER_TIMEOUT;
    bool stay_in_bootloader = is_boot_pin_asserted();

    // 初始化通信接口
    comm_init();  // USB CDC / UART / CAN

    while (1) {
        // 检查超时（无通信则自动跳转）
        if (!stay_in_bootloader &&
            comm_get_last_activity_ms() > BOOTLOADER_TIMEOUT) {
            jump_to_application(APP_START_ADDR);
        }

        // 处理接收到的命令
        if (comm_data_available()) {
            uint8_t cmd = comm_read_byte();
            timeout = systick_get_ms() + BOOTLOADER_TIMEOUT; // 重置超时

            switch (cmd) {
            case BL_CMD_PING:
                comm_send_byte(0x50);  // 'P' for Pong
                break;

            case BL_CMD_ERASE_APP:
                flash_erase_app();
                comm_send_byte(0x4F);  // 'O' for OK
                break;

            case BL_CMD_WRITE_DATA: {
                uint32_t addr = comm_read_uint32();
                uint16_t len = comm_read_uint16();
                uint8_t data[1024];
                comm_read_data(data, len);
                flash_write(addr, data, len);
                comm_send_byte(0x4F);
                break;
            }

            case BL_CMD_VERIFY: {
                uint32_t crc_received = comm_read_uint32();
                uint32_t crc_calc = crc32_app(APP_START_ADDR);
                comm_send_byte(crc_received == crc_calc ? 0x4F : 0x46);
                break;
            }

            case BL_CMD_JUMP_TO_APP:
                comm_send_byte(0x4F);
                comm_flush();
                HAL_Delay(100);
                jump_to_application(APP_START_ADDR);
                break;

            case BL_CMD_GET_VERSION:
                comm_send_uint16(BOOTLOADER_VERSION);
                break;

            case BL_CMD_GET_CHIP_ID:
                comm_send_uint32(DBGMCU->IDCODE);
                break;

            default:
                comm_send_byte(0x45);  // 'E' for Error
                break;
            }
        }
    }
}

// 跳转到应用程序
void jump_to_application(uint32_t app_addr) {
    // 禁用所有中断
    __disable_irq();

    // 复位所有外设
    HAL_DeInit();

    // 设置向量表
    SCB->VTOR = app_addr;

    // 设置堆栈指针
    uint32_t sp = *(volatile uint32_t*)app_addr;
    __set_MSP(sp);

    // 跳转到复位处理程序
    uint32_t reset_handler = *(volatile uint32_t*)(app_addr + 4);
    void (*app_reset)(void) = (void (*)(void))reset_handler;
    app_reset();

    // 不应该到达这里
    while (1);
}
```

### 10.3 上位机固件更新 UI 设计

```
┌──────────────────────────────────────────────────────┐
│          STM32G4 Firmware Update                      │
├──────────────────────────────────────────────────────┤
│                                                      │
│  Current Firmware: v1.0.0                            │
│  Hardware:         STM32G4xx                         │
│  Bootloader:       v1.0 (OK)                         │
│                                                      │
│  ┌──────────────────────────────────────────────┐    │
│  │  Select Firmware File:                       │    │
│  │  [D:\firmware\foc_g4_v1.1.0.bin] [Browse]   │    │
│  │                                              │    │
│  │  Firmware Info:                              │    │
│  │  Version:  1.1.0                             │    │
│  │  Hardware: STM32G4xx ✓                       │    │
│  │  Size:     78,432 bytes (OK, 15% of flash)   │    │
│  │  CRC32:    0xA1B2C3D4                        │    │
│  └──────────────────────────────────────────────┘    │
│                                                      │
│  Options:                                            │
│  ☑ Verify after write                                │
│  ☑ Backup configuration before update                │
│  ☐ Erase all (including configuration)               │
│                                                      │
│  ┌──────────────────────────────────────────────┐    │
│  │ Status: Ready                                │    │
│  │ Progress: [                    ] 0%          │    │
│  │ Log:                                         │    │
│  │ > 14:30:01 Connected to device               │    │
│  │ > 14:30:02 Entered bootloader mode           │    │
│  │ > 14:30:03 Erasing application area...       │    │
│  └──────────────────────────────────────────────┘    │
│                                                      │
│  [Update Firmware]  [Cancel]                         │
│                                                      │
│  ⚠ WARNING: Do not disconnect power during update!  │
│                                                      │
└──────────────────────────────────────────────────────┘
```

### 10.4 固件分发格式建议

为 STM32G4 项目推荐的固件分发格式：

```json
{
  "manifest": {
    "version": "1.1.0",
    "hardware": "STM32G4_FOC",
    "date": "2026-07-15",
    "description": "Added HFI support, improved current control",
    "min_bootloader": "1.0",
    "files": [
      {
        "name": "firmware.bin",
        "offset": "0x08004000",
        "size": 78432,
        "crc32": "0xA1B2C3D4"
      }
    ]
  }
}
```

---

## 附录 A: 芯片 ID 速查表

| 芯片 | IDCODE (low 12 bits) | SWD 驱动 | Flash 基址 | Flash 大小 |
|------|---------------------|----------|-----------|-----------|
| STM32F405/415 | 0x413 | STM32F40x | 0x08000000 | 1 MB |
| STM32F407/417 | 0x413 | STM32F40x | 0x08000000 | 1 MB |
| STM32F427/437 | 0x419 | STM32F40x | 0x08000000 | 2 MB |
| STM32G431/441 | 0x468 | STM32G4xx | 0x08000000 | 128 KB |
| STM32G471 | 0x469 | STM32G4xx | 0x08000000 | 512 KB |
| STM32G474 | 0x469 | STM32G4xx | 0x08000000 | 512 KB |
| STM32G491 | 0x479 | STM32G4xx | 0x08000000 | 512 KB |
| STM32H743/753 | 0x450 | STM32H7xx | 0x08000000 | 2 MB |
| nRF51822 | 0x001D-0x0138 | Nordic nRF51 | 0x00000000 | 256 KB |

## 附录 B: Bootloader 命令快速参考

| 命令 | ID | 方向 | 参数 | 响应 |
|------|----|------|------|------|
| PING | 0 | PC→BL | 无 | 0x50 |
| ERASE_APP | 1 | PC→BL | 无 | 0x4F/0x46 |
| WRITE_DATA | 2 | PC→BL | addr(u32) + len(u16) + data | 0x4F/0x46 |
| VERIFY | 3 | PC→BL | crc32(u32) | 0x4F/0x46 |
| JUMP_TO_APP | 4 | PC→BL | 无 | 0x4F (then reboot) |
| GET_VERSION | 5 | PC→BL | 无 | version(u16) |
| GET_CHIP_ID | 6 | PC→BL | 无 | idcode(u32) |
| ERASE_CONFIG | 7 | PC→BL | 无 | 0x4F |

---

> **下一文档**：[11_VESC_Scripting_and_Extension_System.md](11_VESC_Scripting_and_Extension_System.md) — 脚本与扩展系统

---

*文档版本: v1.0 | 最后更新: 2026-07-15 | 作者: BearKing*
