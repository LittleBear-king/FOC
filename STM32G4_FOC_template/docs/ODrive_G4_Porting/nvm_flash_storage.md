# STM32G4 NVM Flash Storage

本文档说明当前 ODrive G4 移植工程中的非易失参数保存机制。

## 1. 结论

当前工程已经使用 STM32G431 片内 Flash 的最后 16 KiB 作为 NVM 参数区。

代码入口：

```text
Odriver/Port/Storage/nvm_g4_flash.c
Odriver/MotorControl/nvm_config.hpp
Odriver/Port/Application/product_main.cpp
```

链接脚本：

```text
STM32G431XX_FLASH.ld
```

配置宏：

```text
Odriver/Port/Configuration/odrive_g4_config.h
```

## 2. Flash 布局

STM32G431CB 内部 Flash 总大小是 128 KiB：

```text
0x08000000 .. 0x0801FFFF
```

当前链接脚本只给固件镜像使用前 112 KiB：

```text
FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 112K
```

因此最后 16 KiB 被留给 NVM：

```text
0x0801C000 .. 0x0801FFFF
```

NVM 把这 16 KiB 分成两个 slot：

```text
Slot 0: 0x0801C000 .. 0x0801DFFF, 8 KiB
Slot 1: 0x0801E000 .. 0x0801FFFF, 8 KiB
```

每个 slot 的前 32 字节是头部，后面是 payload：

```text
header  : 32 bytes
payload : 8192 - 32 = 8160 bytes
```

所以当前最大可保存配置长度是：

```text
8160 bytes
```

ODrive 的 `ConfigManager` 会在 payload 尾部额外写 CRC16。

## 3. 配置宏

在 `Odriver/Port/Configuration/odrive_g4_config.h` 中：

```c
#define ODRIVE_G4_FLASH_TOTAL_SIZE_BYTES        (128UL * 1024UL)
#define ODRIVE_G4_NVM_RESERVED_SIZE_BYTES       (16UL * 1024UL)
#define ODRIVE_G4_NVM_SLOT_COUNT                2UL
#define ODRIVE_G4_NVM_FORMAT_VERSION            1UL
```

这些宏必须和链接脚本保持一致。

如果以后要加入 bootloader，需要重新规划：

```text
bootloader 区
application 区
NVM 区
```

不能只改 C 代码里的地址。

## 4. Slot 头部格式

每个 slot 的头部是：

```c
typedef struct {
    uint32_t version;
    uint32_t sequence;
    uint32_t length;
    uint32_t reserved0;
    uint64_t reserved1;
    uint64_t magic;
} nvm_slot_header_t;
```

字段含义：

```text
version  : NVM 格式版本
sequence : 保存序号，越大越新
length   : payload 有效长度
magic    : 最后写入的有效标记
```

`magic` 是最后写入的。这样如果保存过程中掉电，新 slot 没有 magic，就不会被认为有效，系统会继续使用旧 slot。

## 5. 启动读取流程

启动时在 `main.cpp` 中执行：

```cpp
bool success = config_manager.start_load()
        && config_read_all()
        && config_manager.finish_load(&config_size)
        && config_apply_all();
```

流程：

```text
NVM_init()
    ↓
检查两个 slot
    ↓
选择 sequence 最大且 magic 正确的 slot
    ↓
ConfigManager 按固定顺序读取所有配置结构体
    ↓
校验 CRC16
    ↓
成功则应用配置
    ↓
失败则使用默认配置
```

如果没有保存过参数，读取会失败，然后走默认配置。这是正常现象。

## 6. 保存流程

保存入口：

```cpp
bool ODrive::save_configuration(void)
```

ASCII 协议入口：

```text
s
```

Fibre/ODrive endpoint：

```text
odrv.save_configuration()
```

保存流程：

```text
检查电机是否 armed
    ↓
如果电机正在输出，拒绝保存
    ↓
ConfigManager 第一遍 write：计算总长度和 CRC
    ↓
NVM_start_write(length)
    ↓
擦除另一个 slot
    ↓
写 header，不写 magic
    ↓
ConfigManager 第二遍 write：写入所有配置结构体
    ↓
写 CRC16
    ↓
NVM_commit()
    ↓
写 magic，让新 slot 生效
    ↓
系统复位
```

保存后复位是故意保留的，因为 Flash 擦写会阻塞 CPU，可能导致控制中断丢失。参数保存应该在电机空闲时执行。

## 7. 擦除流程

擦除入口：

```cpp
void ODrive::erase_configuration(void)
```

ASCII 协议入口：

```text
e
```

Fibre/ODrive endpoint：

```text
odrv.erase_configuration()
```

擦除会擦掉两个 NVM slot，然后系统复位。复位后因为没有有效 slot，系统会回到默认配置。

## 8. 上板测试步骤

### 8.1 第一次启动

烧录固件后启动。

预期：

```text
NVM 没有有效配置
系统使用 config_clear_all() 中的默认值
odrv.user_config_loaded_ = 0
```

### 8.2 修改一个参数

例如通过 ASCII 或调试器修改一个容易观察的参数：

```text
axis0.controller.config.vel_limit
```

或者修改你正在调的电机参数。

### 8.3 保存

确保电机不在闭环输出，不在开环输出。

ASCII 发送：

```text
s
```

也可以不用 ASCII，只用调试器 Watch 改变量：

```text
odrv_dbg_nvm_save_request = 1
```

预期：

```text
保存成功
系统自动复位
```

### 8.4 复位后检查

复位后重新读取刚才修改的参数。

预期：

```text
参数保持为保存前的值
odrv.user_config_loaded_ > 0
```

### 8.5 擦除

ASCII 发送：

```text
e
```

也可以不用 ASCII，只用调试器 Watch 改变量：

```text
odrv_dbg_nvm_erase_request = 1
```

预期：

```text
两个 NVM slot 被擦除
系统自动复位
参数恢复默认值
odrv.user_config_loaded_ = 0
```

## 9. 安全注意事项

不要在电机 armed 时保存参数。

原因：

```text
Flash erase/program 会阻塞 CPU
电流环、编码器采样、PWM 更新可能错过时序
```

当前 `save_configuration()` 已经检查：

```cpp
axis.motor_.is_armed_
```

如果任意轴正在输出，则返回 false。

调试变量触发保存/擦除时也会先检查 `axis.motor_.is_armed_`。如果电机正在输出，不会执行 Flash 操作，并且：

```text
odrv_dbg_nvm_last_result = 2
```

调试变量含义：

```text
odrv_dbg_nvm_save_request  = 1  请求保存配置
odrv_dbg_nvm_erase_request = 1  请求擦除配置
odrv_dbg_nvm_busy              正在执行 NVM 操作
odrv_dbg_nvm_last_command      1=save, 2=erase
odrv_dbg_nvm_last_result       0=none, 1=save resetting, 2=rejected armed, 3=save failed, 4=erase resetting
```

## 10. 和 CANopen 的关系

CANopen 后续会用到标准对象：

```text
0x1010 Store Parameters
0x1011 Restore Default Parameters
```

它们最终应该映射到：

```text
odrv.save_configuration()
odrv.erase_configuration()
```

所以先完成 ODrive 自己的 NVM，是移植 CANopen 之前必须补齐的一步。

## 11. 当前限制

当前 NVM 仍然是整块配置保存，不是按对象增量保存。

也就是说，每次 `save_configuration()` 都会保存：

```text
odrv.config_
can_.config_
encoder config
controller config
trap trajectory config
endstop config
brake config
motor config
thermistor config
axis config
CRC16
```

这和 ODrive 原始 `ConfigManager` 的使用方式一致。

## 12. 故障判断

如果保存后参数没有恢复，优先检查：

```text
1. 保存时电机是否 armed
2. save_configuration() 返回值是否为 true
3. 链接脚本 FLASH 是否仍然是 112K
4. ODRIVE_G4_NVM_RESERVED_SIZE_BYTES 是否仍然是 16K
5. 芯片实际 Flash 是否是 128K
6. 调试器下载时是否擦除了整片 Flash
```

特别注意最后一点：如果下载器设置为 full chip erase，每次烧录都会擦掉 NVM 区。调试 NVM 时应使用只擦应用区或 sector erase 的下载方式。
