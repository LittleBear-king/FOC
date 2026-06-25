# E13 — Flash-NVM 参数持久化工程精读

> **文档目标**：深入解析 FOC 控制器中参数非易失存储的完整工程方案——双页 Ping-pong 结构的磨损均衡、CRC-32/CRC-16 的软件实现与性能对比、版本号驱动的参数迁移策略、双缓冲原子交换的掉电安全保证、以及出厂参数表的恢复与工厂复位机制。
> **精读对象**：ODrive nvm.c / VESC flash_helper.c / MCSDK EEPROM Emulation
> **对照固件**：`STM32G4_FOC_template/App/FOC/NVM/Src/foc_nvm.c`、`App/FOC/Inc/foc_nvm.h`、`App/Common/Src/common_crc.c`
> **目标 MCU**：STM32G431 (128KB Flash, 2KB 页)

---

## 目录

- [1. 嵌入式 NVM 存储的工程约束](#1-嵌入式-nvm-存储的工程约束)
- [2. 版本管理与迁移路径](#2-版本管理与迁移路径)
- [3. CRC 校验：CRC-32 与 CRC-16 的工程实现](#3-crc-校验crc-32-与-crc-16-的工程实现)
- [4. 磨损均衡：Ping-pong 双块与日志结构](#4-磨损均衡ping-pong-双块与日志结构)
- [5. 掉电安全：双缓冲原子交换](#5-掉电安全双缓冲原子交换)
- [6. 出厂参数与工厂复位](#6-出厂参数与工厂复位)
- [7. 自对照：foc_nvm.c 逐行解读](#7-自对照foc_nvmc-逐行解读)
- [8. 四大项目 NVM 对比表](#8-四大项目-nvm-对比表)
- [9. 工程调参指南](#9-工程调参指南)
- [10. 失效模式与故障排查](#10-失效模式与故障排查)
- [11. 独立可运行验证代码](#11-独立可运行验证代码)
- [12. 下一篇预告](#12-下一篇预告)

---

## 1. 嵌入式 NVM 存储的工程约束

### 1.1 Flash 存储的物理特点

STM32G4 的内置 Flash 有如下关键特性：

```
Flash 特性:
  - 地址范围: 0x08000000 开始
  - 页大小: 2KB (部分型号)
  - 擦除寿命: 1000 次 (数据手册典型值 100k cycles，保守估计 10k)
  - 编程单位: 半字 (16-bit) 或 字 (32-bit)
  - 擦除操作: 按页擦除 (整页变为 0xFF)
  - 编程操作: 只能将 1 改为 0 (不能直接写 0→1)
  - 读取: 任意字节地址 (等待周期取决于时钟)
```

**关键约束**：

```
1. 擦除寿命有限: 
   如果每 1 秒保存一次参数，2KB 页的寿命 (10k cycles) = ~3 小时
   所以必须采用磨损均衡，将写入分布到多个页
  
2. 擦除是整页的:
   不能只擦除一个字节，修改一个参数也要整页擦除再写
  
3. 编程不能翻转 0→1:
   写之前必须先擦除 (整页变 0xFF)，然后才能写数据 (将需要的位清 0)
   
4. Flash 操作可能阻塞 CPU:
   擦除一页可能需要 10-20ms，这段期间中断被延迟
   必须在掉电保护逻辑中考虑这个延迟
```

### 1.2 参数存储的可靠性需求

| 需求 | 说明 | 工程实现 |
|------|------|---------|
| 完整性校验 | 检测数据是否损坏 | CRC-32 校验 |
| 版本兼容 | 固件升级后参数格式变化 | 版本号 + 迁移函数 |
| 磨损均衡 | 延长 Flash 寿命 | 双页 Ping-pong 轮换 |
| 掉电安全 | 参数写一半时掉电不丢失数据 | 双缓冲 + 原子序列提交 |
| 出厂恢复 | 恢复到已知正常状态 | 独立出厂页 |

---

## 2. 版本管理与迁移路径

### 2.1 版本字段设计

自研固件在 `foc_nvm.h` 中定义版本号（第 32 行）：

```c
#define FOC_NVM_VERSION_CURRENT 2U  /**< Current parameter layout version. */
```

每个参数块在 Flash 中的 header 包含 version 字段：

```c
typedef struct
{
    uint32_t magic;       /**< FOC_NVM_MAGIC = 0x464F434B ("FOCK"). */
    uint32_t version;     /**< Parameter layout version. */
    uint32_t data_size;   /**< sizeof(foc_motor_config_t) when written. */
    uint32_t crc32;       /**< CRC-32 of the config data that follows. */
    uint32_t sequence;    /**< Monotonic commit counter for active-page selection. */
} foc_nvm_header_t;
```

### 2.2 迁移函数

`foc_nvm.c` 的第 239-258 行实现版本迁移：

```c
static bool nvm_migrate(foc_motor_config_t *config, uint32_t version)
{
    (void)config;

    /* Forward-version protection: refuse to load data from a newer firmware. */
    if (version > FOC_NVM_VERSION_CURRENT)
        return false;

    /* No migrations needed yet — V1 is the initial layout.
     *
     * When V2 adds a field, add migration here:
     *
     *   if (version < 2U)
     *   {
     *       config->new_field = DEFAULT_VALUE;
     *   }
     */

    return true;
}
```

**迁移策略分析**：

```c
// 迁移函数的设计模式:

// V1 → V2 迁移示例 (假设 V2 增加了 current_limit 和 observer_gain)
// 版本变更: foc_motor_config_t 结构体新增了字段

case nvm_migrate_V1_to_V2:
    // 1. 检查 header 中的 version 字段
    // 2. 如果是 V1，手动填充 V2 新增字段的默认值
    // 3. (可选) 从 V1 字段推导 V2 字段
    
// V2 → V3 迁移示例:
case nvm_migrate_V2_to_V3:
    // 结构调整、单位变更、参数拆分
```

**前向兼容保护**：

```c
// 如果固件版本 < 存储版本 → 拒绝加载
// 这防止了"降级固件 + 新版参数"的不兼容情况
if (version > FOC_NVM_VERSION_CURRENT)
    return false;
```

**向后兼容策略**：

```c
// 如果固件版本 > 存储版本 → 执行迁移
// 迁移是按需执行的（支持跨版本直接迁移）:
//   V1 → V3: 依次执行 V1→V2 和 V2→V3 的迁移步骤
```

### 2.3 ODrive 的版本管理

ODrive 使用类似但更简单的版本管理：

```c
// ODrive config 版本检查 (nvm.c 简化)
// ODrive 不支持版本迁移——如果版本不匹配，直接使用默认值

bool nvm_load_config(void) {
    uint32_t stored_version = read_config_version();
    
    if (stored_version != CONFIG_VERSION_CURRENT) {
        // 版本不匹配 → 覆盖为默认值
        config = get_default_config();
        nvm_save_config();  // 将默认值写入 Flash
        return false;       // 返回"未找到有效配置"
    }
    
    // CRC 检查
    if (!verify_config_crc()) {
        config = get_default_config();
        nvm_save_config();
        return false;
    }
    
    return true;
}
```

### 2.4 VESC 的版本管理

VESC 使用在 Flash 中存储一个"魔术字 + 版本"的组合：

```c
// VESC Flash 存储 (flash_helper.c 简化)
// VESC 的存储格式: (魔术字, 版本, 数据长度, CRC32, 数据)

#define FLASH_MAGIC        0x56455343  // "VESC"
#define FLASH_VERSION      5

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t length;
    uint32_t crc;
    uint8_t  data[];  // flexible array
} flash_page_header_t;
```

### 2.5 MCSDK EEPROM 模拟

MCSDK 不完全依赖 Flash 直接存储，而是使用 STM32G4 的 EEPROM 模拟（EEPROM Emulation）：

```c
// MCSDK EEPROM Emulation 原理:
// 使用两页 Flash 模拟 EEPROM 行为
// 对用户来说，接口就像 I2C EEPROM 一样:
//   - EE_Init()
//   - EE_ReadVariable(addr, &value)
//   - EE_WriteVariable(addr, value)

// 特点:
//   - 按"变量 ID"寻址，不是按 Flash 地址
//   - 内部自动管理磨损均衡
//   - 掉电保护由底层保证
//   - 但速度比直接 Flash 慢 (需要搜索变量 ID)
```

---

## 3. CRC 校验：CRC-32 与 CRC-16 的工程实现

### 3.1 CRC 的物理意义

CRC (循环冗余校验) 通过多项式除法生成校验值：

```
CRC-32 (Ethernet/PKZIP):
  多项式: 0x04C11DB7 (正常) / 0xEDB88320 (反射)
  
  校验向量: CRC32("123456789") = 0xCBF43926

CRC-16 (CCITT):
  多项式: 0x1021 (正常) / 0x8408 (反射)
  
  校验向量: CRC16("123456789") = 0x31C3
```

### 3.2 自研固件的 CRC-32 实现

`common_crc.c` 第 12-32 行实现了一个逐位（bit-by-bit）CRC-32：

```c
uint32_t common_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    size_t i;

    for (i = 0U; i < len; ++i)
    {
        int bit;
        crc ^= (uint32_t)data[i];

        for (bit = 0; bit < 8; ++bit)  // 每字节 8 位
        {
            if (crc & 1UL)
                crc = (crc >> 1U) ^ 0xEDB88320UL;  // 反射多项式
            else
                crc = (crc >> 1U);
        }
    }

    return crc ^ 0xFFFFFFFFUL;
}
```

**逐位 CRC 的性能分析**：

```
计算开销:
  每字节: 8 次移位 + 8 次条件异或
  对于 sizeof(foc_motor_config_t) ≈ 200 字节:
    = 200 × 8 = 1600 次循环迭代
  
  在 170MHz STM32G4 上: ~5-10µs
  这通常在控制中断之外执行，因此是可接受的
  
  CRC-32 的冲突概率:
  对于 200 字节数据，冲突概率 < 2^-32 ≈ 2.3 × 10^-10
```

### 3.3 查表法 CRC-32 优化

如果逐位 CRC 的执行时间不可接受，可以用查表法优化：

```c
// 查表法 CRC-32 (预计算 256 项表)

static const uint32_t crc32_table[256] = {
    0x00000000, 0x77073096, 0xEE0E612C, 0x990951BA,
    0x076DC419, 0x706AF48F, 0xE963A535, 0x9E6495A3,
    // ... 中间 248 项省略 ...
    0xB40BBE37, 0xC30C8EA1, 0x5A05DF1B, 0x2D02EF8D,
};

uint32_t crc32_table_lookup(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    size_t i;

    for (i = 0; i < len; i++) {
        uint8_t index = (crc ^ data[i]) & 0xFF;
        crc = (crc >> 8) ^ crc32_table[index];
    }

    return crc ^ 0xFFFFFFFFUL;
}

// 查表法每字节: 1 次查找 + 1 次移位 + 1 次异或
// 比逐位法快约 8 倍 (因为一次性处理 8 位)
// 代价: 1024 字节 ROM 表占用
```

### 3.4 CRC-16 CCITT 实现

```c
// CRC-16 CCITT (查表法)
// 多项式: x^16 + x^12 + x^5 + 1 = 0x1021 (正常) / 0x8408 (反射)

static const uint16_t crc16_table[256] = {
    0x0000, 0xC0C1, 0xC181, 0x0140, 0xC301, 0x03C0, 0x0280, 0xC241,
    // ... 中间 248 项省略 ...
};

uint16_t crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    size_t i;

    for (i = 0; i < len; i++) {
        uint8_t index = (crc ^ data[i]) & 0xFF;
        crc = (crc >> 8) ^ crc16_table[index];
    }

    return crc ^ 0xFFFF;
}

// CRC-16 的冲突概率: 2^-16 ≈ 1.5 × 10^-5
// 对于 200 字节参数块，CRC-16 的冲突概率较高
// 因此实际工程中推荐使用 CRC-32
```

### 3.5 CRC 对比表

| 特性 | CRC-32 (Ethernet) | CRC-16 (CCITT) | 简单的累加和 |
|------|------------------|---------------|------------|
| 校验值长度 | 4 字节 | 2 字节 | 1-2 字节 |
| 冲突概率 (200B) | 2.3×10⁻¹⁰ | 1.5×10⁻⁵ | ~0.4% |
| 逐位法速度 | 5-10µs (G4@170MHz) | 2-5µs | <1µs |
| 查表法速度 | 1-2µs | <1µs | <1µs |
| 成品校验向量 | 0xCBF43926 | 0x31C3 | N/A |
| 推荐场景 | 参数持久化 | 通信帧校验 | 非关键校验 |

---

## 4. 磨损均衡：Ping-pong 双块与日志结构

### 4.1 Ping-pong 双块原理

自研固件使用两页活跃页（active pages）+ 一页出厂页（factory page）的架构：

```
Flash NVM 区域布局:
┌─────────────────────────────────┐
│  Page 0 (Active 1)              │  ← 当前有效参数
│  Header: magic, ver, crc, seq   │
│  Data: foc_motor_config_t       │
├─────────────────────────────────┤
│  Page 1 (Active 2)              │  ← 上一次有效参数 (或空白)
│  Header: magic, ver, crc, seq   │
│  Data: foc_motor_config_t       │
├─────────────────────────────────┤
│  Page 2 (Factory)               │  ← 出厂参数 (只写一次)
│  Header: magic, ver, crc, seq   │
│  Data: foc_motor_config_t       │
└─────────────────────────────────┘
```

**Ping-pong 写入流程**：

```
Save #1:  写入 Page 0 (seq=1)  →  Page 0 有效
Save #2:  写入 Page 1 (seq=2)  →  Page 1 有效 (最新)
Save #3:  擦除 Page 0, 写入 Page 0 (seq=3) →  Page 0 有效
Save #4:  擦除 Page 1, 写入 Page 1 (seq=4) →  Page 1 有效
...
```

**磨损均衡效果**：

```c
// 闪存寿命计算
// 假设:
//   保存间隔: 每 5 分钟保存一次
//   双页磨损均衡: 写入分布到 2 页
//   每页擦写寿命: 10,000 次

// 单页方案:
//   寿命 = 10000 × 5min / (60 × 24 × 365) = 0.095 年 ≈ 35 天

// 双页方案:
//   寿命 = 2 × 10000 × 5min / ... = 0.19 年 ≈ 70 天

// 实际上参数保存频率远低于 5 分钟
// 如果是"应用层修改后才保存": 每天 10 次
//   寿命 = 2 × 10000 / (10 × 365) = 5.5 年
```

### 4.2 在自研固件中的实现

`foc_nvm.c` 的 `foc_nvm_save()` 函数（第 299-335 行）：

```c
bool foc_nvm_save(const foc_motor_config_t *config)
{
    // 读取两页的 header，判断哪个是当前活跃页
    valid0 = nvm_read_page(page0_addr(), &hdr0, NULL);
    valid1 = nvm_read_page(page1_addr(), &hdr1, NULL);

    // 选择"不活跃"的那一页来写入
    if (valid0 && valid1)
        // 两页都有效 → 写入 sequence 较小的一页
        target_page = (hdr1.sequence >= hdr0.sequence) ? page0_addr() : page1_addr();
        next_sequence = max(hdr0.sequence, hdr1.sequence) + 1;
    else if (valid0)
        target_page = page1_addr();  // Page 1 无效 → 写 Page 1
        next_sequence = hdr0.sequence + 1;
    else if (valid1)
        target_page = page0_addr();
        next_sequence = hdr1.sequence + 1;
    else
        target_page = page0_addr();  // 两页空白 → 从 Page 0 开始
        next_sequence = 1;

    // 写入目标页
    return nvm_write_page(target_page, config, next_sequence);
}
```

**加载时的选择逻辑**（`foc_nvm_load()` 第 262-295 行）：

```c
bool foc_nvm_load(foc_motor_config_t *config)
{
    // 读取两页的 header
    valid0 = nvm_read_page(page0_addr(), &hdr0, NULL);
    valid1 = nvm_read_page(page1_addr(), &hdr1, NULL);

    if (!valid0 && !valid1) return false;  // 没有有效参数

    // 选择 sequence 最大的页 (最新写入的)
    if (valid0 && valid1)
        best_page = (hdr1.sequence >= hdr0.sequence) ? page1_addr() : page0_addr();
    else if (valid0)
        best_page = page0_addr();
    else
        best_page = page1_addr();

    // 读取数据并执行迁移
    nvm_read_page(best_page, &best_hdr, config);
    nvm_migrate(config, best_hdr.version);
    return true;
}
```

### 4.3 日志结构模式

对于更频繁的保存（如伺服驱动器每 100ms 保存位置），Ping-pong 双页可能不够，需要日志结构（log-structured）存储：

```
Log-structured NVM:
┌─────┬─────┬─────┬─────┬─────┬─────┬─────┬─────┐
│ L0  │ L1  │ L2  │ L3  │ L4  │ ... │ Ln  │ GC  │
└─────┴─────┴─────┴─────┴─────┴─────┴─────┴─────┘
  ↑                          ↑        ↑
  最新记录                   旧记录    垃圾回收后

每次写入只追加一条日志，不擦除整页
当区域快满时，触发垃圾回收 (GC):
  1. 读取所有有效记录
  2. 擦除整个区域
  3. 只写回有效记录

优点: 写入次数 = 擦除次数 × 记录数/页
缺点: 实现复杂，需要 GC 调度
```

自研固件暂时不需要日志结构——参数保存频率低（每次配置变化才保存），Ping-pong 足够了。

### 4.4 ODrive 的 NVM 结构

ODrive 使用更简单的单块结构：

```c
// ODrive 的 NVM 实现 (nvm.c 简化)

// ODrive 在 Flash 中只使用一个区域:
// 有四个 "配置槽位" (config slot)，但其中只有 1 个是"当前使用"的
// 每次保存写入新的槽位，增加 slot_index

#define NVM_SLOT_COUNT 4

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t crc;
    uint8_t  data[CONFIG_SIZE];
} __attribute__((packed)) nvm_slot_t;

nvm_slot_t* find_best_slot() {
    // 扫描 4 个槽位，选择:
    // 1. magic 正确
    // 2. CRC 正确
    // 3. 如果多个槽位都有效，选择 index 最大的
    for (int i = 0; i < NVM_SLOT_COUNT; i++) {
        if (slots[i].magic == NVM_MAGIC &&
            crc32(slots[i].data) == slots[i].crc) {
            best = i;
        }
    }
    return &slots[best];
}
```

### 4.5 VESC NVM 实现

VESC 使用 STM32F405 的 Flash，采用双页模式（与自研类似）：

```c
// VESC Flash 存储 (flash_helper.c 简化)
// VESC 在启动时扫描全部 Flash 空间寻找有效配置块

#define FLASH_PAGE_SIZE       2048
#define FLASH_START_ADDR     0x08000000
#define FLASH_CONFIG_PAGES   2  // 双页

static uint32_t find_active_page(void) {
    uint32_t pages[2] = {CONFIG_PAGE_0, CONFIG_PAGE_1};
    uint32_t best_seq = 0;
    uint32_t best_page = 0;
    
    for (int i = 0; i < 2; i++) {
        uint32_t seq = read_page_sequence(pages[i]);
        if (seq > best_seq) {
            best_seq = seq;
            best_page = pages[i];
        }
    }
    return best_page;
}
```

---

## 5. 掉电安全：双缓冲原子交换

### 5.1 问题定义

参数保存过程中如果发生掉电，会出现"部分写入"状态：

```
不安全场景:
  1. 擦除 Page 0 完成 (Page 0 全是 0xFF)
  2. 写入 header 完成 (10 字节已写)
  3. 写入数据中途... → 掉电!
  
  结果: Page 0 既不完整也没有 CRC 匹配，Page 1 仍有效
  下次启动: foc_nvm_load 会选择 Page 1 (因为 Page 0 CRC 失败)
  
  虽然是安全的(数据不会丢)，但需要注意:
    - 擦除 + 写入总时间 ≈ 20ms
    - 如果在写入 header 之后、数据完成之前掉电
    - Page 0 的 CRC 不匹配 → 自动回退到 Page 1
```

**关键安全假设**：写入过程是"追加式"的——先擦除，再写 header，再写数据。如果中途掉电，CRC 检查失败，自动选择另一页。

### 5.2 原子交换的实现

自研固件通过 sequence 字段实现原子提交：

```c
// 原子提交序列:

// 1. 擦除目标页 (整页变为 0xFF)
//    ── 如果在此步骤掉电: 目标页 CRC 失败, 源页仍有效

// 2. 写入 header (magic + version + data_size + crc32 + sequence)
//    ── 如果在此步骤掉电: header 的 CRC 对不上, 或 magic 不对
//    ── nvm_read_page() 返回 false

// 3. 写入数据 (foc_motor_config_t)
//    ── 如果在此步骤掉电: header 的 CRC 与数据 CRC 不匹配
//    ── nvm_read_page() 返回 false

// 4. 写入完成: 新页的有效 sequence > 旧页
//    ── foc_nvm_load() 选择新页

// 在任何步骤掉电 → 旧页仍然有效
```

**写后读验证**（`nvm_write_page` 第 213-222 行）：

```c
// 写完后立即验证
{
    foc_nvm_header_t verify_hdr;
    foc_motor_config_t verify_cfg;
    if (!nvm_read_page(page_addr, &verify_hdr, &verify_cfg))
        return false;
    if (verify_hdr.sequence != sequence)
        return false;
    if (memcmp(&verify_cfg, config, config_size) != 0)
        return false;
}
return true;
```

### 5.3 MCSDK 的掉电保护

MCSDK 的 EEPROM 模拟层提供更强的掉电保证：

```c
// MCSDK EEPROM Emulation 掉电安全机制:

// 1. 双页结构 (类似 Ping-pong)
// 2. 每页内部包含一个"有效标记" + "传输标记"
// 3. 写入流程:
//    a. 在新页中写入数据
//    b. 设置"传输标记"
//    c. 擦除旧页的"有效标记"
//    d. 设置新页的"有效标记"
//
// 关键: 在步骤 a-c 的任何时刻掉电
//   (a) 写入时: 新旧页都完好 → 选择旧页
//   (b) 已写新数据: 传输标记已设置 → 恢复时可完成
//   (c) 擦除旧页标记后: 新页有效 → 正常选择新页
```

---

## 6. 出厂参数与工厂复位

### 6.1 出厂参数页

自研固件在双活跃页之外，保留一个独立出厂页：

```c
// foc_nvm.h 第 29-31 行
#define FOC_NVM_MAGIC          0x464F434BUL  /**< "FOCK" — parameter block magic. */
#define FOC_NVM_HEADER_SIZE    20U           /**< Header size in bytes. */
#define FOC_NVM_VERSION_CURRENT 2U           /**< Current parameter layout version. */
```

出厂页地址（第 27-30 行）：

```c
static uint32_t factory_addr(void)
{
    return g_nvm_port.start_addr + (2U * g_nvm_port.page_size);
}
```

**出厂参数的管理**：

```c
// foc_nvm.c 第 339-374 行

// 写入出厂参数 (在生产线编程时调用):
bool foc_nvm_write_factory(const foc_motor_config_t *config)
{
    if (!g_initialised || config == NULL) return false;
    return nvm_write_page(factory_addr(), config, 0U);
}

// 从出厂页恢复:
bool foc_nvm_restore_factory(foc_motor_config_t *config)
{
    if (!nvm_read_page(factory_addr(), &factory_hdr, config))
        return false;
    
    // 验证数据非零
    const uint8_t *bytes = (const uint8_t *)config;
    bool all_zero = true;
    for (i = 0; i < config_size; ++i)
        if (bytes[i] != 0U) { all_zero = false; break; }
    if (all_zero) return false;

    // 恢复为活跃参数 (自动写入活跃页)
    return foc_nvm_save(config);
}
```

### 6.2 工厂复位触发

工厂复位可以通过多种方式触发：

```c
// 工厂复位触发方式:

// 1. 软件命令:
void foc_motor_factory_reset(foc_motor_t *motor) {
    foc_motor_config_t factory_config;
    if (foc_nvm_restore_factory(&factory_config)) {
        // 重新初始化电机成出厂状态
        foc_motor_init(motor, &motor->port);
    }
}

// 2. 硬件触发 (在启动时检测特定 GPIO):
void check_factory_reset_pin(void) {
    if (HAL_GPIO_ReadPin(BOOT_PIN_Port, BOOT_PIN_Pin) == GPIO_PIN_RESET) {
        // 按住 BOOT 按钮 + 上电 → 恢复出厂参数
        foc_nvm_erase_all();          // 清除所有参数
        foc_motor_config_t defaults;
        foc_parameters_load_defaults(&defaults);  // 编译期默认值
        foc_nvm_save(&defaults);      // 写入活跃页
    }
}

// 3. 通信命令:
// 通过 CANopen SDO 写入某制造商特定对象触发
```

### 6.3 `foc_nvm_erase_all()` —— 全擦除

```c
// foc_nvm.c 第 377-392 行
bool foc_nvm_erase_all(void)
{
    if (!g_initialised) return false;
    if (!nvm_erase_page(page0_addr())) return false;
    if (!nvm_erase_page(page1_addr())) return false;
    if (!nvm_erase_page(factory_addr())) return false;
    return true;
}

// 擦除后: 三页都是 0xFF
// 下次 foc_nvm_load() 返回 false → 调用方应使用编译期默认值
// 下次 foc_nvm_save() 从 sequence=1, page0 开始
```

---

## 7. 自对照：foc_nvm.c 逐行解读

### 7.1 模块架构

```
foc_nvm.c (393 行)
├── 内部状态 (14-18)
├── 地址辅助函数 (20-31)
├── 初始化 (34-53)
├── 低级 Flash 操作 (55-122)
│   ├── nvm_read()
│   ├── nvm_erase_page()
│   ├── nvm_write_words()
│   └── nvm_write_bytes_padded()
├── 页读写 (124-225)
│   ├── nvm_read_page()
│   └── nvm_write_page()
├── 版本迁移 (227-258)
├── 公共 API (260-392)
│   ├── foc_nvm_load()
│   ├── foc_nvm_save()
│   ├── foc_nvm_write_factory()
│   ├── foc_nvm_restore_factory()
│   └── foc_nvm_erase_all()
└── 写后读验证 (213-222)
```

### 7.2 初始化的防御性检查（第 34-53 行）

```c
void foc_nvm_init(const foc_nvm_port_t *port)
{
    memset(&g_nvm_port, 0, sizeof(g_nvm_port));
    g_initialised = false;

    if (port == NULL ||
        port->unlock == NULL ||
        port->lock == NULL ||
        port->erase_page == NULL ||
        port->write_word == NULL ||
        port->read == NULL ||
        port->page_size < (FOC_NVM_HEADER_SIZE + sizeof(foc_motor_config_t)) ||
        port->total_size < (3U * port->page_size))
    {
        return;  // 初始化失败，所有 API 返回 false
    }

    g_nvm_port = *port;
    g_initialised = true;
}
```

**关键检查项**：
1. 所有回调函数必须非空
2. 页大小必须至少能容纳 header + 一个参数块（约 200+20=220 字节）
3. 总容量必须 ≥ 3 页（两活跃 + 一出厂）

### 7.3 nvm_read_page() 的精确解析（第 134-184 行）

```c
static bool nvm_read_page(uint32_t page_addr,
                          foc_nvm_header_t *header_out,
                          foc_motor_config_t *data_out)
{
    uint8_t header_buf[FOC_NVM_HEADER_SIZE]; // 20 字节
    uint32_t computed_crc;

    // Step 1: 读取 header 原始字节
    if (!nvm_read(page_addr, header_buf, FOC_NVM_HEADER_SIZE))
        return false;

    // Step 2: 手动解析 LE 32-bit 字段
    #define LE32(b, off) ((uint32_t)(b)[off] | ((uint32_t)(b)[(off)+1] << 8U) \
                        | ((uint32_t)(b)[(off)+2] << 16U) | ((uint32_t)(b)[(off)+3] << 24U))
    header_out->magic     = LE32(header_buf, 0U);    // 偏移 0
    header_out->version   = LE32(header_buf, 4U);    // 偏移 4
    header_out->data_size = LE32(header_buf, 8U);    // 偏移 8
    header_out->crc32     = LE32(header_buf, 12U);   // 偏移 12
    header_out->sequence  = LE32(header_buf, 16U);   // 偏移 16
    #undef LE32

    // Step 3: 验证 magic
    if (header_out->magic != FOC_NVM_MAGIC) return false;

    // Step 4: 验证 data_size 在合理范围内
    if (header_out->data_size > sizeof(foc_motor_config_t)) return false;
    if (header_out->data_size == 0U) return false;

    // Step 5: 读取数据并验证 CRC
    foc_motor_config_t scratch;
    uint8_t *raw = (uint8_t *)&scratch;
    memset(&scratch, 0, sizeof(scratch));
    if (!nvm_read(data_addr, raw, header_out->data_size)) return false;

    computed_crc = common_crc32(raw, header_out->data_size);
    if (computed_crc != header_out->crc32) return false;

    // Step 6: 全部通过 → 输出数据
    if (data_out != NULL) *data_out = scratch;
    return true;
}
```

### 7.4 平台无关性的设计模式

`foc_nvm.h` 中的 `foc_nvm_port_t` 将 Flash 操作抽象为回调（第 42-64 行）：

```c
typedef struct
{
    void *user_data;                    // 平台私有上下文

    bool (*unlock)(void *user_data);    // Flash 解锁 (HAL_FLASH_Unlock)
    bool (*lock)(void *user_data);      // Flash 加锁
    bool (*erase_page)(void *user_data, uint32_t page_addr);  // 擦除
    bool (*write_word)(void *user_data, uint32_t addr, uint32_t data);  // 写字
    bool (*read)(void *user_data, uint32_t addr, uint8_t *buf, uint32_t len);  // 读取

    uint32_t page_size;                 // 页大小 [bytes]
    uint32_t start_addr;                // NVM 区域起始地址
    uint32_t total_size;                // NVM 区域总大小 (≥ 3 pages)
} foc_nvm_port_t;
```

**平台无关性的好处**：
1. NVM 模块可以在 PC 上做单元测试（用文件模拟 Flash）
2. 切换到外部 EEPROM (I2C/SPI) 时不需要修改算法
3. 在 STM32G4 上使用内部 Flash，在其他 MCU 上可以使用外部存储

---

## 8. 四大项目 NVM 对比表

| 特性 | ODrive | VESC | MCSDK (EEPROM 模拟) | 自研 foc_nvm.c |
|------|--------|------|-------------------|---------------|
| 存储介质 | 内部 Flash | 内部 Flash | 内部 Flash (EE 模拟) | 内部 Flash (回调抽象) |
| 磨损均衡 | 4 槽位轮换 | 双页 Ping-pong | 双页 + 内部管理 | 双页 Ping-pong |
| CRC | CRC-32 | CRC-32 | 内部实现 | CRC-32 (软件逐位) |
| 版本管理 | 版本 != 当前 → 默认值 | 版本字段 + 迁移 | 内部处理 | version + 迁移函数 |
| 出厂恢复 | 编译期默认值 | 编译期默认值 | 独立 factory 区域 | 独立 Factory 页 |
| 掉电保护 | 写后读验证 | 写后读验证 | 传输标记 + 原子提交 | 双页 + sequence 原子交换 |
| 写后读验证 | 有 | 有 | 有 | 有 (memcmp 全比较) |
| 平台抽象 | STM32F4 专用 | STM32F4 专用 | STM32 专用 | 回调接口 (平台无关) |
| 擦除所有 | 无 | 无 | 无 | foc_nvm_erase_all() |
| 保存原子性 | 基于 CRC + stamp | 基于 sequence | 基于 transfer flag | 基于 sequence |
| 最小页数 | 4 槽位 (≈4KB) | 2 页 | 2 页 | 3 页 (含 factory) |
| 页大小依赖 | 硬件固定 | 硬件固定 | 硬件固定 | 通过 port 注入 |
| 单元测试能力 | 需要硬件 | 需要硬件 | 需要硬件 | 可纯软件测试 |

---

## 9. 工程调参指南

### 9.1 Flash 区域规划

```
Step 1: 确定 NVM 区域在 Flash 中的位置
  通常放在 Flash 末尾，避免与代码冲突
  
  STM32G431 (128KB Flash, 0x08000000-0x0801FFFF):
    - 代码: 0x08000000 - 0x0801C000 (112KB)
    - NVM:  0x0801C000 - 0x0801FFFF (16KB = 8 页 × 2KB)
    - 使用其中 3 页 (6KB)

Step 2: 设置 linker script 禁止编译器使用 NVM 区域
  MEMORY {
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 112K
    NVM   (rw) : ORIGIN = 0x0801C000, LENGTH = 16K
  }

Step 3: 配置 foc_nvm_port_t
  .page_size  = 2048,       // STM32G4 页大小
  .start_addr = 0x0801C000, // NVM 起始
  .total_size = 0x4000,     // 16KB
```

### 9.2 参数保存频率策略

```c
// 参数保存频率策略:
// 1. 不要在控制中断中保存参数
// 2. 使用"修改时标记脏 + 后台延迟保存"

typedef struct {
    foc_motor_config_t config;
    bool dirty;      // 是否有未保存的修改
    uint32_t last_save_tick;  // 上次保存时间
} config_manager_t;

void config_mark_dirty(config_manager_t *mgr) {
    mgr->dirty = true;
}

void config_background_save(config_manager_t *mgr, uint32_t tick_ms) {
    if (!mgr->dirty) return;
    
    // 去抖: 最后修改后等待 2 秒再保存
    if (tick_ms - mgr->last_modify_tick < 2000) return;
    
    // 保存
    if (foc_nvm_save(&mgr->config)) {
        mgr->dirty = false;
    }
}

// 避免的策略:
//   × 每拍都保存 (寿命秒级耗尽)
//   × 在电流 ISR 中保存 (Flash 操作延迟中断 20ms)
//   √ 修改后延迟 2 秒保存 (兼顾响应和寿命)
```

### 9.3 参数校验完整性检查

```c
// 启动时参数完整性检查:

bool system_verify_parameters(void) {
    foc_motor_config_t config;
    
    // 1. 尝试加载 NVM
    if (!foc_nvm_load(&config)) {
        // 2. NVM 无效 → 加载出厂参数
        if (!foc_nvm_restore_factory(&config)) {
            // 3. 出厂也无效 → 加载编译期默认值
            foc_parameters_load_defaults(&config);
            foc_nvm_write_factory(&config);  // 修复出厂区
        }
        foc_nvm_save(&config);  // 修复活跃区
    }
    
    // 4. 参数合理性检查
    if (!foc_parameters_validate(&config)) {
        // 参数虽然 CRC 正确但数值不合理
        // 如 Rs ≤ 0, Ld ≥ 1H, pole_pairs = 0 等
        foc_parameters_load_defaults(&config);
        foc_nvm_save(&config);
        return false;  // 返回警告
    }
    
    return true;
}
```

---

## 10. 失效模式与故障排查

| 失效模式 | 根因 | 排查方法 |
|---------|------|---------|
| 上电后参数全部为默认值 | NVM 所有页都 CRC 检查失败 | 检查 Flash 区域是否被代码覆盖，确认 linker script 地址 |
| CRC 总是计算错误 | CRC 多项式不匹配或字节序错误 | 用已知测试向量 "123456789" 验证 common_crc32 输出应为 0xCBF43926 |
| 开机后电机参数完全错误 | 版本迁移未正确执行 | 检查 version 字段，确认 nvm_migrate() 处理了所有历史版本 |
| 写入参数后掉电，再上电参数丢失 | 双缓冲原子交换序列未完成 | 检查写入步骤：擦除→写 header→写数据→验证，在每一步之间增加调试 |
| Flash 擦除时系统死锁 | Flash 操作在中断中执行 | 使用信号量确保 Flash 操作不在中断上下文中执行 |
| NVM 初始化返回 false | port 回调函数未正确注册 | 检查 foc_nvm_init 的 port 参数，确认所有字段已完成初始化 |
| 启动参数有时正确有时不正确 | 加载时选择了错误的页 | 检查 sequence 回绕是否被正确处理（uint32_t 自然回绕，需确认比较逻辑） |
| 出厂恢复后参数仍然是旧的 | factory 页从未被写入 | 在生产编程的最后一步调用 foc_nvm_write_factory() |

---

## 11. 独立可运行验证代码

```c
/**
 * nvm_standalone_test.c
 * 
 * 独立验证: NVM 参数存储模块
 * - 双页 Ping-pong 磨损均衡
 * - CRC-32 完整性校验
 * - 版本迁移
 * - 掉电安全 (模拟写入中断)
 * - 出厂恢复
 * 
 * 使用模拟的 "Flash" (文件/内存数组) 而不是真实硬件
 * 
 * 编译: gcc -lm nvm_standalone_test.c -o test_nvm && ./test_nvm
 */

#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* ── 模拟 Flash ──────────────────────────────────────────────────── */

#define FLASH_PAGE_SIZE  256    /* 小页方便测试 */
#define FLASH_NUM_PAGES  8
#define FLASH_TOTAL_SIZE (FLASH_PAGE_SIZE * FLASH_NUM_PAGES)

static uint8_t g_flash[FLASH_TOTAL_SIZE];  /* 模拟 Flash (初始全 0xFF) */
static bool g_flash_locked = true;

static void flash_init(void) { memset(g_flash, 0xFF, FLASH_TOTAL_SIZE); g_flash_locked = false; }
static bool flash_read(uint32_t addr, uint8_t *buf, uint32_t len) {
    if (addr + len > FLASH_TOTAL_SIZE) return false;
    memcpy(buf, &g_flash[addr], len);
    return true;
}
static bool flash_write_word(uint32_t addr, uint32_t data) {
    /* 模拟 Flash 只能将 1→0 */
    uint32_t *p = (uint32_t *)&g_flash[addr];
    *p &= data;
    return true;
}
static bool flash_erase_page(uint32_t addr) {
    memset(&g_flash[addr], 0xFF, FLASH_PAGE_SIZE);
    return true;
}

/* ── 最小 NVM 模块 ───────────────────────────────────────────────── */

#define FOC_NVM_MAGIC          0x464F434BUL
#define FOC_NVM_HEADER_SIZE    20U
#define FOC_NVM_VERSION_CURRENT 2U

typedef struct {
    float phase_resistance_ohm;
    float ld_h;
    float lq_h;
    float pm_flux_linkage_wb;
    float pole_pairs;
    uint32_t padding[10];  /* 模拟更大的 config */
} motor_config_t;  /* 模拟 foc_motor_config_t */

static uint32_t common_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    size_t i;
    for (i = 0U; i < len; ++i) {
        int bit;
        crc ^= (uint32_t)data[i];
        for (bit = 0; bit < 8; ++bit) {
            if (crc & 1UL)
                crc = (crc >> 1U) ^ 0xEDB88320UL;
            else
                crc = (crc >> 1U);
        }
    }
    return crc ^ 0xFFFFFFFFUL;
}

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t data_size;
    uint32_t crc32;
    uint32_t sequence;
} nvm_header_t;

static uint32_t nvm_start_addr = 0;
static uint32_t nvm_page_size = FLASH_PAGE_SIZE;
static bool nvm_initialised = false;

void foc_nvm_init(uint32_t start_addr) {
    nvm_start_addr = start_addr;
    nvm_initialised = true;
}

static uint32_t page0_addr(void) { return nvm_start_addr; }
static uint32_t page1_addr(void) { return nvm_start_addr + FLASH_PAGE_SIZE; }
static uint32_t factory_addr(void) { return nvm_start_addr + 2 * FLASH_PAGE_SIZE; }

static bool read_page(uint32_t page_addr, nvm_header_t *hdr, motor_config_t *cfg)
{
    uint8_t buf[FOC_NVM_HEADER_SIZE];
    if (!flash_read(page_addr, buf, FOC_NVM_HEADER_SIZE)) return false;

#define LE32(b, off) ((uint32_t)(b)[off] | ((uint32_t)(b)[(off)+1] << 8U) \
                    | ((uint32_t)(b)[(off)+2] << 16U) | ((uint32_t)(b)[(off)+3] << 24U))
    hdr->magic     = LE32(buf, 0U);
    hdr->version   = LE32(buf, 4U);
    hdr->data_size = LE32(buf, 8U);
    hdr->crc32     = LE32(buf, 12U);
    hdr->sequence  = LE32(buf, 16U);
#undef LE32

    if (hdr->magic != FOC_NVM_MAGIC) return false;
    if (hdr->data_size > sizeof(motor_config_t)) return false;
    if (hdr->data_size == 0U) return false;

    motor_config_t scratch;
    memset(&scratch, 0, sizeof(scratch));
    if (!flash_read(page_addr + FOC_NVM_HEADER_SIZE, (uint8_t *)&scratch, hdr->data_size))
        return false;

    if (common_crc32((const uint8_t *)&scratch, hdr->data_size) != hdr->crc32)
        return false;

    if (cfg) *cfg = scratch;
    return true;
}

static bool write_page(uint32_t page_addr, const motor_config_t *cfg, uint32_t seq)
{
    uint32_t cfg_size = sizeof(motor_config_t);
    uint32_t crc = common_crc32((const uint8_t *)cfg, cfg_size);

    /* 擦除 */
    if (!flash_erase_page(page_addr)) return false;

    /* 写 header */
    uint32_t hw[5] = { FOC_NVM_MAGIC, FOC_NVM_VERSION_CURRENT, cfg_size, crc, seq };
    uint32_t i;
    for (i = 0; i < 5; i++)
        if (!flash_write_word(page_addr + i * 4, hw[i])) return false;

    /* 写数据 */
    for (i = 0; i < cfg_size; i += 4) {
        uint32_t word = 0xFFFFFFFFUL;
        if (cfg_size - i >= 4)
            memcpy(&word, (const uint8_t *)cfg + i, 4);
        else
            memcpy(&word, (const uint8_t *)cfg + i, cfg_size - i);
        if (!flash_write_word(page_addr + FOC_NVM_HEADER_SIZE + i, word))
            return false;
    }

    /* 写后读验证 */
    {
        nvm_header_t vh;
        motor_config_t vc;
        if (!read_page(page_addr, &vh, &vc)) return false;
        if (vh.sequence != seq) return false;
        if (memcmp(&vc, cfg, cfg_size) != 0) return false;
    }
    return true;
}

bool foc_nvm_load(motor_config_t *cfg)
{
    nvm_header_t hdr0, hdr1;
    bool v0 = read_page(page0_addr(), &hdr0, NULL);
    bool v1 = read_page(page1_addr(), &hdr1, NULL);

    if (!v0 && !v1) return false;

    uint32_t best;
    if (v0 && v1)
        best = (hdr1.sequence >= hdr0.sequence) ? page1_addr() : page0_addr();
    else if (v0)
        best = page0_addr();
    else
        best = page1_addr();

    nvm_header_t bh;
    return read_page(best, &bh, cfg);
}

bool foc_nvm_save(const motor_config_t *cfg)
{
    nvm_header_t hdr0, hdr1;
    bool v0 = read_page(page0_addr(), &hdr0, NULL);
    bool v1 = read_page(page1_addr(), &hdr1, NULL);

    uint32_t target;
    uint32_t next_seq;

    if (v0 && v1) {
        target = (hdr1.sequence >= hdr0.sequence) ? page0_addr() : page1_addr();
        next_seq = ((hdr1.sequence >= hdr0.sequence) ? hdr1.sequence : hdr0.sequence) + 1U;
    } else if (v0) {
        target = page1_addr();
        next_seq = hdr0.sequence + 1U;
    } else if (v1) {
        target = page0_addr();
        next_seq = hdr1.sequence + 1U;
    } else {
        target = page0_addr();
        next_seq = 1U;
    }

    return write_page(target, cfg, next_seq);
}

bool foc_nvm_restore_factory(motor_config_t *cfg)
{
    nvm_header_t fh;
    if (!read_page(factory_addr(), &fh, cfg)) return false;
    return foc_nvm_save(cfg);
}

/* ── 测试 ─────────────────────────────────────────────────────────── */

static int tests_passed = 0, tests_failed = 0;
#define TEST(name, expr) do { \
    if (!(expr)) { printf("  FAIL: %s\n", name); tests_failed++; } \
    else { printf("  PASS: %s\n", name); tests_passed++; } \
} while(0)

int main(void)
{
    printf("=== NVM 参数存储独立测试 ===\n");

    /* ── Test 1: CRC-32 校验 ── */
    printf("\n--- CRC-32 ---\n");
    const char *test_vec = "123456789";
    uint32_t crc = common_crc32((const uint8_t *)test_vec, 9);
    TEST("crc32_check_vector", crc == 0xCBF43926UL);
    printf("  CRC32(\"123456789\") = 0x%08X (expected 0xCBF43926)\n", crc);

    /* ── Test 2: 初始状态 ── */
    printf("\n--- 初始状态 ---\n");
    flash_init();
    foc_nvm_init(0);
    motor_config_t cfg;
    TEST("load_empty_returns_false", !foc_nvm_load(&cfg));

    /* ── Test 3: 第一次保存 ── */
    printf("\n--- 第一次保存 ---\n");
    motor_config_t cfg1;
    memset(&cfg1, 0, sizeof(cfg1));
    cfg1.phase_resistance_ohm = 0.2f;
    cfg1.ld_h = 0.0004f;
    cfg1.pole_pairs = 2.0f;
    TEST("first_save_ok", foc_nvm_save(&cfg1));

    memset(&cfg, 0, sizeof(cfg));
    TEST("load_after_save", foc_nvm_load(&cfg));
    TEST("resistance_loaded", cfg.phase_resistance_ohm == 0.2f);
    printf("  Loaded Rs = %.4f (expected 0.2000)\n", cfg.phase_resistance_ohm);

    /* ── Test 4: 第二次保存 (Ping-pong 切换) ── */
    printf("\n--- Ping-pong 切换 ---\n");
    motor_config_t cfg2;
    memset(&cfg2, 0, sizeof(cfg2));
    cfg2.phase_resistance_ohm = 0.3f;  /* 新值 */
    cfg2.ld_h = 0.0005f;
    cfg2.pole_pairs = 4.0f;
    TEST("second_save_ok", foc_nvm_save(&cfg2));

    memset(&cfg, 0, sizeof(cfg));
    TEST("load_second_value", foc_nvm_load(&cfg));
    TEST("resistance_updated", cfg.phase_resistance_ohm == 0.3f);
    printf("  Loaded Rs = %.4f (expected 0.3000)\n", cfg.phase_resistance_ohm);

    /* ── Test 5: 磨损均衡验证 ── */
    printf("\n--- 磨损均衡 ---\n");
    int i;
    for (i = 0; i < 10; i++) {
        motor_config_t tmp;
        memset(&tmp, 0, sizeof(tmp));
        tmp.phase_resistance_ohm = 0.2f + (i % 5) * 0.1f;
        foc_nvm_save(&tmp);
    }

    /* 验证两页被依次使用 */
    nvm_header_t h0, h1;
    bool v0 = read_page(page0_addr(), &h0, NULL);
    bool v1 = read_page(page1_addr(), &h1, NULL);
    printf("  Page 0 valid=%d sequence=%u\n", v0, h0.sequence);
    printf("  Page 1 valid=%d sequence=%u\n", v1, h1.sequence);
    TEST("both_pages_valid", v0 && v1);

    /* sequence 应该交替增长 */
    uint32_t seq_diff = (h1.sequence > h0.sequence) ?
                        (h1.sequence - h0.sequence) : (h0.sequence - h1.sequence);
    printf("  Sequence difference: %u\n", seq_diff);
    TEST("seq_diff_is_one", seq_diff == 1 || seq_diff == 0);

    /* ── Test 6: 模拟掉电 (写入过程中中断) ── */
    printf("\n--- 掉电安全 ---\n");
    /* 先保存一个稳定的值 */
    motor_config_t stable;
    memset(&stable, 0, sizeof(stable));
    stable.phase_resistance_ohm = 0.5f;
    foc_nvm_save(&stable);

    /* 模拟写了一半就中断 */
    uint32_t target_addr = page0_addr();
    flash_erase_page(target_addr);          /* 擦除完成 → 掉电! */
    /* 不写 header，也不写数据 */

    /* 然后重启系统模拟器 → 应该能加载上一次稳定值 */
    memset(&cfg, 0, sizeof(cfg));
    TEST("load_after_power_loss", foc_nvm_load(&cfg));
    printf("  After simulated power loss: Rs = %.4f\n", cfg.phase_resistance_ohm);
    TEST("prev_value_preserved", cfg.phase_resistance_ohm == 0.5f);

    /* ── Test 7: 出厂恢复 ── */
    printf("\n--- 出厂恢复 ---\n");
    /* 先写入出厂参数 */
    motor_config_t factory;
    memset(&factory, 0, sizeof(factory));
    factory.phase_resistance_ohm = 0.1f;  /* 出厂值 */
    write_page(factory_addr(), &factory, 0U);

    /* 然后做一个修改 */
    motor_config_t runtime;
    memset(&runtime, 0, sizeof(runtime));
    runtime.phase_resistance_ohm = 0.9f;
    foc_nvm_save(&runtime);

    /* 验证当前加载的是修改后的值 */
    memset(&cfg, 0, sizeof(cfg));
    foc_nvm_load(&cfg);
    printf("  Before factory restore: Rs = %.4f\n", cfg.phase_resistance_ohm);
    TEST("current_is_modified", cfg.phase_resistance_ohm == 0.9f);

    /* 执行出厂恢复 */
    foc_nvm_restore_factory(&cfg);
    printf("  After factory restore: Rs = %.4f\n", cfg.phase_resistance_ohm);
    TEST("factory_restored", cfg.phase_resistance_ohm == 0.1f);

    /* ── Test 8: 全擦除 ── */
    printf("\n--- 全擦除 ---\n");
    /* 模拟 foc_nvm_erase_all */
    flash_erase_page(page0_addr());
    flash_erase_page(page1_addr());
    flash_erase_page(factory_addr());
    TEST("all_pages_erased_load_fails", !foc_nvm_load(&cfg));

    printf("\n=== 结果: %d passed, %d failed ===\n",
           tests_passed, tests_failed);

    return tests_failed > 0 ? 1 : 0;
}
```

**编译运行**：
```bash
gcc -lm -o test_nvm nvm_standalone_test.c && ./test_nvm
```

---

## 12. 下一篇预告

下一篇 **E14-FOC数字信号滤波工程精读** 将深入解析 FOC 系统中数字滤波器的工程实践——一阶 IIR 低通滤波器的离散化与 alpha 参数计算、二阶 Butterworth 的双线性变换与预扭曲、机械谐振 Notch 滤波器的零极点配置、FIR 与 IIR 在 FOC 各环节的选择标准（HFI 解调用 FIR，速度测量用 IIR），以及滤波器参数在线调试方法与离散时间稳定性验证。这是本系列最后一篇，将为 FOC 精读系列划上句号。
