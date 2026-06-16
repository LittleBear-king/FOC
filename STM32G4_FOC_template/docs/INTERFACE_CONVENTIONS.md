# FOC 固件接口设计约定

本文档定义了本项目中所有模块间接口的设计规范。它是 `SPEC_ROBOT_FOC.md` 的补充，专注于 API/ABI 级别的约定。

---

## 1. 核心设计原则

### 1.1 Hyrum's Law — 已暴露即合约

> 所有可被调用的行为，无论文档是否承诺，最终都会被某段代码依赖。

**本项目的应对**:
- `foc_port_t` 已在 `foc_motor.c`、`foc_platform_stm32g4.c`、所有测试中使用，其函数签名是**不可破坏的合约**。
- 扩展接口只能**新增可选字段**，不能修改已有字段的类型或语义。
- 每个回调的 `user_data` 语义和调用时机属于 observable behavior，修改它需要更新所有平台层。

### 1.2 边界校验 — 只在外层做

```
外部输入 (ADC、SPI、CAN、UART、Flash raw bytes)
  │
  ▼  ← 在这里校验：isfinite()、NULL 检查、范围检查
模块入口函数
  │
  ▼  ← 内部函数信任调用方已校验
内部辅助函数
```

**校验归属**:
- **平台层回调** (如 `port.get_feedback`)：负责硬件返回值校验
- **模块公开 API** (如 `foc_encoder_abz_update`)：校验 NULL 指针和 NaN/Inf
- **内部 static 函数**：不重复校验，信任调用方

### 1.3 统一 Output 模式

所有数据处理模块使用一致的 `output` 结构体模式：

```c
typedef struct {
    float value;    // 主输出
    bool valid;     // 输出是否可信
    // ... 补充字段
} foc_<module>_output_t;
```

**已采用此模式的模块**:
| 模块 | Output 类型 | valid 含义 |
|---|---|---|
| Encoder | `foc_encoder_output_t` | 计数器未超时、CRC 正确 |
| Observer (SMO) | `foc_observer_output_t` | BEMF 幅值足够、PLL 稳定 |
| Observer (HFI) | `foc_observer_output_t` | HF 电流幅值足够、PLL 锁定 |
| Sensor Feedback | `foc_sensor_feedback_t` | 传感器数据可信 |

### 1.4 Port 模式 — 依赖注入

所有平台相关操作通过 `port` 回调注入，模块不直接访问 HAL：

```c
typedef struct {
    void *user_data;
    bool (*read)(void *user_data, uint32_t addr, uint8_t *buf, uint32_t len);
    bool (*write)(void *user_data, uint32_t addr, const uint8_t *buf, uint32_t len);
} foc_<module>_port_t;
```

**项目中已使用 port 模式的模块**: `foc_port_t`、`foc_nvm_port_t`、`co_port_t`

---

## 2. 命名约定

### 2.1 类型命名

| 类别 | 格式 | 示例 |
|---|---|---|
| 结构体 | `foc_<模块>_<用途>_t` | `foc_encoder_abz_config_t` |
| 枚举 | `foc_<模块>_<属性>_t` | `foc_encoder_type_t` |
| 回调集合 | `foc_<模块>_port_t` | `foc_nvm_port_t` |
| 输出结构体 | `foc_<模块>_output_t` | `foc_encoder_output_t` |

### 2.2 函数命名

```c
// 公开 API: foc_<module>_<verb_noun>()
void    foc_encoder_init(...);
void    foc_encoder_abz_update(...);
float   foc_smo_run(...);
bool    foc_nvm_load(...);

// 内部函数: static, 不加模块前缀
static float wrap_2pi(float angle);
static bool  nvm_read_page(...);
```

### 2.3 宏和常量

```c
#define FOC_<MODULE>_<NAME>       <value>
#define FOC_SMO_STABLE_THRESHOLD  50U
#define FOC_NVM_MAGIC             0x464F434BUL
```

---

## 3. 错误处理约定

### 3.1 三类函数返回值

| 返回类型 | 语义 | 示例 |
|---|---|---|
| `void` | 不可失败（仅初始化/复位） | `foc_encoder_init()` |
| `bool` | 成功/失败 | `foc_nvm_load()` → true 表示读到有效参数 |
| `float` + `output.valid` | 运算类 — 返回值是数据，valid 表示可信度 | `foc_smo_run()` → 返回速度，`output.valid` 标记是否可用 |

### 3.2 何时用 valid 而非 bool 返回

当调用方**即使在失败时也需要返回值**（如安全回退值），用 `output.valid`：

```c
float speed = foc_smo_run(&smo, &i_ab, &v_ab);
if (!smo.output.valid) {
    // 使用观测器速度做闭环不安全 — 回退到开环
    speed = open_loop_speed;
}
// speed 始终可用，即使是回退值
```

若只需要知道成功/失败，用 `bool`：

```c
if (!foc_nvm_load(&config)) {
    foc_parameters_load_defaults(&config);  // 回退到默认参数
}
```

---

## 4. 接口稳定性等级

| 等级 | 说明 | 示例 |
|---|---|---|
| **Stable** | 迁移到新 MCU 时必须保留 | `foc_port_t`、`foc_motor.h` 公开 API |
| **Evolving** | 可能增加可选字段，不删不改现有字段 | `foc_encoder_config_t` |
| **Internal** | 仅供同模块内部使用，不承诺稳定 | `foc_smo_t.pll_integral` |

**Stable 接口的变更流程**:
1. 新增字段必须放在结构体末尾
2. 新增字段必须有安全的零值默认行为
3. 初始化代码必须对新增字段显式赋值
4. 版本号递增 (`FOC_NVM_VERSION_CURRENT`)

---

## 5. 反模式清单

| 反模式 | 为什么是问题 | 正确做法 |
|---|---|---|
| 模块直接 `#include "stm32g4xx_hal.h"` | 破坏平台无关性 | 通过 `port` 回调抽象 |
| 在 `foc_port_t` 回调中访问 `foc_motor_t` 内部 | 循环依赖 | 仅通过 `user_data` 访问平台状态 |
| ISR 中调用 `printf()` | 阻塞 10kHz 快环 | 用低频遥测队列 |
| 返回两种不同类型的错误 (int + errno + struct) | 调用方困惑 | 统一用 `bool` 或 `output.valid` |
| 结构体字段重排 | 破坏 Flash/NVM 中的序列化布局 | 新增字段加末尾，用 `memset(0)` 初始化 |
