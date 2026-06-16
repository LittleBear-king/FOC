# ADR-002: Port 抽象模式实现硬件解耦

## 状态
Accepted

## 日期
2026-06-13

## 背景
FOC 固件需要在 STM32G4（当前）和其他 MCU（未来）上运行。所有硬件访问（PWM、ADC、Flash、CAN）必须与 FOC 算法层解耦。项目已有 `foc_port_t` 模式用于 PWM/反馈/温度/LED——本次实施将同一模式扩展到新模块。

## 决策
对所有平台相关操作使用 **Port 模式**（依赖注入）：

```c
typedef struct {
    void *user_data;
    bool (*read)(void *user_data, uint32_t addr, uint8_t *buf, uint32_t len);
    bool (*write)(void *user_data, ...);
    // ...
} foc_<module>_port_t;
```

已应用的模块：
- `foc_port_t` — PWM、反馈（霍尔/编码器）、硬件故障、温度、状态 LED
- `foc_nvm_port_t` — Flash 解锁/锁定/擦除/写入/读取
- `co_port_t` — CAN 帧发送/定时器/心跳时钟

## 考虑的替代方案

### 条件编译 (#ifdef STM32G4)
- 优点：零运行时开销、简单直接
- 缺点：迁移到新 MCU 时需要修改算法层代码；`#ifdef` 散落各处难以追踪
- 拒绝：违反 "算法层不依赖具体芯片" 原则

### 弱函数链接 (__attribute__((weak)))
- 优点：平台层覆盖弱函数即可；无需函数指针
- 缺点：仅支持单一平台实例；测试时无法 mock；链接器行为不可移植
- 拒绝：不适合多轴场景和主机测试

### HAL 抽象层
- 优点：STM32 HAL 本身是抽象
- 缺点：HAL API 是同步阻塞的；HAL 句柄结构与 STM32 绑定；换厂商的 HAL 等于重写
- 拒绝：HAL 是平台层内部的实现细节，不应暴露给算法层

## 后果
- 迁移到新 MCU 时，只需实现新的 `App/Platform/<NewMCU>/` 并保持 port 签名不变
- PC 端测试可以用 mock port 完整模拟硬件行为
- 性能开销：每次调用多一层函数指针解引用——在 10kHz ISR 中可忽略
- 新增模块必须遵循 port 模式，否则审查不通过
