# ADR-005: CANopen 自研精简核心

## 状态
Accepted

## 日期
2026-06-13

## 背景
机器人关节电机需要标准工业通信协议。CANopen/CiA402 是行业标准。项目需要在 STM32G4 FDCAN 外设上实现 CANopen 从站。

## 决策
**自研精简 CANopen 核心**（~600 行），实现 CiA 301 最小子集：
- NMT 从站状态机
- SDO 加速传输（expedited upload/download）
- PDO 映射和传输（TPDO1 + RPDO1）
- Heartbeat 生产者
- EMCY 紧急报文

不为 CiA402 驱动子协议做完整状态机映射——留待后续 Phase。

## 考虑的替代方案

### CANopenNode 移植
- 优点：完整的 CiA 301 实现、CiA 认证参考、活跃社区
- 缺点：~15k 行代码量；需要适配其内部定时器和线程模型到裸机环境；许可证审计
- **未最终拒绝**——Phase 6 完整实施时会重新评估移植可行性。当前自研核心可与 CANopenNode 共存，替换时只需修改 `co_port_t` 实现。

### CANopenSTM32
- 优点：针对 STM32 HAL 优化
- 缺点：与 STM32 HAL 耦合——违反项目 port 抽象原则
- 拒绝：依赖方向错误（协议层不应依赖具体 MCU HAL）

### 自定义二进制协议
- 优点：极简、高效、完全可控
- 缺点：不标准——每个上位机都需要定制驱动
- 拒绝：机器人行业标准是 CANopen/CiA402，自定义协议阻止了生态系统兼容性

## 后果
- 当前实现（~600 行）覆盖了上板调试所需的基本 CAN 通信
- SDO/PDO 写操作添加了 `validate` 回调机制，允许安全关键 OD 条目拒绝运行时写入
- 对象字典为静态编译期定义——无动态内存分配
- 未来完整 CiA402 实施可以选择继续自研或切换到 CANopenNode
- EDS 文件生成工具 (`Tools/canopen_eds_gen.py`) 待实现
