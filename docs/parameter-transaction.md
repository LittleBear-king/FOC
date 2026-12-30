# 电机参数记录 FPC1 与版本化事务

目的：避免辨识后只改 PI 的电阻，而观测器仍读取旧版本；或把另一个电机的标定文件装进当前驱动。静态库 `foc_params` 独立于 UART、Flash 与 ISR，使用固定内存。CRC 是损坏检测，不是鉴权，当前不开放在线写参。

```mermaid
flowchart TD
    A["辨识或人工录入候选"] --> B["单位、有限性、二进制编码"]
    B --> C["受控维护线程，解码与 CRC"]
    C --> D{"确认禁能，身份和基准版本一致"}
    D -->|否| E["拒绝，保留旧快照"]
    D -->|是| F["可信上下界检查"]
    F -->|失败| E
    F -->|通过| G["维护所有者更新参数快照"]
    G --> H["重新初始化全部控制器与观测器"]
    H --> I["独立软件与硬件门禁"]
```

| 字段 | 字节偏移 | 格式 |
|---|---:|---|
| 魔数 FPC1 | 0–3 | ASCII |
| schema | 4–5 | LE u16，当前 1 |
| 负载长度 | 6–7 | LE u16，36，不含头和 CRC |
| profile ID | 8–11 | LE u32，非零；板、电机、标定兼容身份 |
| revision | 12–15 | LE u32，非零 |
| 极对数 | 16–17 | LE u16 |
| 保留 | 18–19 | LE u16，必须为零 |
| Rs, Ld, Lq, flux, inertia, friction | 20–43 | LE IEEE-754 binary32，依次 Ω、H、H、Wb、kg·m²、N·m·s/rad |
| CRC | 44–47 | LE CRC-32/ISO-HDLC，覆盖前 44 B |

校验使用已知向量 123456789→0xCBF43926。不能把 C 结构体 memcpy 当持久化协议，ARM enum 大小、结构体填充和字节序并不保证跨平台一致。浮点数以明确 binary32 编码；拒绝 NaN、Inf、零/负的 R/L/flux/inertia、负阻尼、无极对数，额外要求由可信板/电机资料确定的有限最小与最大范围（不能使用本文合成值作为实际限值）。

## 事务语义
`foc_param_bank_init` 建立可信初始记录及上下界；仅允许单一维护所有者访问 bank。候选经过完整解码后，要求 profile_id 与 active 一致，调用者提交 expected_revision 必须等于 active.revision，candidate.revision 必须恰好为其后继，且不允许 UINT32_MAX 回绕。任何不合法候选保持旧 bank，不会修改配置。outputs_disabled 只是维护调用者的前置条件声明，绝非硬件状态测量。必须在实际端口禁能、控制 ISR 停止、全部命令队列失效并重新初始化时使用，不能在运行中直接改 bank 或将字段注入 ISR。调用方应以接受快照重新建立 PI、DPCC、观测器和相关标定，全部配置成功前不得使能。合格参数范围与具体算法适用范围是两层检查，例如凸极 PMSM 参数可以合法，但 SPMSM 磁链和 SMO 插件会拒绝；测试检查此点。当前不存在统一的板端重启配置流程。

遗留缺口：Flash 双槽断电原子提交、恢复和迁移策略、板端签名或可信维护授权、参数校准来源、命令纪元隔离、安全复位、真实温度/磁饱和标定和实际控制器重配流程；不得将离线事务视为在线安全配置服务。

## PC 工具（离线）
```sh
PYTHONPATH=tools python3 -m pyfoc.params pack profile.json candidate.fpc
PYTHONPATH=tools python3 -m pyfoc.params inspect candidate.fpc
```
JSON 字段对应表内英文名，`profile_id`、`revision`、`pole_pairs` 必须整数，其余均用 SI 单位。pack 只创建新文件，不覆盖现存标定文件；inspect 只读、限制读入 49 B。无串口、无 PWM 或电机命令；Python 的数据有效性不替代 C 端可信边界校验。测试合成记录的 C 与 Python 48 B 输出完全相同，48 个单字节翻转反例分别拒绝，改 schema/保留字段/NaN 并重算合法 CRC 仍不接受。旧版本、错误 profile、活动状态、越界和回绕都未修改 active。运行 `./build-host/test_params` 与 CTest 查看复验。
