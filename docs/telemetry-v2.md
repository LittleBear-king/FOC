# 只读遥测 v2：区分帧连续、样本完整、执行事实和文件完整

v1 wire encoding（COBS、CRC16、外层 version=1）以及旧 service 初始化、34B 记录、每帧最多六条、旧快照与查询全部保留。通过 `foc_service_init_v2(service, queue, session_id, decimation)` 显式选择 schema 2；外部平台赋予非零、跨启动/会话不复用的身份并与真实抽取频率绑定。服务端不能从局部内存证明跨上电唯一，合成录波使用固定 session 1 仅为了复现。v2 仍只有只读 RPC。未调用 v2 初始化的设备不会被自动切换。

## 记录和时序

```mermaid
flowchart LR
    A["同步采样/资格"] --> B["控制意图"]
    B --> C["端口 staging/disable"]
    C --> D["有界快照队列"]
    D --> E["v1 或 v2 流帧"]
    D -->|满| F["拒绝计数"]
    F --> G["只读 HEALTH"]
    E --> H["Python 格式与丢失检查"]
    H --> I["Studio/完整或 partial CSV"]
```

外层 stream 帧序号只描述传输帧。v2 负载开头 9B：第 0 字节 0x80 | 数量（1–4），接 uint32 session id、uint32 预期抽取间隔，均 little endian。每条 52 B：前 34 B v1 原样；偏移 34 四字节 sample_seq；38 四字节拒绝累计；42 四字节 command_epoch；46 四字节 command_seq；50 一字节执行状态；51 一字节采集资格与命令序号有效标志（位0、1）。执行状态 0 软件意图（UNOBSERVED）、1 禁能调用、2 STAGED、3 READ_FAILED、4 STAGE_FAILED。STAGED 不表示真实门极导通或实际 PWM 生效。

本地轴所有者对每次尝试发布分配递增 sample_seq，即使入队失败也消耗编号。故障变化和端口失败可提前触发发布，与标准抽取间隔不同；因此时间不均匀不自动等于采样丢失。下一条成功快照提供拒绝累计，可以同时检测源端拒绝与传输帧断裂。若只剩尾部丢失且没有后续成功快照，v2 HEALTH RPC（操作5）仍能读取 SPSC 当前拒绝次数，及服务最近消费快照的 sample_seq/tick；这是只读快照，正在流动的队列不是终止栅栏。Python probe 解析这一结构。v2 snapshot 操作4也使用同一 9B + 52B 扩展格式。控制方绝不能将旧会话的纪元或计数推测为新会话授权。

| 计量 | 含义 | 不能声称 |
|---|---|---|
| frame seq | 帧传输连续性 | 队列未丢样 |
| sample_seq | 发布尝试连续性 | 原始 ADC 窗有效 |
| rejected | 源队列累计拒绝 | UART 完整 |
| session | 外部会话身份 | 加密认证、硬件唯一性 |
| tick+decimation | 期望抽取/时间关系 | MCU 实际时钟质量 |
| execution | 端口已报告事实 | 物理门极导通 |

满批 217B payload，加外层 10B、COBS 与分隔后约 229B/4 records。在 20kHz 每4拍抽取的 5k 样本/秒，约 286kB/s，超过 2Mbaud 8N1 理论 200kB/s；不能继承 v1 的带宽预算。每8拍抽取满批理论约 143kB/s（仍未扣队列、RPC、非满批和 USB/UART 实际吞吐）。按真实传输和关注信号选择抽取，先验算再测丢帧和尾部。未知物理板与波特率均不得套用该纸面估算。

## PC 与文件边界

C 服务支持输出 v1 与 v2，Python 两种均可解析；Python `decode_stream` 解析完整元数据，历史 `records` 仅返回兼容十列，不足以判断源端完整性。v2 CSV 在原十列尾部追加八个整数字段。Studio 保留旧格式，拒绝跨 session/抽取的合并图以及非均匀或不连续的 v2 FFT。实际数据源标签仍需生产端提供；v1 的源端丢样指标为 unknown，而不是 0。

离线 replay/capture 采用独占临时文件并同目录原子硬链接发布，禁止覆盖已有目标、同路径和现有硬/符号链接；不支持该文件系统的链接操作时失败保留原文件。它不是掉电耐久性证明。EOF 时未闭合帧计为坏帧，CRC 合格但记录形状非法也计坏。可读但损坏或有已知缺口的录波写到 `目标.partial`，命令返回非零。有效录波才使用原目标名；同样禁止覆盖 `.partial`。串口采集在时间窗末端可能恰好截断单帧，应标为 partial 而非伪造完整。初始 rejected 单列（捕获开始以前的历史不确定），增量/样本缺口单列、重启和不合理计数差显式标志。没有同步的终止健康响应时 tail_health_verified=false，即使窗口内没有已知丢失，也不能证明终端没有错失；probe 提供当前只读拒绝计数，不替代有时间边界的停止流协议。notes 生成器也使用不覆盖策略。

原 v1 程序仍可运行，合成捕获默认 v1、默认不覆盖现存文件；可显式用 --v2 输出独立 v2 文件：

```sh
./build-host/foc_capture build-host/sil-v2.focbin --v2
PYTHONPATH=tools python3 -m pyfoc.replay build-host/sil-v2.focbin build-host/sil-v2.csv
```

CTest 明确使用 --replace-synthetic 仅重跑已知测试输出；不能用于原始用户录波。

## 验收

容量 2 的合成 SPSC 三次写入，第三次被拒后下一份 sample_seq=3、rejected=1，连续外层帧 seq0/1；v2 解析得到 frame_gaps=0、sample_gap_events=1、missing_samples=1、producer_reject_delta=1。单独核对无任何入队快照前健康查询也能返回实时拒绝。C/Python 双语言验证 v1 不变、v2 会话/序号回绕、重复与截断负载；从真实 C 代码的数学 SIL 直接导出 3000 条 v2 CSV，source gaps=0、拒绝增量=0、execution=UNOBSERVED，不能冒充硬件记录。只用临时合成文件验证同名/硬链接/符号链接保留及合法输出；无真实串口或实物上电认证。
