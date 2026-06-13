# Plan: 机器人关节 FOC 固件 — 技术实施计划

版本: 1.0 | 日期: 2026-06-13 | 基于 SPEC_ROBOT_FOC.md

---

## 整体依赖图

```
Phase 1 (测试框架 + 重构)
  │
  ├─→ Phase 2 (编码器驱动) ─────────────────────┐
  │       │                                       │
  │       └─→ Phase 3 (Flash 参数管理) ──────────┤
  │               │                               │
  │               └─→ Phase 4 (SMO 观测器) ──────┤
  │                       │                       │
  │                       └─→ Phase 5 (HFI 观测器)┤
  │                               │               │
  │                               └─→ Phase 6 ───┤
  │                                  (CANopen)    │
  │                                       │       │
  └───────────────────────────────────────┴───────┘
                                                  │
                                          Phase 7 (工具链收尾)
```

**并行机会**: Phase 2 和 Phase 3 可以部分并行（编码器驱动和 Flash 参数管理不互相依赖）。

---

## Phase 1: PC 测试框架 + 代码重构

**目标**: 建立可重复、可扩展的测试基线，双工具链兼容
**预估时间**: 2-3 周
**依赖**: 无（直接在当前代码基础上构建）

### 1.1 集成 Unity 测试框架

**组件**:
- 下载 Unity 两个核心文件放入 `Tests/unity/unity.c` 和 `unity.h`
- 编写 `Tests/host/test_main.c` —— Unity runner，自动发现并运行所有测试
- 修改 `run_tests.ps1` —— 添加所有测试文件的编译和链接

**改动文件**:
```
新增: Tests/unity/unity.c
新增: Tests/unity/unity.h
新增: Tests/host/test_main.c
修改: Tests/host/run_tests.ps1
```

**验证**: `run_tests.ps1` 编译通过，runner 能运行空测试集

### 1.2 拆分现有测试文件

**组件**:
- 从 `test_foc.c` 拆出：`test_math.c`, `test_pi.c`, `test_transforms.c`, `test_modulation.c`, `test_current_sense.c`, `test_safety.c`
- 每个文件对应一个被测模块，使用 Unity 断言宏（`TEST_ASSERT_FLOAT_WITHIN` 等）
- 保持所有现有 147 条断言的覆盖范围

**改动文件**:
```
删除: Tests/host/test_foc.c
新增: Tests/host/test_math.c
新增: Tests/host/test_pi.c
新增: Tests/host/test_transforms.c
新增: Tests/host/test_modulation.c
新增: Tests/host/test_current_sense.c
新增: Tests/host/test_safety.c
修改: Tests/host/run_tests.ps1
```

**验证**: 147 条断言全部迁移，无丢失，无新增失败

### 1.3 构建 SIL 基础设施

**组件**:
- `Tests/sil/sil_motor_model.c` —— PMSM dq 轴电压方程 + 机械方程
- `Tests/sil/sil_inverter_model.c` —— 理想逆变器 + 死区 + 电压饱和
- `Tests/sil/sil_types.h` —— SIL 公共类型定义
- 与 MATLAB/Simulink 同参数模型对比验证

**PMSM 模型方程**:
```
d(id)/dt = (vd - R*id + ω*Lq*iq) / Ld
d(iq)/dt = (vq - R*iq - ω*Ld*id - ω*ψf) / Lq
d(ωm)/dt = (Te - Tl - B*ωm) / J
d(θe)/dt = pp * ωm
Te = 1.5 * pp * (ψf*iq + (Ld-Lq)*id*iq)
```

**改动文件**:
```
新增: Tests/sil/sil_types.h
新增: Tests/sil/sil_motor_model.h
新增: Tests/sil/sil_motor_model.c
新增: Tests/sil/sil_inverter_model.h
新增: Tests/sil/sil_inverter_model.c
新增: Tests/sil/sil_math_compare.h
新增: Tests/sil/sil_math_compare.c
```

**验证**: 开环电压输入下，电机模型 dq 电流响应与 MATLAB 误差 < 0.01%

### 1.4 SIL 电流环闭环仿真

**组件**:
- `Tests/sil/sil_current_loop.c` —— 连接电流 PI + 逆变器模型 + 电机模型
- 测试直流电流参考、阶跃响应、带宽
- 对比 `foc_control.c` 的 PI 输出与 MATLAB 仿真结果

**改动文件**:
```
新增: Tests/sil/sil_current_loop.c
新增: Tests/sil/run_sil.ps1
```

**验证**: 电流环带宽误差 < 1%，阶跃响应超调量误差 < 2%

### 1.5 代码重构：补全测试覆盖

**组件**:
- 补全 `test_math.c` —— 覆盖所有 `common_math.h` 和 `foc_math.h` 公开函数
- 补全 `test_pi.c` —— 覆盖分饱和、积分钳位、零参数保护
- 新增 `test_filter.c` —— 低通滤波器频响验证
- 新增 `test_trajectory.c` —— 斜坡/梯形轨迹生成
- 新增 `test_torque.c` —— MTPA/弱磁/电流圆限幅

**改动文件**:
```
新增: Tests/host/test_filter.c
新增: Tests/host/test_trajectory.c
新增: Tests/host/test_torque.c
修改: Tests/host/test_math.c
修改: Tests/host/test_pi.c
修改: Tests/host/test_transforms.c
修改: Tests/host/test_modulation.c
修改: Tests/host/test_current_sense.c
修改: Tests/host/test_safety.c
```

**验证**: `run_tests.ps1` 输出 >500 PASS

### 1.6 GCC 编译兼容性

**组件**:
- 修复 ARMCC 特定语法（`__attribute__`, `__packed`, `__align` 等）
- 编写 `Build/GCC/Makefile`
- 编写 `Build/GCC/STM32G431CBUX.ld` 链接脚本
- 编写 `Build/GCC/startup_stm32g431xx.s`（或从 CMSIS 获取）
- CI 同时编译 Keil 和 GCC 目标

**改动文件**:
```
新增: Build/GCC/Makefile
新增: Build/GCC/STM32G431CBUX.ld
新增: Build/GCC/startup_stm32g431xx.s
可能修改: App/**/*.h (兼容性宏)
```

**验证**: `make -C Build/GCC` 零错误零警告

---

## Phase 2: 编码器驱动

**目标**: 建立有感闭环真值基准
**预估时间**: 1-2 周
**依赖**: Phase 1（测试框架就绪）

### 2.1 硬件抽象接口

**组件**:
- `foc_encoder.h` 定义编码器类型枚举和统一接口
- 编码器配置结构体（ABZ 线数、SPI 协议类型、零偏角度）
- `foc_port_t` 扩展：新增编码器读取回调

```c
typedef enum {
    FOC_ENCODER_TYPE_NONE  = 0,
    FOC_ENCODER_TYPE_ABZ   = 1,
    FOC_ENCODER_TYPE_SPI   = 2,
} foc_encoder_type_t;

typedef struct {
    float angle_rad;       // 电角度（已乘极对数）
    float speed_rad_s;     // 电角速度
    uint32_t raw_counts;   // 原始计数值
    bool valid;            // 数据有效
    bool index_detected;   // Z 信号已检测
} foc_encoder_output_t;
```

**改动文件**:
```
新增: App/FOC/Sensor/Inc/foc_encoder.h
新增: App/FOC/Sensor/Src/foc_encoder.c
修改: App/FOC/Inc/foc_types.h (新增编码器类型枚举)
修改: App/FOC/Inc/foc_motor.h (扩展 foc_motor_config_t)
```

**验证**: PC 端单元测试验证接口和状态转换

### 2.2 ABZ 增量编码器

**组件**:
- TIM 编码器模式配置（在 `foc_platform_stm32g4.c` 中）
- ABZ 脉冲计数读取和溢出处理
- Z 信号 Index 校准
- M/T 法混合速度估算（高速用 M 法，低速用 T 法）
- 超时检测和故障上报

**改动文件**:
```
修改: App/FOC/Sensor/Src/foc_encoder.c (ABZ 实现)
修改: App/Platform/STM32G4/Src/foc_platform_stm32g4.c (TIM 配置)
修改: App/Platform/STM32G4/Inc/foc_platform_stm32g4.h (新增编码器端口)
修改: App/FOC/Inc/foc_port.h (如需要)
新增: Tests/host/test_encoder.c
```

**验证**:
- PC 测试：增量计数逻辑、M/T 法速度估算
- 上板：编码器原始计数随转动递增，Z 脉冲锁定角度

### 2.3 SPI 绝对值编码器

**组件**:
- SPI 收发抽象（通过 `foc_port_t` 新增 `spi_transfer` 回调）
- BISS-C 协议帧解析（默认，可扩展 T-format/SSI）
- 角度解算和多圈计数
- CRC 校验
- 通信超时和重试

**改动文件**:
```
修改: App/FOC/Sensor/Src/foc_encoder.c (SPI 绝对值实现)
修改: App/Platform/STM32G4/Src/foc_platform_stm32g4.c (SPI 配置)
修改: Tests/host/test_encoder.c (新增 SPI 测试)
```

**验证**: 上板读取绝对值角度，与 Hall 扇区一致

### 2.4 编码器校准

**组件**:
- 零偏校准流程（电机锁定到已知角度，记录编码器偏移）
- 线性度检查（旋转一周检查角度单调性）
- 编码器角度 vs Hall 扇区一致性验证

**改动文件**:
```
修改: App/FOC/Sensor/Src/foc_encoder.c
修改: App/FOC/Startup/Src/foc_startup.c (添加编码器校准阶段)
```

---

## Phase 3: Flash 参数管理系统

**目标**: 实现掉电安全、版本可追踪的参数存储
**预估时间**: 1-2 周
**依赖**: Phase 1（测试框架就绪）、可与 Phase 2 并行

### 3.1 Flash 抽象层

**组件**:
- `foc_nvm_port_t` —— 平台无关的 Flash 读写接口
- STM32G4 内部 Flash 驱动实现（页擦除、字写入）
- Flash 写入保护（写前关中断、写完恢复）

```c
typedef struct {
    bool (*unlock)(void);
    bool (*lock)(void);
    bool (*erase_page)(uint32_t page_addr);
    bool (*write_word)(uint32_t addr, uint32_t data);
    bool (*read)(uint32_t addr, uint8_t *buf, uint32_t len);
    uint32_t page_size;
    uint32_t start_addr;
    uint32_t total_size;
} foc_nvm_port_t;
```

**改动文件**:
```
新增: App/FOC/Inc/foc_nvm.h
新增: App/FOC/NVM/Src/foc_nvm.c
修改: App/Platform/STM32G4/Src/foc_platform_stm32g4.c
修改: App/FOC/Inc/foc_port.h (新增 nvm_port)
```

### 3.2 参数块管理

**组件**:
- 参数块头部结构：魔数、版本、CRC32、时间戳
- 双区交替写入（写满擦旧区）
- CRC32 校验逻辑（软件实现，预留硬件 CRC 加速桩）
- 写入事务状态机：IDLE → ERASE → WRITE → VERIFY → COMMIT
- 掉电恢复：启动时检查两个区，选择有效且版本更新的

**Flash 布局**:
```
Flash 末页 (2KB):
+------------------+
| Page0 Header     | 16 bytes
| Page0 Config     | sizeof(foc_motor_config_t)
| Page0 Factory    | sizeof(foc_motor_config_t)  [出厂备份，永不覆盖]
| Page0 Reserved   |
+------------------+
| Page1 Header     | 16 bytes
| Page1 Config     | sizeof(foc_motor_config_t)
| Page1 Factory    | sizeof(foc_motor_config_t)  [出厂备份，永不覆盖]
| Page1 Reserved   |
+------------------+
```

**改动文件**:
```
修改: App/FOC/NVM/Src/foc_nvm.c
新增: Tests/host/test_flash_params.c
```

### 3.3 版本迁移

**组件**:
- `foc_nvm_migrate()` —— 根据版本号差异修补参数
- 迁移函数注册表：每个版本变更对应一个回调
- 出厂恢复：`foc_nvm_restore_factory()` 用出厂块覆盖当前配置

**改动文件**:
```
修改: App/FOC/NVM/Src/foc_nvm.c
```

### 3.4 Python 参数工具

**组件**:
- `Tools/param_gen.py` —— 从默认值生成 `.bin` 参数镜像
- `Tools/flash_tool.py` —— 通过串口烧录参数到目标板
- 参数文件格式：JSON 定义 → `.bin` 镜像

**改动文件**:
```
新增: Tools/param_gen.py
新增: Tools/flash_tool.py
新增: Tools/param_template.json
```

---

## Phase 4: SMO 滑模观测器

**目标**: 中高速无感运行，角度误差 < 5° 电角度
**预估时间**: 2-3 周
**依赖**: Phase 2 编码器驱动（作为真值对比基准）

### 4.1 SMO 核心算法

**组件**:
- 电流观测器（αβ 坐标系）
- 滑模控制律 `k_slide * sign(i_est - i_meas)`
- 反电动势低通滤波器
- 二阶 PLL 角度/速度提取
- 参数配置结构体

**滑模观测器方程**:
```
d(iα_est)/dt = (vα - R*iα_est) / L + k_slide * sign(iα_est - iα)
d(iβ_est)/dt = (vβ - R*iβ_est) / L + k_slide * sign(iβ_est - iβ)

eα = LPF(k_slide * sign(iα_est - iα))
eβ = LPF(k_slide * sign(iβ_est - iβ))

ω_est = PLL(eα, eβ)   // 二阶 PLL
θ_est = ∫ ω_est dt
```

**改动文件**:
```
新增: App/FOC/Observer/Inc/foc_observer_smo.h
新增: App/FOC/Observer/Src/foc_observer_smo.c
修改: App/FOC/Observer/Src/foc_observer.c (注册 SMO 到统一调度)
修改: App/FOC/Config/Inc/foc_config.h (新增 SMO 配置选项)
新增: Tests/host/test_observer_smo.c
新增: Tests/sil/sil_smo_validate.c
```

### 4.2 稳定性检测与失锁保护

**组件**:
- 连续稳定样本计数器
- PLL 误差阈值检测
- 低速冻结逻辑（ω < 5% 额定转速 → valid = false）
- 失锁后自动复位和重试

**改动文件**:
```
修改: App/FOC/Observer/Src/foc_observer_smo.c
修改: Tests/host/test_observer_smo.c
```

### 4.3 参数自整定

**组件**:
- 在线电阻估算（稳态 d 轴电压方程）
- 在线电感估算（d 轴电流纹波分析）
- 滑模增益自动调整（根据电流噪声水平）

**改动文件**:
```
修改: App/FOC/Observer/Src/foc_observer_smo.c
新增: App/FOC/Observer/Src/foc_observer_smo_tune.c
```

---

## Phase 5: HFI 高频注入观测器

**目标**: 零速/低速无感运行，带载启动
**预估时间**: 3-4 周
**依赖**: Phase 4 SMO 完成（用于中高速切换对比）

### 5.1 高频电压注入

**组件**:
- 旋转高频电压信号生成（叠加在 d 轴参考电压上）
- 注入频率和幅值可配置
- 注入电压安全限幅（防止饱和）

**HFI 注入方程**:
```
vd_hfi = V_inj * cos(2π * f_inj * t)   // 正弦注入到 d 轴
vq_hfi = 0

// 注入电压叠加到控制输出电压上
vd_out = vd_pi + vd_hfi
vq_out = vq_pi
```

**改动文件**:
```
新增: App/FOC/Observer/Inc/foc_observer_hfi.h
新增: App/FOC/Observer/Src/foc_observer_hfi.c
修改: App/FOC/Observer/Src/foc_observer.c (注册 HFI)
修改: App/FOC/Control/Src/foc_control.c (注入电压叠加)
修改: App/FOC/Config/Inc/foc_config.h (新增 HFI 配置)
新增: Tests/host/test_observer_hfi.c
```

### 5.2 信号解调

**组件**:
- BPF 带通滤波器（提取 f_inj 分量）
- 同步检波（乘以同频参考信号）
- 位置误差信号提取：`ε = BPF(iqh) * cos(2π*f_inj*t)`
- 位置跟踪观测器（PLL）

**改动文件**:
```
修改: App/FOC/Observer/Src/foc_observer_hfi.c
```

### 5.3 极性辨识

**组件**:
- 二次脉冲注入法判断 NS 极
- d 轴电流响应正负方向分析
- 极性校正（+π 偏移补偿）

**改动文件**:
```
修改: App/FOC/Observer/Src/foc_observer_hfi.c
```

### 5.4 HFI → SMO 平滑切换

**组件**:
- 混合权重函数（速度相关）
- 低速全 HFI → 过渡区混合 → 高速全 SMO
- 切换滞后防止反复跳变

```
ω < ω1:               weight_hfi = 1.0, weight_smo = 0.0
ω1 < ω < ω2:         weight_hfi = (ω2-ω)/(ω2-ω1), weight_smo = 1-weight_hfi
ω > ω2:               weight_hfi = 0.0, weight_smo = 1.0

θ_est = weight_hfi * θ_hfi + weight_smo * θ_smo
```

**改动文件**:
```
修改: App/FOC/Observer/Src/foc_observer.c (混合逻辑)
新增: Tests/sil/sil_hfi_smo_transition.c
```

---

## Phase 6: CANopen/CiA402

**目标**: 标准工业机器人通信协议
**预估时间**: 3-5 周
**依赖**: Phase 1-5 完成（固件核心功能稳定）

### 6.1 CANopen 协议核心

**组件**:
- NMT 从站状态机（Initialization → Pre-Operational → Operational → Stopped）
- 对象字典基础设施（静态表 + 运行时访问函数）
- SDO 加速传输服务
- PDO 映射和传输类型
- 心跳生产者 + 消费者
- 节点守护（可选）

**对象字典范围（CiA402 最小子集）**:
```
0x1000: 设备类型
0x1001: 错误寄存器
0x1003: 预定义错误字段
0x1005: COB-ID SYNC
0x1008: 设备名称
0x1009: 硬件版本
0x100A: 软件版本
0x1014: COB-ID EMCY
0x1017: 生产者心跳时间
0x1018: 标识对象
0x1400-1403: RPDO 通信参数
0x1600-1603: RPDO 映射参数
0x1800-1803: TPDO 通信参数
0x1A00-1A03: TPDO 映射参数
0x6040: 控制字
0x6041: 状态字
0x6060: 操作模式
0x6061: 运行模式显示
0x6064: 位置实际值
0x606C: 速度实际值
0x6071: 目标转矩
0x6077: 转矩实际值
0x607A: 目标位置
0x60FF: 目标速度
```

**改动文件**:
```
新增: App/Protocol/CANopen/Inc/co_core.h
新增: App/Protocol/CANopen/Inc/co_od.h
新增: App/Protocol/CANopen/Inc/co_nmt.h
新增: App/Protocol/CANopen/Inc/co_pdo.h
新增: App/Protocol/CANopen/Inc/co_sdo.h
新增: App/Protocol/CANopen/Inc/co_emcy.h
新增: App/Protocol/CANopen/Src/co_core.c
新增: App/Protocol/CANopen/Src/co_od.c
新增: App/Protocol/CANopen/Src/co_nmt.c
新增: App/Protocol/CANopen/Src/co_pdo.c
新增: App/Protocol/CANopen/Src/co_sdo.c
新增: App/Protocol/CANopen/Src/co_emcy.c
新增: Tests/host/test_canopen.c
```

### 6.2 FDCAN 驱动适配

**组件**:
- STM32G4 FDCAN 配置（通过 `foc_port_t` 新增 FDCAN 回调）
- CAN 消息收发队列
- COB-ID 过滤

**改动文件**:
```
修改: App/Platform/STM32G4/Src/foc_platform_stm32g4.c
修改: App/FOC/Inc/foc_port.h (新增 FDCAN 回调)
```

### 6.3 CiA402 驱动子协议

**组件**:
- CiA402 状态机（Not Ready → Switch On Disabled → Ready → Switched On → Operation Enabled）
- 操作模式支持：PP（轮廓位置）、PV（轮廓速度）、PT（轮廓转矩）、CSP（循环同步位置）
- 控制字/状态字映射到 `foc_motor_t` 的 `run_request` / `fault_flags` / `telemetry`

**改动文件**:
```
新增: App/Protocol/CANopen/Inc/co_cia402.h
新增: App/Protocol/CANopen/Src/co_cia402.c
修改: App/FOC/Runtime/Src/foc_motor.c (CANopen 运行命令接入)
```

### 6.4 EMCY 和故障映射

**组件**:
- FOC 故障码 → CANopen 错误码映射表
- EMCY 报文自动触发（故障锁存时立即发送）
- 错误历史记录

**改动文件**:
```
修改: App/Protocol/CANopen/Src/co_emcy.c
修改: App/FOC/Safety/Src/foc_safety.c (故障锁存时触发 EMCY)
```

### 6.5 EDS 文件生成

**组件**:
- `Tools/canopen_eds_gen.py` —— 从对象字典定义生成 EDS 文件
- 模板驱动的 EDS 生成

**改动文件**:
```
新增: Tools/canopen_eds_gen.py
```

---

## Phase 7: 工具链收尾

**目标**: 完善的开发和调试工具，所有模块 "已实现"
**预估时间**: 1-2 周
**依赖**: Phase 1-6

### 7.1 GCC 构建完善

**组件**:
- 补全 `Build/GCC/Makefile`（所有源文件，链接脚本，hex/bin 生成）
- `make flash` —— OpenOCD/STM32CubeProgrammer 命令行烧录
- `make test` —— 编译并运行主机测试
- `make coverage` —— 生成 gcov 覆盖率报告

**改动文件**:
```
修改: Build/GCC/Makefile
新增: Build/GCC/openocd.cfg
```

### 7.2 UART CLI 调试接口

**组件**:
- 统一命令解析框架
- 运行时读写变量（类似 Keil Watch，但通过串口）
- 故障历史查看
- 参数在线修改（暂存，不写入 Flash）

**改动文件**:
```
新增: App/Common/Inc/cli.h
新增: App/Common/Src/cli.c
修改: Core/Src/main.c (后台轮询 CLI)
新增: Tests/host/test_cli.c
```

### 7.3 遥测流

**组件**:
- 低频遥测输出（UART 或 CAN PDO 轮询）
- 可选：二进制协议（更紧凑）或 ASCII 协议（人类可读）
- 关键变量：id, iq, speed, angle, v_bus, duty, temp, faults

**改动文件**:
```
新增: App/FOC/Inc/foc_telemetry.h
新增: App/FOC/Telemetry/Src/foc_telemetry.c
```

### 7.4 文档补全

**组件**:
- 更新 `BUILD_STATUS.md` 所有模块为 "已实现"
- 补写 SMO/HFI/CANopen 的详细设计文档
- 更新 `FLOW.md` 添加新模块的数据流

**改动文件**:
```
修改: App/FOC/BUILD_STATUS.md
修改: App/FOC/FLOW.md
新增: docs/SPEC_SMO.md
新增: docs/SPEC_HFI.md
新增: docs/SPEC_CANOPEN.md
修改: README.md
修改: docs/FOC_PROJECT_GUIDE.md
```

---

## 风险与缓解（跨阶段）

| 风险 | 阶段 | 概率 | 缓解 |
|---|---|---|---|
| SIL 模型与真实电机偏差大 | P1 | 中 | 用真实电机参数标定 SIL 模型 |
| 编码器 SPI 时序问题 | P2 | 中 | 先用逻辑分析仪确认 SPI 波形 |
| Flash 擦写寿命不够 | P3 | 低 | STM32G4 内部 Flash 10k 次擦写，配合双区磨损均衡足够 |
| SMO 低速震荡 | P4 | 高 | 低速冻结 + HFI 接力，不要求在零速跑 SMO |
| HFI 注入导致可听噪声 | P5 | 高 | 注入频率 > 1kHz 避开人耳敏感区 |
| CANopen 自研栈 bug 多 | P6 | 中 | Phase 6 开始时先评估 CANopenNode 移植成本 |
| GCC/ARMCC 行为不一致 | P7 | 中 | Phase 1 提前发现，CI 双编译 |

---

## 关键接口边界（跨阶段约束）

在整个实施过程中，以下接口必须保持稳定。修改它们需要更新所有阶段：

```
foc_port_t          → 所有阶段共享的硬件抽象接口
foc_motor_config_t  → Phase 3 (Flash) 会定义其持久化布局，Phase 2/4/5/6 会扩展它
foc_observer_output_t → Phase 4 (SMO) 和 Phase 5 (HFI) 共用，Phase 1 会先做 SIL 桩
foc_safety_input_t  → Phase 2 (编码器) 扩展传感器字段，Phase 4/5 扩展观测器字段
```

---

## 验证检查点

| 检查点 | 何时 | 标准 |
|---|---|---|
| CP-1 | P1 完成 | `run_tests.ps1` >500 PASS, `make -C Build/GCC` 零错误 |
| CP-2 | P2 完成 | 编码器角度与 Hall 扇区一致，速度估算无跳变 |
| CP-3 | P3 完成 | 掉电 100 次参数无损，版本迁移正确 |
| CP-4 | P4 完成 | SMO vs 编码器角度误差 < 5° |
| CP-5 | P5 完成 | HFI 零速带载启动，H→S 切换无冲击 |
| CP-6 | P6 完成 | CANopen 一致性测试基本项通过 |
| CP-7 | P7 完成 | 全部文档更新，BUILD_STATUS 全部为已实现 |

---

> **下一步**: 进入 **Phase 3: Tasks** —— 将每个阶段的组件分解为可执行的任务卡片，包含验收标准和验证命令。
