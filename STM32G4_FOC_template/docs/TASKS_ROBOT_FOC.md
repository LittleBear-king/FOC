# Tasks: 机器人关节 FOC 固件 — 可执行任务列表

版本: 1.0 | 日期: 2026-06-13 | 基于 PLAN_ROBOT_FOC.md

任务状态: `[ ]` 待开始 | `[~]` 进行中 | `[x]` 已完成

---

## Phase 1: PC 测试框架 + 代码重构

---

### T1.1: 集成 Unity 测试框架

- [ ] **Task**: 下载 Unity 框架并集成到 `Tests/unity/`
  - **Acceptance**: `Tests/unity/unity.c` 和 `unity.h` 就位，`run_tests.ps1` 能编译并运行一个空测试集
  - **Verify**: `.\Tests\host\run_tests.ps1` 输出 `PASS: 0 checks`
  - **Files**:
    ```
    + Tests/unity/unity.c
    + Tests/unity/unity.h
    + Tests/host/test_main.c (Unity runner)
    M Tests/host/run_tests.ps1
    ```

---

### T1.2: 拆分 test_math.c

- [ ] **Task**: 从 `test_foc.c` 拆出数学测试，迁移到 Unity 断言
  - **Acceptance**: `test_angle_wrap()` 和坐标变换测试迁移完毕，现有断言数不丢失
  - **Verify**: `.\Tests\host\run_tests.ps1` 数学相关断言全部通过
  - **Files**:
    ```
    + Tests/host/test_math.c
    - Tests/host/test_foc.c (摘除数学测试)
    ```

---

### T1.3: 拆分 test_pi.c + test_transforms.c

- [ ] **Task**: 拆出 PI 控制器和坐标变换测试
  - **Acceptance**: PI 抗饱和、限幅、积分钳位测试全部迁移
  - **Verify**: PI 和变换相关断言全部通过，覆盖率 100%
  - **Files**:
    ```
    + Tests/host/test_pi.c
    + Tests/host/test_transforms.c
    - Tests/host/test_foc.c (摘除对应测试)
    ```

---

### T1.4: 拆分 test_modulation.c + test_current_sense.c

- [ ] **Task**: 拆出调制和电流采样测试
  - **Acceptance**: SVPWM/DPWM/SinePWM 边界测试、2/3 电阻采样测试迁移完毕
  - **Verify**: 调制和电流采样断言全部通过
  - **Files**:
    ```
    + Tests/host/test_modulation.c
    + Tests/host/test_current_sense.c
    - Tests/host/test_foc.c (摘除对应测试)
    ```

---

### T1.5: 拆分 test_safety.c + 删除旧文件

- [ ] **Task**: 拆出安全模块测试，删除 `test_foc.c`
  - **Acceptance**: 母线/过流/Break/I²t/NaN 故障注入测试全部迁移，原有 147 条断言无丢失
  - **Verify**: `.\Tests\host\run_tests.ps1` 输出 `PASS: 147 checks`（或更多）
  - **Files**:
    ```
    + Tests/host/test_safety.c
    D Tests/host/test_foc.c
    M Tests/host/run_tests.ps1 (更新源文件列表)
    ```

---

### T1.6: 新增 test_filter.c + test_trajectory.c

- [ ] **Task**: 为滤波器和轨迹模块编写新测试
  - **Acceptance**: 低通滤波器频响验证、斜坡发生器起点/终点/速率正确、梯形轨迹位置/速度曲线
  - **Verify**: 新增 >40 条断言
  - **Files**:
    ```
    + Tests/host/test_filter.c
    + Tests/host/test_trajectory.c
    M App/Common/Src/common_filter.c (如需暴露测试桩)
    M App/FOC/Control/Src/foc_trajectory.c (如需暴露测试桩)
    ```

---

### T1.7: 新增 test_torque.c + test_observer_stub.c

- [ ] **Task**: 为转矩策略和观测器桩编写测试
  - **Acceptance**: MTPA 解析解、弱磁过渡、电流圆限幅、Flux+PLL 收敛验证
  - **Verify**: 新增 >60 条断言，`run_tests.ps1` 总计 >250 PASS
  - **Files**:
    ```
    + Tests/host/test_torque.c
    + Tests/host/test_observer_stub.c
    ```

---

### T1.8: 构建 SIL PMSM 电机模型

- [ ] **Task**: 实现 PMSM dq 轴电机模型，与 MATLAB 同参数对比
  - **Acceptance**: 开环电压激励下，id/iq/ω/θ 四个状态量与 MATLAB simulink 误差 < 0.01%
  - **Verify**: 运行 `.\Tests\sil\run_sil.ps1` 对比脚本
  - **Files**:
    ```
    + Tests/sil/sil_types.h
    + Tests/sil/sil_motor_model.h
    + Tests/sil/sil_motor_model.c
    + Tests/sil/sil_math_compare.h
    + Tests/sil/sil_math_compare.c
    + Tests/sil/run_sil.ps1
    ```

---

### T1.9: 构建 SIL 逆变器模型

- [ ] **Task**: 实现三相逆变器模型（理想 + 死区 + 饱和）
  - **Acceptance**: SVPWM 占空比 → 三相电压 → αβ 电压的变换精度 < 0.1%，死区效应可观测
  - **Verify**: 直流母线电压恒定时输出 αβ 电压与理论值对比
  - **Files**:
    ```
    + Tests/sil/sil_inverter_model.h
    + Tests/sil/sil_inverter_model.c
    ```

---

### T1.10: SIL 电流环闭环仿真

- [ ] **Task**: 连接电流 PI → 逆变器模型 → 电机模型 → 电流采样，形成闭环
  - **Acceptance**: 电流环带宽与 MATLAB 对比误差 < 1%，阶跃响应超调误差 < 2%
  - **Verify**: `.\Tests\sil\run_sil.ps1` 输出电流环仿真结果表
  - **Files**:
    ```
    + Tests/sil/sil_current_loop.c
    M Tests/sil/run_sil.ps1
    ```

---

### T1.11: SIL 速度环闭环仿真

- [ ] **Task**: 在电流环外叠加速度环，形成双环 SIL 仿真
  - **Acceptance**: 速度阶跃响应与 MATLAB 对比误差 < 2%
  - **Verify**: 运行速度环仿真，输出上升时间/超调量/稳态误差
  - **Files**:
    ```
    + Tests/sil/sil_speed_loop.c
    M Tests/sil/run_sil.ps1
    ```

---

### T1.12: GCC 编译兼容性修复

- [ ] **Task**: 修复代码中 ARMCC 特定语法，编写 GCC Makefile
  - **Acceptance**: `make -C Build/GCC` 零错误零警告，生成的 .hex 与 Keil 版本字节一致
  - **Verify**: 编译输出和链接 map 文件检查
  - **Files**:
    ```
    + Build/GCC/Makefile
    + Build/GCC/STM32G431CBUX.ld
    + Build/GCC/startup_stm32g431xx.s
    M App/**/*.h (兼容性宏，如 __attribute__ 替换)
    ```

---

### T1.13: CI 脚本 + test_runner 收尾

- [ ] **Task**: 整合所有测试到单一 runner，编写 CI 脚本
  - **Acceptance**: `.\Tests\host\run_tests.ps1` 输出 >500 PASS，`.\Tests\sil\run_sil.ps1` 输出仿真报告
  - **Verify**: 两脚本各运行 3 次，结果稳定一致
  - **Files**:
    ```
    M Tests/host/test_main.c
    M Tests/host/run_tests.ps1
    M Tests/sil/run_sil.ps1
    ```

**Phase 1 结束检查点 CP-1**: >500 PASS, `make -C Build/GCC` 零错误

---

## Phase 2: 编码器驱动

---

### T2.1: 编码器类型定义与接口设计

- [ ] **Task**: 定义 `foc_encoder_type_t`、`foc_encoder_config_t`、`foc_encoder_output_t`
  - **Acceptance**: 头文件通过编译，类型覆盖 ABZ/SPI/NONE
  - **Verify**: `Test/host/test_encoder.c` 编译通过
  - **Files**:
    ```
    + App/FOC/Sensor/Inc/foc_encoder.h
    M App/FOC/Inc/foc_types.h
    M App/FOC/Inc/foc_motor.h (扩展 config)
    + Tests/host/test_encoder.c (空骨架)
    ```

---

### T2.2: ABZ 编码器计数与溢出处理

- [ ] **Task**: 实现 ABZ 脉冲计数、方向判断、16/32 位溢出处理
  - **Acceptance**: 模拟 ABZ 脉冲序列，计数值和方向正确，溢出回绕正确
  - **Verify**: `test_encoder.c` 中 ABZ 测试全部通过
  - **Files**:
    ```
    + App/FOC/Sensor/Src/foc_encoder.c
    M Tests/host/test_encoder.c
    ```

---

### T2.3: ABZ 速度估算 (M/T 法)

- [ ] **Task**: 实现 M 法（高速）和 T 法（低速）+ 混合切换
  - **Acceptance**: 恒定输入频率下速度估算误差 < 1%，低速 T 法不跳变
  - **Verify**: 多频率点测试，绘制速度估算误差曲线
  - **Files**:
    ```
    M App/FOC/Sensor/Src/foc_encoder.c
    M Tests/host/test_encoder.c
    ```

---

### T2.4: 编码器零偏与 Z 脉冲校准

- [ ] **Task**: 实现零偏校准逻辑和 Z 脉冲 Index 对齐
  - **Acceptance**: 校准后角度误差 < 0.1° 机械角度
  - **Verify**: 模拟校准流程，验证 offset 被正确记录和应用
  - **Files**:
    ```
    M App/FOC/Sensor/Src/foc_encoder.c
    M App/FOC/Startup/Src/foc_startup.c (添加编码器校准状态)
    M Tests/host/test_encoder.c
    ```

---

### T2.5: SPI 绝对值编码器驱动

- [ ] **Task**: 实现 SPI 通信和 BISS-C 协议解析（默认）
  - **Acceptance**: 正确解析 BISS-C 帧（起始位、数据位、CRC、超时检测）
  - **Verify**: `test_encoder.c` 模拟 SPI 帧输入，验证角度解析
  - **Files**:
    ```
    M App/FOC/Sensor/Src/foc_encoder.c
    M App/FOC/Inc/foc_port.h (新增 spi_transfer 回调)
    M Tests/host/test_encoder.c
    ```

---

### T2.6: 编码器故障检测与 Hall 一致性

- [ ] **Task**: 实现编码器超时、CRC 失败、Hall/Encoder 角度不一致检测
  - **Acceptance**: 故障条件下 `valid=false`，Hall vs Encoder 角度偏差 >15° 时产生 warning
  - **Verify**: 故障注入测试覆盖所有检测路径
  - **Files**:
    ```
    M App/FOC/Sensor/Src/foc_encoder.c
    M Tests/host/test_encoder.c
    ```

---

### T2.7: STM32G4 平台层编码器适配

- [ ] **Task**: 在 `foc_platform_stm32g4.c` 中实现 TIM 编码器模式和 SPI 读取
  - **Acceptance**: 真实编码器连接后，原始计数随转动变化
  - **Verify**: 上板 Keil Watch 查看编码器 raw_counts
  - **Files**:
    ```
    M App/Platform/STM32G4/Src/foc_platform_stm32g4.c
    M App/Platform/STM32G4/Inc/foc_platform_stm32g4.h
    M Core/Src/main.c (MX_TIM 编码器模式初始化)
    ```

---

### T2.8: 编码器接入 FOC 快环

- [ ] **Task**: 将编码器输出接入 `foc_motor_on_current_sample` 的反馈路径
  - **Acceptance**: `FOC_CFG_FEEDBACK_SOURCE = ENCODER` 时可闭环运行
  - **Verify**: 上板有感闭环，编码器角度替代 Hall 角度
  - **Files**:
    ```
    M App/FOC/Runtime/Src/foc_motor.c
    M App/FOC/Startup/Src/foc_startup.c
    M App/FOC/Config/Inc/foc_config.h
    ```

**Phase 2 结束检查点 CP-2**: 编码器有感闭环运行，角度与 Hall 一致

---

## Phase 3: Flash 参数管理系统

---

### T3.1: NVM 抽象接口设计

- [ ] **Task**: 定义 `foc_nvm_port_t`，编写平台无关的 Flash 管理逻辑
  - **Acceptance**: `foc_nvm.h` 编译通过，接口覆盖 erase/write/read/lock/unlock
  - **Verify**: `test_flash_params.c` 编译通过（用 mock_nvm_port）
  - **Files**:
    ```
    + App/FOC/Inc/foc_nvm.h
    + App/FOC/NVM/Src/foc_nvm.c
    + Tests/host/test_flash_params.c (空骨架)
    ```

---

### T3.2: 参数块头部与 CRC32

- [ ] **Task**: 实现参数块头部结构、CRC32 计算和校验
  - **Acceptance**: CRC32 在校验正确/错误/损坏三种场景下行为正确
  - **Verify**: `test_flash_params.c` CRC 测试通过
  - **Files**:
    ```
    M App/FOC/NVM/Src/foc_nvm.c
    + App/Common/Inc/common_crc.h
    + App/Common/Src/common_crc.c
    M Tests/host/test_flash_params.c
    ```

---

### T3.3: 双区 Flash 管理

- [ ] **Task**: 实现 Page0/Page1 交替写入、擦除、选择逻辑
  - **Acceptance**: 写满后自动切换到另一区，旧区正确擦除；掉电恢复选择最新有效区
  - **Verify**: `test_flash_params.c` 模拟多次写入和掉电恢复场景
  - **Files**:
    ```
    M App/FOC/NVM/Src/foc_nvm.c
    M Tests/host/test_flash_params.c
    ```

---

### T3.4: 版本迁移与出厂恢复

- [ ] **Task**: 实现版本号比较、迁移函数调用链、出厂参数恢复
  - **Acceptance**: 旧版本参数加载后正确迁移到新版本；出厂恢复后参数与出厂值完全一致
  - **Verify**: 准备两个版本的定义文件，模拟跨版本升级
  - **Files**:
    ```
    M App/FOC/NVM/Src/foc_nvm.c
    M App/FOC/Inc/foc_nvm.h
    M Tests/host/test_flash_params.c
    ```

---

### T3.5: STM32G4 Flash 驱动

- [ ] **Task**: 实现 STM32G4 内部 Flash 的解锁/擦除/写入/锁定
  - **Acceptance**: 写入一个字后读回一致，页擦除后全为 0xFF
  - **Verify**: 上板 Keil Watch 查看 Flash 地址内容
  - **Files**:
    ```
    M App/Platform/STM32G4/Src/foc_platform_stm32g4.c
    M App/Platform/STM32G4/Inc/foc_platform_stm32g4.h
    ```

---

### T3.6: Flash 参数接入启动流程

- [ ] **Task**: 在 `foc_motor_init` 前加载 Flash 参数，失败时回退到默认值
  - **Acceptance**: 修改参数后重新上电，参数保持修改后的值；擦除 Flash 后上电，使用默认值
  - **Verify**: 上板修改参数 → 掉电 → 上电 → 参数一致
  - **Files**:
    ```
    M App/FOC/Runtime/Src/foc_motor.c
    M Core/Src/main.c
    ```

---

### T3.7: Python 参数工具

- [ ] **Task**: 实现 `param_gen.py` 和 `flash_tool.py`
  - **Acceptance**: 能生成 .bin 参数镜像，通过串口烧录到目标板
  - **Verify**: 生成 → 烧录 → 上板读回 → 参数一致
  - **Files**:
    ```
    + Tools/param_gen.py
    + Tools/flash_tool.py
    + Tools/param_template.json
    ```

**Phase 3 结束检查点 CP-3**: 掉电 100 次参数无损，版本迁移正确

---

## Phase 4: SMO 滑模观测器

---

### T4.1: SMO 数据结构与初始化

- [ ] **Task**: 定义 `foc_observer_smo_t` 和 `foc_observer_smo_config_t`
  - **Acceptance**: 结构体能容纳所有 SMO 状态变量，初始化后状态合理
  - **Verify**: `test_observer_smo.c` 编译并运行初始化测试
  - **Files**:
    ```
    + App/FOC/Observer/Inc/foc_observer_smo.h
    + App/FOC/Observer/Src/foc_observer_smo.c (初始化函数)
    + Tests/host/test_observer_smo.c (初始化测试)
    ```

---

### T4.2: 电流观测器

- [ ] **Task**: 实现 αβ 电流观测器（前向欧拉离散化）
  - **Acceptance**: 相同电压输入下，估算电流在 50 步内收敛到实际电流的 1% 以内
  - **Verify**: 固定电压输入，验证电流收敛速度和稳态精度
  - **Files**:
    ```
    M App/FOC/Observer/Src/foc_observer_smo.c
    M Tests/host/test_observer_smo.c
    ```

---

### T4.3: 滑模控制律 + 反电动势提取

- [ ] **Task**: 实现 `sign()` 滑模函数 + 低通滤波提取反电动势
  - **Acceptance**: 注入已知反电动势，LPF 输出在 10ms 内收敛到真实值的 5% 以内
  - **Verify**: 模拟不同频率的反电动势，验证 LPF 输出幅度和相位
  - **Files**:
    ```
    M App/FOC/Observer/Src/foc_observer_smo.c
    M Tests/host/test_observer_smo.c
    ```

---

### T4.4: PLL 锁相环

- [ ] **Task**: 实现二阶 PLL 从反电动势提取角度和速度
  - **Acceptance**: 固定频率反电动势输入，PLL 在 20ms 内锁定，稳态角度误差 < 2°
  - **Verify**: 扫频测试（1Hz-500Hz），绘制 PLL 锁定时间和稳态误差
  - **Files**:
    ```
    M App/FOC/Observer/Src/foc_observer_smo.c
    M Tests/host/test_observer_smo.c
    ```

---

### T4.5: 稳定性检测与保护

- [ ] **Task**: 实现连续稳定样本计数、PLL 误差阈值、低速冻结
  - **Acceptance**: 失稳时 `valid=false`；低速冻结阈值以下不输出；恢复稳定后 `valid=true`
  - **Verify**: 故障注入（反电动势跳变、除零、NaN）测试
  - **Files**:
    ```
    M App/FOC/Observer/Src/foc_observer_smo.c
    M Tests/host/test_observer_smo.c
    ```

---

### T4.6: SMO 注册到统一观测器调度

- [ ] **Task**: 在 `foc_observer.c` 中加入 SMO 调度路径
  - **Acceptance**: `FOC_CFG_OBSERVER_TYPE = SMO` 时，快环调用 SMO 而非 Flux+PLL
  - **Verify**: 上板编码器对比，确认 SMO 在快环中运行
  - **Files**:
    ```
    M App/FOC/Observer/Src/foc_observer.c
    M App/FOC/Observer/Inc/foc_observer.h
    M App/FOC/Config/Inc/foc_config.h
    ```

---

### T4.7: SMO SIL 验证

- [ ] **Task**: 将 SMO 接入 SIL 仿真，用 PMSM 模型验证全速度段性能
  - **Acceptance**: 10%-100% 额定转速范围内角度误差 < 5°，速度误差 < 2%
  - **Verify**: `.\Tests\sil\run_sil.ps1` 输出 SMO vs 真值对比报告
  - **Files**:
    ```
    + Tests/sil/sil_smo_validate.c
    M Tests/sil/run_sil.ps1
    ```

---

### T4.8: SMO 参数自整定

- [ ] **Task**: 实现在线电阻/电感估算和滑模增益自动调整
  - **Acceptance**: Rs 估算误差 < 10%，Ls 估算误差 < 15%
  - **Verify**: 不同电机参数组合下的自整定测试
  - **Files**:
    ```
    M App/FOC/Observer/Src/foc_observer_smo.c
    + App/FOC/Observer/Src/foc_observer_smo_tune.c
    M Tests/host/test_observer_smo.c
    ```

**Phase 4 结束检查点 CP-4**: SMO vs 编码器角度误差 < 5°

---

## Phase 5: HFI 高频注入观测器

---

### T5.1: HFI 数据结构与初始化

- [ ] **Task**: 定义 `foc_observer_hfi_t` 和 `foc_observer_hfi_config_t`
  - **Acceptance**: 结构体包含注入参数、BPF 状态、PLL 状态、极性状态
  - **Verify**: 初始化后状态变量在合理范围
  - **Files**:
    ```
    + App/FOC/Observer/Inc/foc_observer_hfi.h
    + App/FOC/Observer/Src/foc_observer_hfi.c
    + Tests/host/test_observer_hfi.c
    ```

---

### T5.2: 高频电压注入信号生成

- [ ] **Task**: 在 d 轴叠加旋转高频正弦电压
  - **Acceptance**: 注入信号频率/幅值可配置，总电压不超调制限幅
  - **Verify**: 频谱分析验证注入频率准确
  - **Files**:
    ```
    M App/FOC/Observer/Src/foc_observer_hfi.c
    M App/FOC/Control/Src/foc_control.c (注入叠加点)
    M Tests/host/test_observer_hfi.c
    ```

---

### T5.3: BPF 带通滤波器

- [ ] **Task**: 实现数字 BPF（IIR 二阶），提取 f_inj 分量
  - **Acceptance**: BPF 对 f_inj 增益 = 1.0，对 0Hz 和 2×f_inj 衰减 > 40dB
  - **Verify**: 扫频测试，验证 BPF 频响特性
  - **Files**:
    ```
    M App/FOC/Observer/Src/foc_observer_hfi.c
    M Tests/host/test_observer_hfi.c
    ```

---

### T5.4: 同步解调与位置误差提取

- [ ] **Task**: 实现同步检波，提取转子位置误差信号
  - **Acceptance**: 输入已知位置误差，解调输出与误差线性相关
  - **Verify**: 扫相位测试（-90° 到 +90°），验证误差信号线性度
  - **Files**:
    ```
    M App/FOC/Observer/Src/foc_observer_hfi.c
    M Tests/host/test_observer_hfi.c
    ```

---

### T5.5: HFI PLL 角度/速度提取

- [ ] **Task**: 实现 HFI 专用的位置跟踪 PLL
  - **Acceptance**: 固定角度输入下，PLL 收敛时间 < 50ms，稳态误差 < 5° 电角度
  - **Verify**: 阶跃和斜坡角度输入测试
  - **Files**:
    ```
    M App/FOC/Observer/Src/foc_observer_hfi.c
    M Tests/host/test_observer_hfi.c
    ```

---

### T5.6: NS 极性辨识

- [ ] **Task**: 实现二次脉冲注入法判断 NS 极
  - **Acceptance**: 正确判断 N/S 极，极性判断错误时角度补 +π
  - **Verify**: 正反安装编码器对比极性判断结果
  - **Files**:
    ```
    M App/FOC/Observer/Src/foc_observer_hfi.c
    M Tests/host/test_observer_hfi.c
    ```

---

### T5.7: HFI 注册到观测器调度

- [ ] **Task**: 在 `foc_observer.c` 中加入 HFI 调度路径
  - **Acceptance**: `FOC_CFG_OBSERVER_TYPE = HFI` 时启用 HFI
  - **Verify**: 上板编码器对比
  - **Files**:
    ```
    M App/FOC/Observer/Src/foc_observer.c
    M App/FOC/Observer/Inc/foc_observer.h
    M App/FOC/Config/Inc/foc_config.h
    ```

---

### T5.8: HFI → SMO 平滑切换

- [ ] **Task**: 实现速度相关混合权重，含切换滞后
  - **Acceptance**: 低速全 HFI → 过渡区混合 → 高速全 SMO，切换过程角度/电流无跳变
  - **Verify**: SIL 仿真升速全过程角度误差连续
  - **Files**:
    ```
    M App/FOC/Observer/Src/foc_observer.c
    + Tests/sil/sil_hfi_smo_transition.c
    M Tests/sil/run_sil.ps1
    ```

---

### T5.9: HFI SIL 验证

- [ ] **Task**: 用 SIL（含铁芯饱和效应的电机模型）验证 HFI 全流程
  - **Acceptance**: 零速带额定负载启动仿真成功，角度误差 < 10°
  - **Verify**: `.\Tests\sil\run_sil.ps1` 输出 HFI 仿真报告
  - **Files**:
    ```
    + Tests/sil/sil_hfi_validate.c
    M Tests/sil/sil_motor_model.c (添加饱和效应)
    M Tests/sil/run_sil.ps1
    ```

**Phase 5 结束检查点 CP-5**: HFI 零速带载启动，H→S 切换无冲击

---

## Phase 6: CANopen/CiA402

---

### T6.1: CANopen 技术选型评估

- [ ] **Task**: 评估 CANopenNode 移植 vs 自研的工作量，确定最终方向
  - **Acceptance**: 输出评估报告，包含移植步骤清单或自研设计
  - **Verify**: 技术评估文档
  - **Files**: `docs/SPEC_CANOPEN.md` 或 `docs/DECISION_CANOPEN.md`

---

### T6.2: CANopen 核心：NMT + 对象字典基础

- [ ] **Task**: 实现 NMT 从站状态机和对象字典基础设施
  - **Acceptance**: NMT 状态转换正确，对象字典可读写
  - **Verify**: `test_canopen.c` NMT 测试和 OD 访问测试通过
  - **Files**:
    ```
    + App/Protocol/CANopen/Inc/co_core.h
    + App/Protocol/CANopen/Inc/co_od.h
    + App/Protocol/CANopen/Inc/co_nmt.h
    + App/Protocol/CANopen/Src/co_core.c
    + App/Protocol/CANopen/Src/co_od.c
    + App/Protocol/CANopen/Src/co_nmt.c
    + Tests/host/test_canopen.c
    ```

---

### T6.3: SDO 服务

- [ ] **Task**: 实现 SDO 加速传输（最多 4 字节），支持读写对象字典
  - **Acceptance**: 上位机可通过 SDO 读写 `foc_motor_config_t` 中的参数
  - **Verify**: `test_canopen.c` SDO 协议测试
  - **Files**:
    ```
    + App/Protocol/CANopen/Inc/co_sdo.h
    + App/Protocol/CANopen/Src/co_sdo.c
    M Tests/host/test_canopen.c
    ```

---

### T6.4: PDO 映射与传输

- [ ] **Task**: 实现 TPDO1/2/3 和 RPDO1/2，支持动态映射
  - **Acceptance**: PDO 周期性传输遥测数据（id/iq/speed/pos），RPDO 接收控制命令
  - **Verify**: `test_canopen.c` PDO 映射和传输测试
  - **Files**:
    ```
    + App/Protocol/CANopen/Inc/co_pdo.h
    + App/Protocol/CANopen/Src/co_pdo.c
    M Tests/host/test_canopen.c
    ```

---

### T6.5: CiA402 驱动子协议

- [ ] **Task**: 实现 CiA402 状态机和控制字/状态字映射
  - **Acceptance**: 上位机可通过 CiA402 控制字启动/停止/清除故障
  - **Verify**: `test_canopen.c` CiA402 状态转换测试
  - **Files**:
    ```
    + App/Protocol/CANopen/Inc/co_cia402.h
    + App/Protocol/CANopen/Src/co_cia402.c
    M App/FOC/Runtime/Src/foc_motor.c (CANopen 命令接入)
    M Tests/host/test_canopen.c
    ```

---

### T6.6: 心跳与 EMCY

- [ ] **Task**: 实现心跳生产者、心跳消费者、EMCY 紧急报文
  - **Acceptance**: 心跳周期可配置，故障锁存时自动发送 EMCY
  - **Verify**: `test_canopen.c` 心跳和 EMCY 测试
  - **Files**:
    ```
    + App/Protocol/CANopen/Inc/co_emcy.h
    + App/Protocol/CANopen/Src/co_emcy.c
    M App/FOC/Safety/Src/foc_safety.c (故障触发 EMCY)
    M Tests/host/test_canopen.c
    ```

---

### T6.7: FDCAN 驱动适配

- [ ] **Task**: 在 `foc_port_t` 中新增 FDCAN 回调，STM32G4 平台层实现
  - **Acceptance**: CAN 总线收发正常，COB-ID 过滤正确
  - **Verify**: 上板 CAN 分析仪抓包验证
  - **Files**:
    ```
    M App/FOC/Inc/foc_port.h
    M App/Platform/STM32G4/Src/foc_platform_stm32g4.c
    M App/Platform/STM32G4/Inc/foc_platform_stm32g4.h
    ```

---

### T6.8: EDS 文件生成工具

- [ ] **Task**: 实现 `canopen_eds_gen.py`
  - **Acceptance**: 生成 EDS 文件可被主流 CANopen 配置工具导入
  - **Verify**: 导入到 CANopen 配置工具无报错
  - **Files**: `+ Tools/canopen_eds_gen.py`

**Phase 6 结束检查点 CP-6**: CANopen 一致性测试基本项通过

---

## Phase 7: 工具链收尾

---

### T7.1: GCC 构建完善

- [ ] **Task**: 补全 Makefile，添加 `make flash` / `make test` / `make coverage`
  - **Acceptance**: 一键编译、测试、烧录
  - **Verify**: `make -C Build/GCC flash` 成功烧录并运行
  - **Files**:
    ```
    M Build/GCC/Makefile
    + Build/GCC/openocd.cfg
    ```

---

### T7.2: UART CLI 调试接口

- [ ] **Task**: 实现统一命令解析框架和变量读写
  - **Acceptance**: 通过串口可读写 `g_foc_motor` 中任意变量，查看故障历史
  - **Verify**: 串口终端测试 `help` / `get` / `set` / `faults` 命令
  - **Files**:
    ```
    + App/Common/Inc/cli.h
    + App/Common/Src/cli.c
    M Core/Src/main.c
    + Tests/host/test_cli.c
    ```

---

### T7.3: 遥测流

- [ ] **Task**: 实现低频遥测输出（UART 或 CAN PDO）
  - **Acceptance**: 以 10-100 Hz 频率输出 id/iq/speed/angle/vbus/duty/temp/faults
  - **Verify**: 串口/CAN 终端接收遥测数据
  - **Files**:
    ```
    + App/FOC/Inc/foc_telemetry.h
    + App/FOC/Telemetry/Src/foc_telemetry.c
    M App/FOC/Runtime/Src/foc_motor.c
    ```

---

### T7.4: 文档补全

- [ ] **Task**: 更新所有 .md 文档，补写 SMO/HFI/CANopen 详细设计
  - **Acceptance**: `BUILD_STATUS.md` 全部为 "已实现"，每模块有对应设计文档
  - **Verify**: 文档审查
  - **Files**:
    ```
    M App/FOC/BUILD_STATUS.md
    M App/FOC/FLOW.md
    + docs/SPEC_SMO.md
    + docs/SPEC_HFI.md
    + docs/SPEC_CANOPEN.md
    M README.md
    M docs/FOC_PROJECT_GUIDE.md
    ```

---

### T7.5: 最终集成测试

- [ ] **Task**: 运行全部 PC 测试 + SIL 仿真 + 上板有感/无感全流程
  - **Acceptance**: SC-1 到 SC-10 全部满足
  - **Verify**: 交付检查清单逐项打勾
  - **Files**: 无新增（修复发现的问题）

**Phase 7 结束检查点 CP-7**: SC 1-10 全部达标

---

## 任务统计

| Phase | 任务数 | 预计文件改动 |
|---|---|---|
| P1 | 13 | ~30 文件 |
| P2 | 8 | ~12 文件 |
| P3 | 7 | ~12 文件 |
| P4 | 8 | ~12 文件 |
| P5 | 9 | ~12 文件 |
| P6 | 8 | ~16 文件 |
| P7 | 5 | ~14 文件 |
| **总计** | **58** | **~108 个文件改动** |

---

> **下一步**: 任务列表已就绪。说"**开始**"即进入 **Phase 4: Implement**，从 T1.1 开始逐个执行。
