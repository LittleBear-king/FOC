# Spec: 机器人关节 FOC 固件完整构建

版本: 1.0 | 日期: 2026-06-13 | 状态: 待审核

---

## 1. Objective（目标）

### 1.1 我们要构建什么

将 `STM32G4_FOC_template` 从一个首板验证级 FOC 模板，升级为**可直接用于机器人关节的工业级 FOC 固件**。

### 1.2 用户是谁

- 机器人关节电机控制工程师
- 后续接手此代码库的嵌入式开发人员
- 需要将固件迁移到非 STM32G4 芯片的团队

### 1.3 成功标准（可测试的条件）

| # | 条件 | 验证方式 |
|---|---|---|
| SC-1 | PC 端运行 `.\Tests\host\run_tests.ps1` 覆盖所有 FOC 模块，>500 条断言，一键通过 | CI 脚本 |
| SC-2 | SIL 闭环模型能运行完整电流环/速度环仿真，与 MATLAB/Simulink 对比误差 < 1% | SIL 测试 |
| SC-3 | 编码器 ABZ + SPI 绝对值编码器驱动通过真值对比测试 | 上板验证 |
| SC-4 | Flash 参数块支持 CRC 校验、版本迁移、出厂恢复，掉电后参数不丢失 | 掉电测试 |
| SC-5 | SMO 观测器在有感闭环对比下，中高速段角度误差 < 5° 电角度 | 编码器真值对比 |
| SC-6 | HFI 观测器在零速/低速段角度误差 < 10° 电角度，能带额定负载启动 | 编码器真值对比 |
| SC-7 | CANopen/CiA402 从站通过 CiA 一致性测试基本项 | CANopen 一致性工具 |
| SC-8 | 整个工程可用 GCC 编译（不含 Keil/ARMCC 特定语法） | GCC CI 编译 |
| SC-9 | 迁移到新 MCU 只需替换 `App/Platform/<MCU>` 和 `foc_motor_config_t` | 架构审查 |
| SC-10 | 所有模块接口有明确文档，无 HAL 头文件泄漏到 FOC 算法层 | 静态分析 |

---

## 2. Tech Stack（技术栈）

| 层级 | 技术选择 | 理由 |
|---|---|---|
| 目标 MCU | STM32G431（当前）/ 可迁移 | 用户当前硬件 |
| 编译工具链 | ARM MDK (Keil) + 未来 GCC | 用户指定，需双工具链兼容 |
| 语言 | C99 | 与现有代码一致 |
| 数学库 | CMSIS-DSP + 自研 `foc_math` | 可选的 CORDIC 加速桩 |
| 主机测试框架 | **Unity + 自定义 SIL harness** | 轻量、纯 C、与嵌入式生态契合 |
| CANopen 参考 | CANopenNode 或自研精简栈 | 待 Phase 6 决定 |
| 版本控制 | Git | 现有 |
| CI | PowerShell 脚本 + 未来 GitHub Actions | 渐进引入 |

### 为什么选 Unity 测试框架？

- 纯 C，零外部依赖，两个文件（`unity.c` + `unity.h`）即可集成
- STM32/嵌入式社区广泛使用，CMock 可直接生成 Mock
- 比 Google Test 轻量，不需要 C++ 编译器
- 既能在 PC 上跑，也能在 MCU 上做硬件在环测试
- SIL harness 基于现有 `foc_port_t` 抽象，在 PC 上模拟一个虚拟电机

---

## 3. Commands（命令）

```powershell
# === 主机测试 ===
# 运行全部单元测试
.\Tests\host\run_tests.ps1

# 仅运行数学库测试
.\Tests\host\run_tests.ps1 -Filter "math"

# 运行 SIL 闭环仿真
.\Tests\sil\run_sil.ps1

# 生成覆盖率报告（需要 gcov）
.\Tests\host\run_coverage.ps1

# === 编译 ===
# Keil MDK 编译
# 打开 MDK-ARM\STM32G4_GPIO.uvprojx → Rebuild all

# GCC 编译（Makefile）
make -C Build/GCC -j8

# GCC 编译 + 测试
make -C Build/GCC test

# === 代码质量 ===
# 静态分析（cppcheck）
cppcheck --enable=all --std=c99 App/

# 格式化检查
clang-format --dry-run --Werror App/**/*.c App/**/*.h

# === Flash 工具 ===
# 生成默认参数文件
python Tools/param_gen.py --default -o flash_defaults.bin

# 烧录参数块
python Tools/flash_tool.py --write flash_params.bin --port COM3
```

---

## 4. Project Structure（项目结构）

```text
STM32G4_FOC_template/
├─ App/
│  ├─ Common/                     [不变] 通用数学、PI、滤波、斜坡
│  ├─ FOC/
│  │  ├─ Inc/                     [不变] 公共 API
│  │  ├─ Config/                  [不变] 编译配置
│  │  ├─ Math/                    [不变] FOC 专用数学
│  │  ├─ Runtime/                 [不变] 顶层编排
│  │  ├─ Control/                 [扩展] +位置环前馈、S曲线轨迹
│  │  ├─ CurrentSense/            [扩展] +过采样、温漂补偿
│  │  ├─ Observer/
│  │  │  ├─ Inc/
│  │  │  │  ├─ foc_observer.h         [不变] 统一接口
│  │  │  │  ├─ foc_observer_smo.h     [新增] SMO 观测器
│  │  │  │  └─ foc_observer_hfi.h     [新增] HFI 观测器
│  │  │  └─ Src/
│  │  │      ├─ foc_observer.c        [不变] 调度器
│  │  │      ├─ foc_observer_smo.c    [新增] SMO 实现
│  │  │      └─ foc_observer_hfi.c    [新增] HFI 实现
│  │  ├─ Startup/                 [扩展] +HFI启动、编码器校准
│  │  ├─ Safety/                  [扩展] +动态降额、故障日志
│  │  ├─ Sensor/
│  │  │  ├─ Inc/
│  │  │  │  ├─ foc_hall.h             [不变]
│  │  │  │  └─ foc_encoder.h          [新增] 编码器驱动
│  │  │  └─ Src/
│  │  │      ├─ foc_hall.c            [不变]
│  │  │      └─ foc_encoder.c         [新增]
│  │  ├─ Calibration/             [扩展] +在线辨识状态机
│  │  └─ MultiAxis/               [扩展] +双轴同步
│  └─ Platform/
│     └─ STM32G4/                 [扩展] +编码器TIM、SPI、NVM
├─ Build/
│  └─ GCC/                        [新增] Makefile + 链接脚本
├─ Tests/
│  ├─ host/                       [扩展] 模块化单元测试
│  │  ├─ run_tests.ps1
│  │  ├─ test_main.c              [新增] Unity runner
│  │  ├─ test_math.c              [重构] 数学测试
│  │  ├─ test_pi.c                [重构] PI 测试
│  │  ├─ test_transforms.c        [重构] 变换测试
│  │  ├─ test_modulation.c        [重构] 调制测试
│  │  ├─ test_current_sense.c     [重构] 电流采样测试
│  │  ├─ test_safety.c            [重构] 安全测试
│  │  ├─ test_observer.c          [新增] 观测器测试
│  │  ├─ test_encoder.c           [新增] 编码器算法测试
│  │  ├─ test_flash_params.c      [新增] Flash参数测试
│  │  └─ test_canopen.c           [新增] CANopen协议测试
│  ├─ sil/                         [新增] SIL 闭环仿真
│  │  ├─ run_sil.ps1
│  │  ├─ sil_motor_model.c        PMSM 电机模型
│  │  ├─ sil_inverter_model.c     逆变器模型
│  │  ├─ sil_current_loop.c       电流环闭环仿真
│  │  └─ sil_speed_loop.c         速度环闭环仿真
│  └─ unity/                       [新增] Unity 测试框架
│      ├─ unity.c
│      └─ unity.h
├─ Tools/                          [新增]
│  ├─ param_gen.py                 Flash 参数文件生成
│  ├─ flash_tool.py                串口 Flash 烧录工具
│  └─ canopen_eds_gen.py           EDS 文件生成
├─ docs/
│  ├─ FOC_PROJECT_GUIDE.md
│  ├─ SPEC_ROBOT_FOC.md            [本文档]
│  ├─ SPEC_SMO.md                  [后续] SMO 详细设计
│  ├─ SPEC_HFI.md                  [后续] HFI 详细设计
│  └─ SPEC_CANOPEN.md              [后续] CANopen 详细设计
└─ .claude/                        Claude Code 配置
```

---

## 5. Code Style（代码风格）

### 5.1 命名约定

```c
// === 类型命名 ===
// 结构体: foc_<模块>_<用途>_t
typedef struct {
    float kp;
    float ki;
    float integral;
    float output_min;
    float output_max;
} foc_pidq_t;

// 枚举: foc_<模块>_<属性>_t
typedef enum {
    FOC_OBSERVER_TYPE_FLUX_PLL = 0,
    FOC_OBSERVER_TYPE_SMO      = 1,
    FOC_OBSERVER_TYPE_MRAS     = 2,
    FOC_OBSERVER_TYPE_HFI      = 3,
} foc_observer_type_t;

// === 函数命名 ===
// 公开API: foc_<模块>_<动作>()
void foc_observer_smo_init(foc_observer_smo_t *smo,
                           const foc_observer_smo_config_t *config);
float foc_observer_smo_run(foc_observer_smo_t *smo,
                           const foc_alpha_beta_t *i_ab,
                           const foc_alpha_beta_t *v_ab,
                           float dt);

// 内部函数: 加 static，不加模块前缀
static float smo_sliding_mode(foc_observer_smo_t *smo, float error);
static void smo_update_pll(foc_observer_smo_t *smo, float bemf_alpha, float bemf_beta);

// === 常量命名 ===
// 宏常量: FOC_<模块>_<名称>
#define FOC_SMO_MAX_ITERATIONS      16U
#define FOC_SMO_DEFAULT_K_SLIDE     0.5f
#define FOC_SMO_PLL_KP              100.0f
```

### 5.2 示例代码片段（目标风格）

```c
/**
 * @brief  SMO 滑模观测器主更新函数
 *
 * 使用电流误差的符号函数作为滑模控制律，估算反电动势，
 * 再通过 PLL 提取转子角度和速度。
 *
 * @param smo   SMO 观测器实例
 * @param i_ab  Clarke 变换后的 αβ 电流 (A)
 * @param v_ab  上一拍输出的 αβ 电压 (V)
 * @param dt    控制周期 (s)
 * @return      估算的电角速度 (rad/s)
 */
float foc_observer_smo_run(foc_observer_smo_t *smo,
                           const foc_alpha_beta_t *i_ab,
                           const foc_alpha_beta_t *v_ab,
                           float dt)
{
    float i_alpha_est, i_beta_est;
    float error_alpha, error_beta;
    float bemf_alpha, bemf_beta;

    /* 数值防护: 输入检查 */
    if (smo == NULL || i_ab == NULL || v_ab == NULL || dt <= 0.0f)
    {
        smo->output.valid = false;
        return 0.0f;
    }

    /* 步 1: 电流观测器更新 (前向欧拉) */
    i_alpha_est = smo->i_est.alpha
                + dt * (smo->inv_Ld * v_ab->alpha
                      - smo->R_over_L * smo->i_est.alpha
                      + smo->k_slide * signf(error_alpha));
    i_beta_est  = smo->i_est.beta
                + dt * (smo->inv_Lq * v_ab->beta
                      - smo->R_over_L * smo->i_est.beta
                      + smo->k_slide * signf(error_beta));

    /* 步 2: 估算反电动势 (低通滤波滑模输出) */
    error_alpha = i_alpha_est - i_ab->alpha;
    error_beta  = i_beta_est  - i_ab->beta;

    bemf_alpha = smo->lpf_alpha
               + dt * smo->lpf_cutoff
                     * (smo->k_slide * signf(error_alpha) - smo->lpf_alpha);
    bemf_beta  = smo->lpf_beta
               + dt * smo->lpf_cutoff
                     * (smo->k_slide * signf(error_beta) - smo->lpf_beta);

    /* 步 3: PLL 提取角度和速度 */
    smo_update_pll(smo, bemf_alpha, bemf_beta);

    /* 步 4: 稳定性检查和输出 */
    smo->i_est.alpha = i_alpha_est;
    smo->i_est.beta  = i_beta_est;
    smo->lpf_alpha = bemf_alpha;
    smo->lpf_beta  = bemf_beta;

    smo->output.angle_rad = common_math_wrap_pm_pi(smo->pll_angle);
    smo->output.speed_rad_s = smo->pll_speed;
    smo->output.valid = smo->stability_counter >= FOC_SMO_STABLE_THRESHOLD;

    return smo->output.speed_rad_s;
}
```

### 5.3 核心约定

- **每个 `.c` 配一个 `test_*.c`** —— 模块和测试一一对应
- **结构体初始化用 `{0}` 或 `memset`，不用部分初始化**
- **所有外部输入（ADC raw、配置参数）在模块入口做 `isfinite()` 检查**
- **`foc_port_t` 是唯一跨边界接口** —— 禁止 FOC 算法层直接 `#include "stm32g4xx_hal.h"`
- **错误码向上传播，不在模块内部死循环**
- **注释用中文或英文皆可，但要统一** —— 推荐公开 API 用中文，内部实现用英文

---

## 6. Testing Strategy（测试策略）

### 6.1 测试层级

| 层级 | 框架 | 位置 | 覆盖目标 | 运行频率 |
|---|---|---|---|---|
| **单元测试** | Unity (C) | `Tests/host/` | 每个数学函数、PI、变换、调制、安全状态机 | 每次提交 |
| **模块集成测试** | Unity (C) | `Tests/host/` | 电流采样链、观测器链、启动状态机 | 每次提交 |
| **SIL 闭环仿真** | C 模型 | `Tests/sil/` | 电流环带宽、速度环阶跃、弱磁过渡 | 每次 PR |
| **硬件在环 (HIL)** | 目标板 + 真实电机 | 上板 | 完整控制链、故障注入、耐久测试 | 里程碑 |

### 6.2 Unity 测试结构

```c
// Tests/host/test_smo.c
#include "unity.h"
#include "foc_observer_smo.h"

static foc_observer_smo_t smo;
static foc_observer_smo_config_t config;

void setUp(void)
{
    /* 每个测试前重置 SMO 状态 */
    config.R = 0.5f;
    config.Ld = 0.001f;
    config.Lq = 0.001f;
    config.flux_linkage = 0.01f;
    config.k_slide = 10.0f;
    config.lpf_cutoff = 1000.0f;
    config.pll_kp = 100.0f;
    config.pll_ki = 1000.0f;
    foc_observer_smo_init(&smo, &config);
}

void tearDown(void) { /* 无需清理 */ }

void test_smo_converges_to_known_bemf(void)
{
    /* 注入已知反电动势，验证 SMO 收敛 */
    foc_alpha_beta_t i_ab = {0.0f, 0.0f};
    foc_alpha_beta_t v_ab = {1.0f, 0.5f};

    for (int i = 0; i < 500; i++)
    {
        float speed = foc_observer_smo_run(&smo, &i_ab, &v_ab, 0.0001f);
        /* 应在 50ms 内收敛 */
    }

    TEST_ASSERT_TRUE(smo.output.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 250.0f, smo.output.speed_rad_s);
}

void test_smo_handles_null_input(void)
{
    float speed = foc_observer_smo_run(&smo, NULL, NULL, 0.0001f);
    TEST_ASSERT_FALSE(smo.output.valid);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, speed);
}

void test_smo_handles_nan_current(void)
{
    foc_alpha_beta_t i_ab = {NAN, 0.0f};
    foc_alpha_beta_t v_ab = {1.0f, 0.0f};
    float speed = foc_observer_smo_run(&smo, &i_ab, &v_ab, 0.0001f);
    TEST_ASSERT_FALSE(smo.output.valid);
}
```

### 6.3 SIL 仿真策略

- **PMSM 电机模型**: dq 轴电压方程 + 机械动力学方程，支持参数化
- **逆变器模型**: 理想逆变器 + 可配置死区 + 电压饱和
- **对比基准**: 同参数下与 MATLAB Simulink PMSM 模型对比
- **需要验证的场景**: 电流环阶跃、速度环斜坡、弱磁过渡、启动全过程

### 6.4 覆盖率目标

| 模块 | 行覆盖率 | 分支覆盖率 |
|---|---|---|
| Common (math, PI, filter) | 100% | 100% |
| FOC/Math (Clarke, Park, SVPWM) | 100% | 100% |
| FOC/Control (PID, 调制) | >95% | >90% |
| FOC/Observer (SMO, HFI, Flux+PLL) | >90% | >85% |
| FOC/Safety | 100% | 100% |
| FOC/Sensor (encoder, hall) | >90% | >85% |
| FOC/Startup | >90% | >85% |
| Platform/STM32G4 | >70% | >60% (硬件相关部分可低) |

---

## 7. Boundaries（边界）

### Always Do（始终执行）

- 测试先于代码 —— 新模块先写 `test_*.c`，再写实现
- PC 测试通过后才上板
- 所有配置数值集中在 `foc_motor_config_t` 或 `foc_config.h`，不散落在流程中
- 模块间通过 `foc_port_t` 和结构体传数据，不通过全局变量
- `isfinite()` 检查所有外部输入
- 错误路径必须有测试覆盖
- 提交前跑 `.\Tests\host\run_tests.ps1`

### Ask First（先问再改）

- 修改 `foc_port_t` 接口签名（影响所有平台层）
- 修改 `foc_motor_config_t` 结构体布局
- 添加新的编译依赖（包括 Unity 之外的第三方库）
- 修改 PWM/A 相电流/母线电压等硬件映射
- 修改快环调度顺序（`foc_motor_on_current_sample` 内部执行流）
- 引入 C++ 代码或非 C99 特性
- 更换 CANopen 协议栈选型

### Never Do（永远不要）

- 在 FOC 算法层（`App/FOC/*`）直接 `#include "stm32g4xx_hal.h"`
- 在 ISR 中 `printf()` 或阻塞等待
- 提交包含真实密钥、密码或内部网络地址的代码
- 删除/注释掉失败测试而不是修复它
- 跳过 `BUILD_STATUS.md` 更新就声称模块完成
- 在 `foc_port_t` 回调中直接访问 FOC 模块的内部状态

---

## 8. Architecture Decisions（架构决策）

### 8.1 解耦策略

```
                    ┌─────────────────────┐
                    │   foc_motor_config_t │  ← 唯一产品参数入口
                    └──────────┬──────────┘
                               │
    ┌──────────────────────────┼──────────────────────────┐
    │                  App/FOC (算法层)                    │
    │  ┌─────────┐ ┌─────────┐ ┌─────────┐ ┌──────────┐ │
    │  │ Control │ │Observer │ │Startup  │ │ Safety   │ │
    │  └────┬────┘ └────┬────┘ └────┬────┘ └────┬─────┘ │
    │       └───────────┴──────────┴───────────┘         │
    │                        │                            │
    │                   foc_port_t                        │
    └────────────────────────┼────────────────────────────┘
                              │
    ┌─────────────────────────┼────────────────────────────┐
    │              App/Platform/<MCU> (适配层)               │
    │  ┌──────┐ ┌──────┐ ┌──────┐ ┌──────┐ ┌─────────┐  │
    │  │ ADC  │ │ PWM  │ │Hall  │ │Enc   │ │ Flash   │  │
    │  └──────┘ └──────┘ └──────┘ └──────┘ └─────────┘  │
    └─────────────────────────────────────────────────────┘
```

**迁移清单**（换 MCU 时只需改这些）：
1. `App/Platform/<NewMCU>/` —— 新建整个目录
2. `Core/Src/main.c` —— HAL 初始化
3. `foc_motor_config_t` —— 产品参数
4. `Build/GCC/Makefile` —— 编译选项

### 8.2 SMO 观测器设计决策

- **滑模函数**: `sign(x)` 而非 `saturation(x)`，通过低通滤波器提取反电动势
- **PLL 锁相环**: 二阶 PLL 从反电动势提取角度和速度
- **参数自适应**: 在线电阻/电感更新作为扩展（Phase 5+）
- **低速切换**: 速度 < 5% 额定转速时冻结输出，标记 `valid=false`

### 8.3 HFI 观测器设计决策

- **注入方式**: 旋转高频电压注入（d 轴正弦波）
- **注入频率**: 0.5-2 kHz（可配置，需避开电流环带宽）
- **解调方式**: 同步检波 + BPF
- **极性判断**: 二次注入脉冲法（NS 极性辨识）
- **平滑切换**: HFI 到 SMO 的混合权重切换

### 8.4 Flash 参数管理设计决策

- **双区切换**: Page0 + Page1，写满后擦除旧区
- **每区结构**: `[Header(CRC/version/timestamp)] + [foc_motor_config_t] + [出厂备份]`
- **CRC**: CRC32（硬件 CRC 单元加速，软件回退实现可验证）
- **出厂恢复**: 首次烧录时写入，永不覆盖
- **兼容性**: 通过版本号和 size 字段支持跨版本升级

### 8.5 CANopen 设计决策

- **协议栈**: 自研精简栈（CANopenNode 作为参考），理由：
  - 减少依赖，便于移植
  - 只实现 CiA402 需要的子集
  - 代码量可控（< 5000 行）
- **对象字典**: 编译期静态生成，运行时通过函数表访问
- **EDS 文件**: Python 脚本从 `foc_motor_config_t` 自动生成

---

## 9. Implementation Phases（实施阶段）

### Phase 1: PC 测试框架 + 代码重构（基础建设）

**目标**: 建立可重复、可扩展的测试基线

- [ ] 集成 Unity 测试框架（`Tests/unity/`）
- [ ] 拆分现有 `test_foc.c` 为模块化测试文件
- [ ] 构建 SIL 基础设施：PMSM 电机模型 + 逆变器模型
- [ ] SIL 电流环闭环仿真
- [ ] 重构现有模块使测试覆盖率达标
- [ ] 添加 CI 脚本（PowerShell → 未来 GitHub Actions）
- [ ] GCC 编译兼容性修复 + `Build/GCC/Makefile`

**验证**: `run_tests.ps1` 输出 >500 PASS，SIL 与 MATLAB 误差 < 1%

### Phase 2: 编码器驱动

**目标**: 建立可信的有感闭环真值基准

- [ ] ABZ 增量编码器驱动（TIM 编码器模式）
- [ ] SPI 绝对值编码器驱动（BISS/T-format 可选）
- [ ] 编码器零偏校准
- [ ] 编码器速度估算（M/T 法混合）
- [ ] 编码器故障检测和超时处理
- [ ] 编码器角度 vs Hall 角度一致性检查

**验证**: 编码器角度与 Hall 扇区一致，速度估算与真值对比

### Phase 3: Flash 参数管理系统

**目标**: 实现掉电不丢失的参数存储

- [ ] Flash 驱动抽象（`foc_nvm_port_t`）
- [ ] 双区 Flash 管理逻辑
- [ ] CRC32 校验（硬件 CRC + 软件回退）
- [ ] 参数版本号管理和迁移
- [ ] 出厂默认参数保存和恢复
- [ ] Python 参数生成工具

**验证**: 掉电 100 次后参数无损坏，版本升级后参数正确迁移

### Phase 4: SMO 观测器

**目标**: 中高速段无感运行，编码器真值验证

- [ ] SMO 电流观测器
- [ ] 滑模控制律 + 低通滤波
- [ ] PLL 锁相环角度/速度提取
- [ ] 稳定性检测和失锁保护
- [ ] 参数自整定（Rs/Ls 在线估算）
- [ ] PC 端 SIL 验证对比

**验证**: 编码器对比角度误差 < 5°，速度误差 < 2%

### Phase 5: HFI 观测器

**目标**: 零速/低速段无感运行

- [ ] 高频电压注入信号生成
- [ ] BPF 带通滤波器
- [ ] 同步解调
- [ ] 极性辨识（NS 判断）
- [ ] 角度/速度 PLL 提取
- [ ] HFI → SMO 平滑切换
- [ ] SIL 验证（带饱和效应的电机模型）

**验证**: 零速带载启动成功率 > 95%，角度误差 < 10°

### Phase 6: CANopen/CiA402

**目标**: 标准工业通信协议

- [ ] CANopen 从站状态机（NMT）
- [ ] 对象字典基础设施
- [ ] PDO 映射（TPDO1/2/3, RPDO1/2）
- [ ] SDO 服务（加速传输）
- [ ] CiA402 驱动子协议状态机
- [ ] 心跳和节点守护
- [ ] EDS 文件生成工具
- [ ] 紧急报文（EMCY）

**验证**: 通过 CiA 一致性测试基本项，与上位机能 PDO 通信

### Phase 7: 工具链与收尾

**目标**: 完善的开发和调试工具

- [ ] GCC Makefile 和链接脚本（替代 Keil）
- [ ] 统一 UART CLI 调试接口
- [ ] 实时遥测流（低频 UART/CAN 输出）
- [ ] 自动化性能回归测试
- [ ] 文档补全
- [ ] `BUILD_STATUS.md` 更新为全部 "已实现"

**验证**: `make -C Build/GCC test` 全通过，文档覆盖所有模块

---

## 10. Risks and Mitigations（风险与缓解）

| 风险 | 影响 | 缓解策略 |
|---|---|---|
| HFI 解调对 PWM 噪声敏感 | 零速角度不稳定 | 采样窗口避开开关边沿，数字滤波器级联 |
| SMO 低速失稳 | 无法零速启动 | HFI+SMO 平滑切换，低速冻结滑模输出 |
| Flash 写入期间掉电 | 参数块损坏 | 双区 + 事务写入（标记→写入→确认） |
| CANopen 自研栈工作量低估 | 延期 | Phase 6 开始前先评估 CANopenNode 移植可行性 |
| 双工具链兼容（Keil+GCC） | 编译差异导致 bug | CI 同时编译两个目标，GCC 启用 `-Wconversion` |
| Unity 框架与现有代码风格冲突 | 测试难以维护 | 团队统一代码风格，clang-format 自动格式化 |

---

## 11. Open Questions（待确认问题）

- [ ] **Q1**: HFI 注入频率范围偏好？（0.5/1/2 kHz），影响电流采样带宽设计
- [ ] **Q2**: SPI 绝对值编码器协议偏好？（BISS-C / T-format / SSI / Nikon A-format）
- [ ] **Q3**: CANopen 协议栈——如果 CANopenNode 移植成本低于自研，是否接受引入第三方代码？
- [ ] **Q4**: CLI 调试接口载体？（UART / USB CDC / CAN SDO），机器人场景可能用 CAN 更合适
- [ ] **Q5**: 参数存储介质确认？（STM32G4 内部 Flash / 外部 EEPROM），影响磨损均衡策略

---

## 12. Deliverables Checklist（交付物清单）

- [ ] 本 spec 文档
- [ ] Phase 1-7 各阶段的详细 spec（`SPEC_SMO.md`, `SPEC_HFI.md`, `SPEC_CANOPEN.md` 等）
- [ ] 所有 `Tests/host/test_*.c` 文件
- [ ] `Tests/sil/` SIL 仿真代码
- [ ] `Build/GCC/Makefile`
- [ ] `Tools/` 目录下的所有工具脚本
- [ ] 更新后的 `BUILD_STATUS.md`（全部为已实现）
- [ ] 更新后的 `FLOW.md`（包含 SMO/HFI/CANopen 数据流）
- [ ] 更新后的 `README.md` 和 `docs/FOC_PROJECT_GUIDE.md`

---

> **下一步**: 请审核此规格说明。确认后，我们将进入 **Phase 2: Plan** —— 为每个实施阶段生成详细的技术计划和可执行任务列表。
