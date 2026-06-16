# ADR-001: 选择 Unity 作为 C 单元测试框架

## 状态
Accepted

## 日期
2026-06-13

## 背景
STM32G4 FOC 固件需要一个 PC 端可重复运行的测试框架。测试必须：
- 纯 C 语言（与项目 C99 标准一致）
- 无外部依赖或最小依赖
- 支持在 Windows PowerShell 中一键运行
- 测试结果可被 CI 解析
- 可扩展——未来需要为 ~15 个模块编写测试

## 决策
使用 **Unity** (ThrowTheSwitch) 作为单元测试框架。

## 考虑的替代方案

### Google Test + C 包装器
- 优点：功能丰富、文档完善、xUnit 风格
- 缺点：需要 C++ 编译器；嵌入式 C 项目引入 C++ 增加构建复杂度
- 拒绝：C++ 依赖对嵌入式项目是过度负担

### 自定义 CHECK 宏（已有的 test_foc.c 方式）
- 优点：零依赖、已经可以运行
- 缺点：无 test runner、无 setUp/tearDown、无自动发现、不可扩展
- 拒绝：147 条断言分布在单个文件中不可维护；拆分为 10+ 文件后手动管理不可行

### pytest + ctypes DLL
- 优点：Python 生态丰富、参数化测试简单
- 缺点：需要将 C 代码编译为 DLL；调试时需要跨语言追踪
- 拒绝：增加构建步骤；团队主要使用 C 语言

### Ceedling (Unity + CMock + CException)
- 优点：全功能测试框架，自动 mock 生成
- 缺点：Ruby 依赖、复杂的构建系统
- 拒绝：过重；项目当前只需要单元测试，不需要 mock 框架

## 后果
- Unity 仅需 2 个文件（unity.c + unity.h）即可集成，符合零依赖目标
- 测试运行器 `test_main.c` 手动注册测试套件——简单可控
- 未来如需 mock（例如 mock foc_port_t），可添加 CMock 而不影响现有测试
- 测试通过 `.\Tests\host\run_tests.ps1` 一键运行，CI 友好
