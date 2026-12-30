# Cortex-M4F 构建与静态门禁

本次在 Tree 使用 Ubuntu Noble 官方软件仓库的 GCC ARM Embedded 13.2.1 (13.2.rel1-2)、Binutils 2.42、Newlib 4.4.0。未安装系统包、未修改系统配置。不是宣称这是全球最新工具链；冻结可重现的实测编译器版本比无版本约束更重要。

## 本地复现（无需 sudo，无硬件 I/O）

```sh
mkdir -p build-toolchain/packages build-toolchain/root
(
  cd build-toolchain/packages
  apt-get download gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi libnewlib-dev
  for f in *.deb; do dpkg-deb -x "$f" ../root; done
)
export PATH="$PWD/build-toolchain/root/usr/bin:$PATH"
export CFLAGS="-idirafter $PWD/build-toolchain/root/usr/include/newlib"
cmake -S . -B build-g4-check -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-g4.cmake -DCMAKE_BUILD_TYPE=Release
cmake --build build-g4-check --parallel
python3 -B tools/quality/arm_gate.py build-g4-check
arm-none-eabi-objdump -d build-g4-check/libfoc_bus.a
arm-none-eabi-size -t build-g4-check/libfoc*.a
```

初次使用 `-isystem` 时 Newlib 的 `stdatomic.h` 覆盖 GCC 自带原子头，出现 `__val` 成员错误。使用 `-idirafter` 保留原子头的编译器优先顺序；新构建目录避免 CMake 缓存旧 flags。系统正常安装的 ARM 工具链通常不需要手动指定此头文件目录。

## 本次实际静态证据

10 个静态库、10 个对象通过 ARMv7E-M / Thumb-2 / VFPv4-D16 / hard-float 参数 ABI。归档文件合计对象 text 14,834 B（不含链接器裁剪、libm、运行时、芯片端口、栈与 RAM），core 2,992 B，bus 188 B，控制器 2,026 B，观测器 2,743 B。不得将它称为最终 Flash 容量。没有跨库未定义的 atomic、sync、堆分配、常见格式化输出与 RTOS 符号；SPSC 反汇编可见 DMB，未出现锁库调用。ident 的双精度运算含软件 `__aeabi_d*` 符号，禁止放在电流环；三角及谐波函数仍需要 libm，在 MCU 上必测最坏时延。ARM gate 将 x86 宿主归档判为不符合硬浮点目标，单测验证错误 ABI 和禁用符号会被拒绝。

门禁覆盖对象编译属性和显式未定义符号，不是调用图/WCET、协议、IRQ、DMA、链接、硬件或功能安全证明。目标板厂商 CMSIS 包、实际 linker script/启动文件、FPU 上下文、中断堆栈、定时器和驱动器极性保护必须后续独立验收。新增 GitHub Actions 构建项，CI 本身是否完成应看实际运行结果。
