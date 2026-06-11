# REASONIX.md — FOC BLDC Motor Control Study Workspace

## Stack

- **Language (ODrive):** C++17 + FreeRTOS, ARM GCC (arm-none-eabi-gcc 9+), Tup build system
- **Language (VESC/bldc):** C + ChibiOS real-time OS (v3.0.5 / v21.11.3)
- **Language (tools):** Python 3 (odrivetool, code generators, analysis scripts)
- **Target MCU (ODrive):** STM32F405 (Cortex-M4), linked by `STM32F405RGTx_FLASH.ld`
- **Target MCU (VESC):** STM32G431 (Cortex-M4), linked by `STM32G431xB.ld`
- **Documentation:** Chinese-language Markdown, Sphinx (ODrive docs/)

## Layout

| Path | Contents |
|---|---|
| `foc-industrial-series/` | 29 Chinese docs: A-规划 (planning), B-精读 (deep-read), C-对比 (comparison), D-搭建 (build) |
| `FOC学习文档/` | Chinese FOC theory (10 docs) + practice (9 docs) |
| `ODrive-master/` | Full ODrive firmware reference (C++, Python tools, GUI, docs) |
| `ODrive-master/Firmware/` | STM32 firmware w/ MotorControl/, communication/, Drivers/ |
| `ODrive-master/Firmware/MotorControl/` | Core: axis, controller, encoder, foc, motor, sensorless_estimator |
| `ODrive-master/Firmware/Tests/` | do{cpp}test-based C++ unit tests |
| `ODrive-master/tools/` | Python odrivetool, fibre-tools, CAN DBC generator |
| `vesc_gpstm-main/` | VESC firmware on STM32G4 (C, ChibiOS 21.11.3) |
| `MESC_Firmware-master/` | MESC firmware reference |
| `bldc-master/` | BLDC controller firmware (C, ChibiOS 3.0.5) |
| `flatmcu-master/` | KiCad PCB design (`flatmcu.kicad_pro`) |

## Commands (ODrive firmware)

```bash
cd ODrive-master/Firmware
make              # Full build (tup + autogen + enums + CAN DBC)
make flash        # Flash via STLink v2 (OpenOCD)
make gdb          # GDB via STLink v2
make dfu          # Flash via USB DFU
make clean        # Remove build artifacts
```

## Conventions

- **ODrive C++:** Google clang-format style, 4-space indent, no column limit. `std::isnan` banned (use `is_nan()` due to `-ffast-math`).
- **Test framework:** doctest (`DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN`). Tests in `Firmware/Tests/*.cpp`.
- **Interface-driven codegen:** `Firmware/odrive-interface.yaml` → auto-generates C++ headers, Python enums, Arduino enums, CAN DBC.
- **Board config via file:** `Firmware/tup.config` with `CONFIG_BOARD_VERSION=v3.6-56V` etc.
- **VESC/bldc:** Flat C files with `conf_general.c/.h` board config pattern; no auto-tests.

## Watch out for

- **No root-level build system.** This is a study workspace with multiple independent codebases — ODrive, VESC, MESC, bldc are NOT orchestrated by any root Makefile or package.json.
- **ODrive `make` requires Tup installed** (`tup --quiet -no-environ-check`). Not a standard Makefile build.
- **ODrive codegen dependency:** Editing `odrive-interface.yaml` requires re-running `make` to regenerate `autogen/` headers + Python enums + CAN DBC.
- **flatmcu is a KiCad hardware project** — not firmware. Opening `.kicad_pro` in a code editor will corrupt it.
- **Migration context:** `ODrive-master/CLAUDE.md` exists — contains the ODrive architecture reference. Consult it when editing ODrive code.
