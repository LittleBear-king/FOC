# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is a two-part project for building an industrial-grade FOC (Field Oriented Control) motor controller:

1. **`foc-industrial-series/`** (this directory) — 36+ documentation articles covering FOC theory, open-source firmware analysis, algorithm comparison, and hands-on firmware construction. The articles are in Chinese and span 4 series: A-规划 (Planning), B-精读 (Source Deep-Dive), C-对比 (Comparison), D-搭建 (Hands-On).

2. **`../STM32G4_FOC_template/`** — The actual STM32G4 firmware implementing the FOC controller. This is the code you'll modify. Target MCU: **STM32G431** (also supports G474, AT32M416).

## Key File Map for Firmware (`../STM32G4_FOC_template/`)

### Architecture: Four strict layers with one-way dependency

```
Core/main.c (HAL callbacks, ISR binding)
  → App/Platform/STM32G4/ (hardware → port abstraction)
      → App/FOC/Runtime/ (foc_motor_t orchestration)
          → App/FOC/{Control, CurrentSense, Observer, Startup, Safety, Sensor}/
              → App/Common/ (PI, filter, ramp, math)
```

**The golden rule:** `App/FOC/` never includes HAL headers. All hardware access flows through `foc_port_t` callbacks (defined in `App/FOC/Inc/foc_port.h`). When porting to a new MCU, only `App/Platform/<MCU>` and `Core/` are replaced — algorithm modules are untouched.

### Critical files to understand

| File | Purpose |
|---|---|
| `App/FOC/Inc/foc.h` | Single application entry point (`#include "foc_motor.h"`) |
| `App/FOC/Inc/foc_motor.h` | Top-level motor struct (`foc_motor_t`) and public API |
| `App/FOC/Inc/foc_types.h` | All shared types: enums, coordinate frames (`foc_abc_t`, `foc_dq_t`, `foc_alpha_beta_t`), fault bits, motor params, telemetry |
| `App/FOC/Inc/foc_port.h` | Hardware abstraction — `foc_port_t` with callbacks for PWM, feedback, fault, LED |
| `App/FOC/Config/Inc/foc_config.h` | Static compile-time config: sample period, PI bandwidths, ADC scaling factors, protection thresholds, motor nameplate params |
| `App/FOC/Config/Src/foc_parameters.c` | Runtime default motor params loaded by `foc_motor_init()` |
| `App/FOC/Runtime/Src/foc_motor.c` | Fast-loop orchestration: `foc_motor_on_current_sample()` — called from ADC ISR |
| `App/FOC/FLOW.md` | Detailed data flow and control flow with Mermaid diagrams — **read this first** |
| `Core/Src/main.c` | CubeMX-generated entry: peripheral init, ISR callbacks, FreeRTOS tasks |
| `Core/Src/app_freertos.c` | FreeRTOS: 1ms background task calls `FOC_Background1ms()` |
| `docs/INTERFACE_CONVENTIONS.md` | API design rules: validation boundaries, naming, output patterns, anti-patterns |
| `docs/SPEC_ROBOT_FOC.md` | Robot joint FOC specifications and requirements |

### Control flow summary

- **Fast loop (ISR-driven):** `HAL_ADCEx_InjectedConvCpltCallback` → `foc_motor_on_current_sample()`. Runs at 10 kHz. Steps: ADC sample → current sense (offset, Clarke) → observer → safety check → startup state machine → phase selection → Park + speed PI + current PI + decoupling → inverse Park + modulation → PWM write.

- **Slow loop (FreeRTOS task driven):** `FOC_Background1ms()` runs every 1 ms. Reads regular ADC (bus voltage, pot command), calls `foc_motor_background()`.

- **Startup state machine:** IDLE → WAIT_BUS → ADC_CALIB → ALIGNMENT → OPEN_LOOP → TRANSITION → CLOSED_LOOP. Fault state triggers immediate PWM disable.

## Build, Test, and Flash

### Host tests (PC-based, platform-independent)

From PowerShell:
```powershell
.\Tests\host\run_tests.ps1
```

Compiles FOC algorithm modules with MinGW GCC (C99, `-Wall -Wextra -Werror`), runs Unity-based unit tests. Covers: math transforms, PI anti-windup, modulation, current sensing, startup state machine, safety fault latching, trajectory, observer stubs, hall/encoder, flash params, CANopen. Output goes to `.codex-build/host-tests/`.

Requirements: `C:\Program Files\Webots\msys64\mingw64\bin\gcc.exe` and `C:\Program Files\Git\mingw64\bin` on PATH.

### SIL tests

```powershell
.\Tests\sil\run_sil.ps1
```

### GCC cross-compilation (firmware)

From `Build/GCC/`:
```bash
make            # builds .elf, .hex, .bin
make clean
make flash      # flash via OpenOCD (ST-Link)
make test       # runs host tests + SIL
```

Toolchain: `arm-none-eabi-gcc`. Target: `STM32G431xx`, Cortex-M4 with hard FPU. Linker script: `Build/GCC/STM32G431CBUX.ld`.

### Keil MDK (IDE)

Open `MDK-ARM\STM32G4_GPIO.uvprojx` in Keil MDK.

### CubeMX

Hardware configuration file: `STM32G4_GPIO.ioc`. Regenerate code via CubeMX — changes to `Core/` and HAL config should be reviewed against manual edits.

## Key Design Conventions

### Valid-invalid pattern

All module outputs use a `valid` flag alongside the value:

```c
typedef struct {
    float value;
    bool valid;   // whether output is trustworthy
} foc_<module>_output_t;
```

This lets callers always have a fallback value — the function returns data even on failure. Used by encoder, observer, sensor feedback modules.

### Port/dependency injection pattern

Every platform-dependent operation goes through a callback struct (`foc_port_t`, `foc_nvm_port_t`, `co_port_t`). The first field is always `void *user_data` for platform private context. Each callback's `user_data` semantics and call timing are part of the stable contract — modifying them requires updating all platform layers.

### Validation at boundaries only

- **Platform callbacks** validate hardware return values
- **Module public API** validates NULL pointers and NaN/Inf
- **Internal static functions** trust the caller — no redundant validation

### Naming conventions

- Types: `foc_<module>_<purpose>_t` (struct), `foc_<module>_<attribute>_t` (enum), `foc_<module>_port_t` (callback set)
- Public functions: `foc_<module>_<verb_noun>()` — e.g., `foc_motor_init()`, `foc_observer_run()`
- Internal functions: `static`, no module prefix
- Macros: `FOC_<MODULE>_<NAME>`

### Interface stability levels

| Level | Meaning | Examples |
|---|---|---|
| **Stable** | Must survive MCU migration | `foc_port_t`, `foc_motor.h` public API |
| **Evolving** | Add optional fields only, never remove | `foc_encoder_config_t` |
| **Internal** | No stability promise | `foc_smo_t.pll_integral` |

New fields added to stable structs go at the end with safe zero-value defaults. NVM version (`FOC_NVM_VERSION_CURRENT`) increments on format changes.

### Anti-patterns to avoid

- Never `#include "stm32g4xx_hal.h"` in `App/FOC/` or `App/Common/` — use port callbacks
- Never call `printf()` in ISR context — use low-frequency telemetry queues
- Never return mixed error types — always use `bool` or `output.valid`
- Never reorder struct fields — Flash/NVM serialization depends on field order
- Never access `foc_motor_t` internals from `foc_port_t` callbacks — only use `user_data` for platform state

## Key Parameters & Tuning

Critical servo-loop parameters in `foc_config.h`:

- `FOC_CFG_SAMPLE_PERIOD_S` = 0.0001 (10 kHz current loop)
- `FOC_CFG_MOTOR_CURRENT_LOOP_BANDWIDTH_RAD_S` = 1200
- `FOC_CFG_MOTOR_SPEED_LOOP_BANDWIDTH_RAD_S` = 60
- `FOC_CFG_CURRENT_LSB_TO_AMP` = 0.02197 A/LSB — recalibrate if shunt/opamp/ADC Vref changes
- `FOC_CFG_VBUS_LSB_TO_VOLT` = 0.020947265625 — formula: ADC × 3.3 / 4096 × 26
- `FOC_CFG_MOTOR_PHASE_RESISTANCE_OHM` = 0.20 (star-connected, line-line 0.4Ω)
- `FOC_CFG_MOTOR_LD_H` / `FOC_CFG_MOTOR_LQ_H` = 0.0004 (400 μH)
- `FOC_CFG_MOTOR_PM_FLUX_LINKAGE_WB` ≈ 0.0257 (6.6 V/krpm line-line RMS)
- `FOC_CFG_CONTROL_EXECUTION_BUDGET_RATIO` = 0.80 — flag if fast loop exceeds 80% of sample period
- `FOC_CFG_CONTROL_PERIOD_LIMIT_RATIO` = 1.50 — flag if inter-sample gap exceeds 150% of nominal

Board bring-up procedure: host tests → Keil compile → current-limited lab supply → no-load/small current → scope verify PWM + ADC sampling point → gradually close loops.

Serial commands (UART3):
- `S/s` — request run (enter startup state machine)
- `P/p` — stop (disable PWM, reset controllers)
- `R/r` — clear faults (only works when stopped and fault condition resolved)

## Project-Specific Notes

- CMSIS-DSP is available under `Middlewares/ST/ARM/DSP/` — prefer its optimized float routines in `App/FOC/Math/` when possible.
- The platform layer uses Cortex-M4 DWT cycle counter for fast-loop timing diagnostics — `foc_platform_stm32g4_control_timing_begin/end()`.
- Hall sensor feedback uses TIM4 input capture — Hall ISR only updates the hall state struct, never executes FOC control directly.
- `FOC_CFG_FEEDBACK_SOURCE` defaults to `FOC_FEEDBACK_SOURCE_HALL` for safe bring-up; observer (`FOC_OBSERVER_TYPE_DISABLED`) is off by default.
- Deadtime compensation (`FOC_CFG_DEADTIME_COMP_VOLTAGE_V`) defaults to 0 — enable only after verifying current sampling direction on scope.
- The `.codex-build/` directory contains intermediate build artifacts for host tests, ARMCC review, and SIL simulations — it's in `.gitignore`.
- Documentation is in Chinese; code comments and identifiers are in English.
- Important specification docs: `docs/SPEC_ROBOT_FOC.md` (robot joint requirements), `docs/PLAN_ROBOT_FOC.md` (implementation plan), `docs/TASKS_ROBOT_FOC.md` (task breakdown), `docs/FOC_FAST_LOOP_REFACTOR_PLAN.md` (fast loop refactoring plan — active work item).
