# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Build & Test Commands

```powershell
# Build firmware (CMake + arm-none-eabi-gcc)
cmake --build Build/Debug

# Run host-side algorithm unit tests (PowerShell, requires mingw64 gcc)
.\Tests\host\run_tests.ps1

# Open in Keil MDK (alternative IDE build)
# MDK-ARM\STM32G4_GPIO.uvprojx

# Serial commands (115200 8N1 on USART3):
#   S/s - start motor    R/r - clear faults    P/p - stop
```

Toolchain: `arm-none-eabi-gcc`, Cortex-M4 with hard FPU (`-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard`). C11/C++17. RTTI enabled (`-frtti`) for ODrive endpoint reflection; exceptions disabled.

**Current resource usage:** RAM 32016/32768 B (97.71%), Flash 99268/128 KB (75.74%). Only ~752 bytes of RAM headroom. Any new static buffers, RTOS stacks, or config objects must be measured immediately.

## Dual Codebase Architecture

This project contains two parallel FOC implementations. The **active runtime path** is the ODrive port.

### Path 1: ODrive port (active runtime) — `Odriver/MotorControl/main.cpp`

C++ object graph modeled after the original ODrive v3 firmware (`ODrive` → `Axis` → `Motor`/`Encoder`/`Controller`/`SensorlessEstimator`), running on FreeRTOS. Entry point: `rtos_main()` in `Odriver/MotorControl/main.cpp`.

- **Motor control**: `Odriver/MotorControl/foc.cpp` — Clarke/Park/SVPWM/PI current control
- **Cascade control**: `Odriver/MotorControl/controller.cpp` — position/velocity/torque PID cascade with multiple input modes
- **Axis state machine**: `Odriver/MotorControl/axis.cpp` — task-chain queue with `std::rotate` auto-advancement (`MOTOR_CAL → ENCODER_OFFSET → CLOSED_LOOP → IDLE`)
- **Configuration**: `Odriver/MotorControl/nvm_config.hpp` — two-pass NVM store (measure CRC first, then write) with CRC16 integrity check. Flash layout: two 8KB slots at end of 128KB flash, ping-pong alternating.
- **Data flow**: `Odriver/MotorControl/component.hpp` — `OutputPort<T>`/`InputPort<T>` with freshness tracking: `reset()` increments age, `operator=` resets age to 0, `present()` returns `nullopt` if stale.
- **Hardware layer**: `Odriver/Port/board.cpp` — all ISRs, ADC sampling, timer init, gate driver stub (`G4GateDriver`), CAN stub, UART stub.
- **Timing**: Two-tier interrupt architecture — TIM1_UP ISR (NVIC priority 5) does only encoder sampling, then software-triggers TIM8_UP (NVIC priority 6) via `NVIC->STIR` for the FOC control loop.
- **Performance measurement**: `Odriver/MotorControl/task_timer.hpp` — `MEASURE_TIME(timer) { ... }` macro wraps code blocks with hardware cycle counting via TIM17 free-running counter.

### Path 2: FOC App layer (legacy / reference) — `Core/Src/main.c`

C-based FOC framework using `foc_port_t` abstraction. Platform-independent algorithms in `App/FOC/` (Clarke/Park/PI/SVPWM/safety/observers), platform adaptation in `App/Platform/STM32G4/`. The old `Core/Src/main.c` FOC loop is `#if 0`'d — not the active path. Useful as a reference for algorithm validation and host-side SIL testing.

### Key files that tie the architecture together

| File | Role |
|------|------|
| `Odriver/Port/board.h` | All hardware constants: clock frequencies, PWM period, RCR, shunt resistance, pin mappings, HW version |
| `Odriver/Port/board.cpp` | ISRs (`odrive_tim1_update_irqhandler`, `ControlLoop_IRQHandler`), ADC sampling (`fetch_and_reset_adcs`), board init |
| `Odriver/MotorControl/main.cpp` | `rtos_main()` entry, `ODrive` init sequence, `control_loop_cb()`, config load/save/apply |
| `Odriver/MotorControl/odrive_main.h` | `ODrive` class, `BoardConfig_t`, all global object declarations |
| `Odriver/MotorControl/axis.hpp` | `Axis` class, state definitions, task chain, `Axis::run_state_machine_loop()` |
| `Odriver/MotorControl/motor.hpp` | `Motor` class, `PhaseControlLaw<3>` strategy pattern for calibration vs runtime control laws |
| `Odriver/Port/nvm_g4_stub.c` | G4 flash NVM: dual 8KB slots, doubleword program, magic-number commit marker |
| `CMakeLists.txt` | Build sources list — must add new `.cpp` files here, not just in CubeMX |
| `STM32G4_GPIO.ioc` | CubeMX project — edit this (not generated `Core/Src/*.c` directly) when changing peripheral config |

## Critical Constraints

- **Single axis only**: `AXIS_COUNT = 1`. Multi-axis code paths exist but are untested on this hardware.
- **Clock mismatch**: `board.h` defines `TIM_1_8_CLOCK_HZ = 160000000` but CubeMX generates 170 MHz (PLLN=85). Timing constants are ~6% off. Keep HSI+PLL config in sync with `board.h` constants when changing either.
- **PWM/control frequencies**: PWM = 10.6 kHz center-aligned (TIM1 ARR=7999, RCR=2). Control loop = 3.3 kHz (update every 3 PWM cycles). RCR=2 means each update triggers after 3 full triangle periods.
- **3-shunt current sensing**: Each phase has a dedicated on-chip OPAMP → ADC injected channel. Unlike ODrive v3's 2-shunt DRV8301 design, this enables full 100% SVPWM modulation without dead-time avoidance.
- **Hardware overcurrent**: COMP1 (Phase C voltage vs DAC3 threshold ≈ 2.42V) → TIM1 Break input. Hardware path <100ns from fault to PWM disable. Software additionally checks all three phases' `Inorm` per cycle.
- **Gate driver is a stub**: `G4GateDriver` (`Odriver/Port/g4_gate_driver.hpp`) does no SPI config, no fault register reads. Overcurrent protection relies entirely on the COMP1+TIM1 Break hardware chain.
- **CAN/USB/UART servers are stubs**: The ODrive Fibre protocol stack was too large for 32KB RAM. Hardware peripherals are initialized by CubeMX but `start_*_server()` functions are empty. USART3 printf works for debug output.
- **FreeRTOS**: Priority 0-6, tick 1kHz, heap 12KB (heap_4). ISRs with priority <5 must not call FreeRTOS APIs. `vApplicationStackOverflowHook` → disarm all motors → infinite loop.
- **NVM writes erase entire slot**: Unlike the F4 version that appends within sectors, `nvm_g4_stub.c` erases the full 8KB inactive slot on every `NVM_start_write()`. Effective endurance: 2 slots × 10k = 20k writes.

## Changing Peripheral Configuration

Always edit `STM32G4_GPIO.ioc` in CubeMX, regenerate, then manually reconcile:
1. Regenerated `Core/Src/tim.c`/`adc.c`/`opamp.c` etc. — scan for CubeMX changes
2. Update `board.h` constants (clock frequencies, `TIM_1_8_PERIOD_CLOCKS`, `TIM_1_8_RCR`, etc.) to match the new CubeMX output
3. `Core/Src/stm32g4xx_it.c` — preserve the `odrive_tim1_update_irqhandler()` call in `TIM1_UP_TIM16_IRQHandler` (CubeMX may overwrite it)
4. Rebuild and verify `odrive_board_adc_debug` counters increment as expected

## Adding New Motor Control Features

1. If the feature needs persistent config → add fields to the relevant `Config_t` struct in the ODrive object hierarchy, add to `config_read_all()`/`config_write_all()`/`config_apply_all()` in `main.cpp` (order must match exactly), and increment `config_version` if struct layout changes
2. If it adds a new module → create the class in `Odriver/MotorControl/`, add the `.cpp` to `CMakeLists.txt`, instantiate it in `odrive_main.h`
3. If it's a new control strategy → implement `PhaseControlLaw<3>` interface, inject via `motor_.arm(control_law)` 
4. Measure RAM impact immediately — the project has only ~752 bytes of remaining SRAM

## Documentation Map

- `docs/HARDWARE_SOFTWARE_CONFIGURATION_GUIDE.md` — complete hardware/software config and ODrive v3 comparison
- `docs/ODrive_G4_Porting/` — hardware inventory, sampling/control timing, startup flow, known risks
- `docs/ODrive_Port_Restore_Plan.md` — checklist of stubbed/removed features and what needs restoration
- `docs/decisions/` — architecture decision records (ADR-001 through ADR-006)
- `App/FOC/README.md`, `App/FOC/FLOW.md`, `App/FOC/BUILD_STATUS.md` — FOC App layer docs
- `docs/PHASE_RESISTANCE_MEASUREMENT.md` — motor parameter identification debugging
