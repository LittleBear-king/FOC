# Repository guidance

## Build

```powershell
cmake --preset Debug
cmake --build Build/Debug --parallel
```

Toolchain: ARM GNU, Cortex-M4F, C11/C++17, exceptions and RTTI disabled.

Current verified Debug image:

- RAM: 21,424 / 32,768 bytes
- Flash: approximately 80.7 KB / 112 KB application region

## AT32M412 port (branch: port/at32m412)

```powershell
cmake --preset Debug-AT32
cmake --build build/Debug-AT32 --parallel
```

- AT32 build artifacts: `build/Debug-AT32/AT32M412_FOC.elf` (RAM ≈ 10.9 KB / 16 KB, Flash ≈ 26.8 KB)
- AT32 platform: `Odriver/Platform/at32m412.cpp/.hpp`, board config `product_config_at32.h`
- Vendored AT32 library: `ThirdParty/AT32/` (see `ThirdParty/AT32/README.md`)
- Porting status and bring-up checklist: `docs/PORTING_AT32M412_CN.md`
- Platform selection: `ODRIVE_PLATFORM=AT32` CMake cache variable (top-level `CMakeLists.txt`)

## Active architecture

There is one active motor-control implementation. The removed `App/FOC` framework is not part of the repository or build.

- Product entry: `Odriver/Platform/application.cpp`
- Platform-independent control code: `Odriver/MotorControl`
- STM32G4 board and control-loop implementation: `Odriver/Platform/stm32g431.cpp/.hpp`
- CANopen integration: `Odriver/Platform/CANopen`
- Product configuration: `Odriver/Platform/product_config.h`
- Flash NVM backend: `Odriver/Platform/Storage/nvm_flash.c`
- CANopen object dictionary: `Tools/CANopenOD/generated/OD.h/.c`

## Dependency rule

`Odriver/MotorControl` should remain independent of board-specific implementation details. Current source uses the platform entry points under `Odriver/Platform` and the STM32 drivers under `Odriver/Drivers`.

Before finishing a structural change, run:

```powershell
rg -n "board.h|cmsis_os|stm32|HAL_|osThread|osDelay|Stm32Gpio|TIM_HandleTypeDef|canopen|fdcan|ODRIVE_G4_" Odriver/MotorControl
```

The command must return no matches.

## Change rules

- Keep MotorControl algorithms independent of MCU and RTOS types.
- Keep platform-facing declarations in the existing `Odriver/Platform` and driver modules.
- Keep STM32-specific implementations out of the portable control algorithms where possible.
- Avoid generic names such as `runtime`, `low_level`, or `platform_services`.
- Do not add wrapper-on-wrapper call chains; MotorControl should call the platform implementation through one contract layer.
- Keep CANopen and NVM product concerns out of MotorControl.
- Add new build sources explicitly to `CMakeLists.txt`.
- Preserve CANopen, FOC/MIT, KTH7824, encoder, NVM and safety behavior.
- Measure Flash and RAM after every meaningful batch.

## Hardware constraints

- Single active axis (`AXIS_COUNT = 1`).
- TIM1 center-aligned PWM and injected ADC sampling are coupled; keep timing values aligned with CubeMX and `Odriver/Platform/product_config.h`.
- COMP/TIM1 Break is the hardware overcurrent shutdown path.
- FreeRTOS tick is 1 kHz. High-priority motor-control ISRs must not call RTOS APIs.
- NVM uses two Flash slots and atomic commit markers; preserve the linker-reserved Flash region.

For the current porting checklist, see `docs/PORTING_GUIDE_CN.md`.
