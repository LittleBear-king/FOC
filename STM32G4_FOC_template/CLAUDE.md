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

## Active architecture

There is one active motor-control implementation. The removed `App/FOC` framework is not part of the repository or build.

- Product entry: `Odriver/Port/Application/product_main.cpp`
- Product model: `Odriver/Port/Application/odrive_application.hpp`
- Board object graph and fast loop: `Odriver/Port/Board/board.cpp`
- ADC/PWM/brake and control interrupt support: `Odriver/Port/Board/board.cpp`
- Platform-independent control code: `Odriver/MotorControl`
- Platform contracts: `Odriver/Port/Interfaces`
- STM32G4 contract implementations: `Odriver/Port/STM32G4`
- CANopen integration: `Odriver/Port/CANopen`
- Product configuration: `Odriver/Port/Configuration`
- Flash NVM backend: `Odriver/Port/Storage/nvm_g4_flash.c`
- CANopen object dictionary: `Tools/CANopenOD/generated/OD.h/.c`

## Dependency rule

`Odriver/MotorControl` must not include STM32, HAL, FreeRTOS, CANopen or board headers. It may use only the small platform contracts in `Odriver/Port/Interfaces` and control configuration in `Odriver/Port/Configuration`.

Before finishing a structural change, run:

```powershell
rg -n "board.h|cmsis_os|stm32|HAL_|osThread|osDelay|Stm32Gpio|TIM_HandleTypeDef|canopen|fdcan|ODRIVE_G4_" Odriver/MotorControl
```

The command must return no matches.

## Change rules

- Keep MotorControl algorithms independent of MCU and RTOS types.
- Put platform-facing declarations under a clearly named `Port/Interfaces/<Responsibility>` folder.
- Put STM32G4 implementations under the matching `Port/STM32G4/<Responsibility>` folder.
- Avoid generic names such as `runtime`, `low_level`, or `platform_services`.
- Do not add wrapper-on-wrapper call chains; MotorControl should call the platform implementation through one contract layer.
- Keep CANopen and NVM product concerns out of MotorControl.
- Add new build sources explicitly to `CMakeLists.txt`.
- Preserve CANopen, FOC/MIT, KTH7824, encoder, NVM and safety behavior.
- Measure Flash and RAM after every meaningful batch.

## Hardware constraints

- Single active axis (`AXIS_COUNT = 1`).
- TIM1 center-aligned PWM and injected ADC sampling are coupled; keep timing values aligned with CubeMX and `Port/Configuration`.
- COMP/TIM1 Break is the hardware overcurrent shutdown path.
- FreeRTOS tick is 1 kHz. High-priority motor-control ISRs must not call RTOS APIs.
- NVM uses two Flash slots and atomic commit markers; preserve the linker-reserved Flash region.

For the full porting structure and new-platform checklist, see `docs/ODrive_G4_Porting/Portable_MotorControl_and_Porting_Architecture_CN.md`.
