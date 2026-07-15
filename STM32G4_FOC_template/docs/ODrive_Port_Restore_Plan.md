# ODrive Port Restore Plan

This document records the parts that were stubbed, trimmed, or left incomplete
while bringing the STM32G4 project closer to the ODrive firmware structure.
The current priority was to make the ODrive motor-control object graph build
and fit on STM32G431 flash/RAM. Use this file as the recovery checklist.

## Current Baseline

Build command:

```powershell
cmake --build Build/Debug
```

Current build result:

```text
RAM:   32016 B / 32 KB   97.71%
FLASH: 99268 B / 128 KB  75.74%
```

Important consequence: RAM headroom is only about 752 bytes. Any restored
feature that adds static buffers, RTOS stacks, queues, or large config objects
must be measured immediately.

## Architecture Now

The project now uses ODrive-style global objects in `Odriver/Port/Board/board.cpp`:

- `motors[AXIS_COUNT]`
- `axes`
- `encoders[AXIS_COUNT]`
- `controllers[AXIS_COUNT]`
- `sensorless_estimators[AXIS_COUNT]`
- `fet_thermistors[AXIS_COUNT]`
- `motor_thermistors[AXIS_COUNT]`
- `gpios[GPIO_COUNT]`
- `alternate_functions[GPIO_COUNT]`
- `uart_a`, `uart_b`, `uart_c`
- `spi3_arbiter` and `ext_spi_arbiter`
- `pwm0_input`

The board fast loop is in `Odriver/Port/Board/board.cpp`:

- `odrive_tim1_update_irqhandler()`
- `ControlLoop_IRQHandler()`
- `fetch_and_reset_adcs()`
- `start_timers()`
- `board_init()`
- `system_init()`

CubeMX `Core/Src/main.c` no longer owns the main entry point or ADC injected
control callback.

## Disabled Or Stubbed Features

### 1. UART/Fibre/ASCII Communication

Files involved:

- `Odriver/communication/communication.cpp`
- `Odriver/communication/interface_uart.cpp`
- `Odriver/communication/ascii_protocol.cpp`
- `Odriver/fibre-cpp/legacy_protocol.cpp`
- `Odriver/autogen/endpoints.hpp`
- `Odriver/autogen/type_info.hpp`
- `Odriver/autogen/function_stubs.hpp`

Current state:

- `init_communication()` is empty.
- `start_uart_server()` is empty.
- `uart_poll()` is empty.
- `uart_thread` is never created.
- `uart0_stdout_sink` is a `NullUartSink`.
- `_write()` sends bytes directly through blocking USART3 TX.
- `ascii_protocol.cpp` is not listed in `CMakeLists.txt`.
- `legacy_protocol.cpp` is present in the repo but not listed in `CMakeLists.txt`.
- Autogen endpoint handling is not compiled into `communication.cpp`.

Why it was disabled:

- Full ODrive UART + ASCII + Fibre + endpoint introspection caused flash to grow
  to about 228 KB and RAM to about 49 KB, which does not fit STM32G431.

Restore path:

1. Decide the first communication target.
   - Minimal ASCII only is the recommended first step.
   - Full Fibre endpoint introspection should be restored only after RAM/flash
     budget is solved.
2. Replace `interface_uart.cpp` stub with the previous UART server
   implementation.
3. Add DMA for USART3 RX/TX in CubeMX if using the ODrive UART DMA path.
4. Add `Odriver/communication/ascii_protocol.cpp` back to `CMakeLists.txt`.
5. Keep Fibre disabled at first; make ASCII commands work without
   `autogen/endpoints.hpp`.
6. Rebuild and compare memory.
7. Only after ASCII works, reintroduce:
   - `Odriver/fibre-cpp/legacy_protocol.cpp`
   - `Odriver/autogen/endpoints.hpp` inclusion in `communication.cpp`
   - endpoint helper functions from autogen

Acceptance checks:

- `cmake --build Build/Debug` passes.
- RAM remains below 32 KB with at least 1 KB practical headroom.
- USART3 can receive a simple command and produce a response.
- Control loop still runs while UART traffic is present.

### 2. USB Communication

Files involved:

- `Odriver/communication/interface_usb.cpp`
- `USB_Device/App/usb_device.c`
- `USB_Device/App/usbd_cdc_if.c`

Current state:

- `start_usb_server()` is empty.
- `usb_rx_process_packet()` only increments RX stats.
- `usb_cdc_stdout_sink` can attempt `CDC_Transmit_FS()`, but no real Fibre or
  ASCII USB protocol is running.
- `usb_thread` is never created.

Restore path:

1. Decide whether USB is only stdout/debug or a command channel.
2. For stdout only, keep the current sink but add a bounded queue or busy retry
   policy.
3. For command channel, restore a USB server thread and connect it either to:
   - minimal ASCII parser, or
   - Fibre legacy protocol.
4. Verify endpoint buffer sizes against RAM budget.

Acceptance checks:

- USB CDC enumerates.
- RX callback reaches `usb_rx_process_packet()`.
- TX does not block or corrupt control loop timing.

### 3. Fibre Endpoint Helpers

Files involved:

- `Odriver/communication/communication.cpp`
- `Odriver/autogen/endpoints.hpp`
- `Odriver/MotorControl/pwm_input.cpp`
- `Odriver/Port/Board/motor_control_peripherals_stm32g4.cpp`

Current state:

`communication.cpp` contains stub implementations:

```cpp
bool fibre::is_endpoint_ref_valid(endpoint_ref_t endpoint_ref) { return false; }
bool fibre::set_endpoint_from_float(endpoint_ref_t endpoint_ref, float value) { return false; }
```

Impact:

- PWM input mapping is disabled.
- Analog input mapping is disabled.
- Any config using endpoint references has no effect.

Restore path:

1. If full autogen endpoints are restored, remove these stubs and use
   `autogen/endpoints.hpp`.
2. If full endpoints remain too large, implement a small manual endpoint table
   for only the required values, for example:
   - `axis0.controller.input_pos`
   - `axis0.controller.input_vel`
   - `axis0.controller.input_torque`
   - selected debug variables
3. Keep the manual table static and small.

Acceptance checks:

- PWM or analog mapping can update a real controller input.
- Invalid endpoint references are rejected cleanly.

### 4. CAN

Files involved:

- `Odriver/Port/can_stub.cpp`
- `Odriver/communication/can/odrive_can.hpp`
- `Odriver/communication/can/can_simple.cpp`
- `Odriver/Port/Board/board.h`
- `Odriver/Port/Board/board.cpp`
- `Core/Inc/stm32g4xx_hal_conf.h`

Current state:

- `HAL_FDCAN_MODULE_ENABLED` is disabled.
- `can_stub.cpp` returns failure for real operations.
- `ODriveCAN::start_server()`, `reinit()`, `send_message()`,
  `subscribe()`, and `unsubscribe()` are not implemented.
- `BoardConfig_t::enable_can_a` defaults to `true` in ODrive code, but current
  `communication.cpp` does not start CAN.

Restore path:

1. Confirm actual FDCAN pins and transceiver hardware.
2. Enable FDCAN in CubeMX/HAL.
3. Add real FDCAN handle include and initialization.
4. Replace `can_stub.cpp` with a G4/FDCAN implementation.
5. Port ODrive CAN simple protocol carefully; F4 bxCAN code cannot be copied
   directly to G4 FDCAN registers.
6. Set default `enable_can_a` according to actual hardware readiness.

Acceptance checks:

- FDCAN initializes without bus-off.
- Heartbeat frames transmit.
- RX callback routes messages to subscriptions.
- Control loop timing is unaffected by CAN traffic.

### 5. I2C

Files involved:

- `Odriver/Port/i2c_stub.cpp`
- `Odriver/communication/interface_i2c.h`
- CubeMX I2C files if generated later

Current state:

- `i2c_stats_` exists.
- `start_i2c_server()` is empty.
- HAL I2C is not enabled in current HAL config.

Restore path:

1. Confirm whether I2C is needed on this board.
2. Enable I2C in CubeMX only if real pins are available.
3. Port or simplify ODrive I2C server.
4. Avoid restoring I2C before UART/debug path is stable.

Acceptance checks:

- I2C address is correct.
- Bus error and NACK are counted.
- Server does not allocate large buffers.

### 6. NVM / Configuration Persistence

Files involved:

- `Odriver/Port/Storage/nvm_g4_flash.c`
- `Odriver/MotorControl/nvm_config.hpp`
- `Odriver/Port/Application/product_main.cpp`

Current state:

- `Odriver/Port/Storage/nvm_g4_flash.c` now contains a STM32G4-specific flash backend for
  the ODrive `NVM_*` API.
- The last 16KB of internal flash is reserved for configuration storage by
  reducing `STM32G431XX_FLASH.ld` application flash length to 112KB.
- The reserved area is split into two 8KB slots at `0x0801C000` and
  `0x0801E000`.
- Writes are committed by programming the slot magic last, so the old slot
  remains readable if a store is interrupted before commit.
- `ConfigManager` still provides the payload CRC16 validation.

Why it was stubbed:

- ODrive original STM32F4 NVM code uses F4 flash sector assumptions.
- STM32G431 flash page layout is different and must not use the F4 sector code.

Remaining restore path:

1. Test `save_configuration()` on hardware, reset, and confirm the saved config
   reloads.
2. Test invalid CRC behavior by erasing or corrupting the NVM area and confirm
   defaults are applied.
3. Test interrupted store behavior with the two-slot commit scheme.
4. Keep flash usage below 112KB or move/resize the NVM region deliberately.

Acceptance checks:

- Save config, reset, and reload works.
- Invalid CRC falls back to defaults.
- Flash erase/write never occurs while motor is armed.

### 7. Gate Driver / Op Amp Model

Files involved:

- `Odriver/Port/g4_gate_driver.hpp`
- `Odriver/MotorControl/motor.cpp`
- `Odriver/Port/Board/board.cpp`

Current state:

- `G4GateDriver` is a software placeholder.
- `config()` accepts requested gain and reports the same gain.
- `init()` only checks whether `config()` was called.
- `set_enabled()` only updates an internal bool.
- `do_checks()` does nothing.
- Fault detection is partly handled in `board.cpp` through TIM1 break/COMP.

Restore path:

1. Decide what "gate driver" means for this board:
   - discrete gate driver enable pin,
   - timer MOE only,
   - comparator/break input,
   - external fault pin,
   - OPAMP gain assumptions.
2. Add real enable/disable behavior if hardware has an enable pin.
3. Map comparator/TIM break faults into `Motor::ERROR_DRV_FAULT` or a more
   specific error.
4. Replace `get_max_output_swing()` with a value matching the analog front-end.
5. Verify `requested_current_range`, shunt resistance, and gain match hardware.

Acceptance checks:

- Motor cannot arm while break/fault is active.
- Fault clears only when hardware fault condition is gone.
- Current scaling matches measured phase current.

### 8. Anticogging Map

Files involved:

- `Odriver/MotorControl/controller.hpp`
- `Odriver/MotorControl/controller.cpp`

Current state:

- `Controller::anticogging_map_size` is set to `1`.
- Original ODrive map size is `3600`.
- This saves about 14.4 KB RAM per axis.
- Anticogging calibration and compensation are effectively disabled as a real
  feature.

Restore path:

1. Do not restore to `3600` on STM32G431 unless RAM budget is solved.
2. Options:
   - keep disabled,
   - store map in flash/external memory,
   - reduce to a smaller table such as 90/180/360 points,
   - allocate dynamically only during calibration, if heap allows.
3. If using a smaller table, update index scaling instead of assuming one table
   entry per degree.

Acceptance checks:

- No array bounds issues.
- Calibration completes.
- Compensation lookup wraps correctly.
- RAM still fits with RTOS runtime headroom.

### 9. GPIO / Alternate Functions / Board Pin Map

Files involved:

- `Odriver/Port/Board/board.cpp`
- `Odriver/Port/Board/board.h`

Current state:

- Only known pins are mapped.
- Many `gpios[]` entries are `{nullptr, 0}` placeholders.
- `uart_a` is USART3.
- `uart_b` and `uart_c` are `nullptr`.
- `pwm0_input` uses TIM4 with all GPIO channels set to zero, so PWM input is
  effectively disabled.
- `alternate_functions[]` only covers USART3 and TIM4 encoder/Hall pins.

Restore path:

1. Make a hardware pin table from schematic/CubeMX.
2. Decide software GPIO numbering.
3. Fill `gpios[]` and `alternate_functions[]`.
4. Avoid assigning a pin to two active functions at the same time.
5. If TIM4 is used for Hall/encoder, do not reuse it for PWM input.

Acceptance checks:

- GPIO mode initialization in `main.cpp` does not mark valid pins as
  misconfigured.
- Hall/encoder pins still work after GPIO mode setup.
- UART pins stay in AF mode.

### 10. Encoder / Hall / SPI Absolute Encoder

Files involved:

- `Odriver/Port/Board/board.cpp`
- `Odriver/MotorControl/encoder.cpp`
- `Odriver/Drivers/STM32/stm32_spi_arbiter.cpp`

Current state:

- `encoders[0]` uses TIM4.
- Hall pins are mapped to PB6/PB7/PB8.
- Index GPIO is `Stm32Gpio::none`.
- SPI3 arbiter exists, but absolute encoder CS GPIO is not confirmed.
- SPI3 is initialized, but protocol-specific absolute encoder path is not
  validated.

Restore path:

1. Confirm encoder type:
   - Hall,
   - quadrature incremental,
   - SPI absolute,
   - sin/cos.
2. Set default `encoder.config_.mode` accordingly.
3. For SPI absolute encoder:
   - confirm CS pin,
   - add CS GPIO to `gpios[]`,
   - verify SPI3 MISO is configured if required,
   - check DMA/interrupt completion path.
4. For Hall mode:
   - verify TIM4 Hall mode and sampled GPIO states agree.
   - calibrate hall polarity and phase.

Acceptance checks:

- Encoder setup reaches ready state for selected mode.
- Hall illegal states are reported correctly.
- SPI transaction completion calls `spi3_arbiter.on_complete()`.

### 11. Brake Resistor

Files involved:

- `Odriver/Port/Board/motor_control_peripherals_stm32g4.cpp`
- `Odriver/MotorControl/motor.cpp`
- `Odriver/Port/Board/board.h`

Current state:

- `safety_critical_apply_brake_resistor_timings()` is empty.
- No TIM2/TIM8 brake PWM output is implemented.
- `brake_resistor_armed` is software-only.
- `DEFAULT_BRAKE_RESISTANCE` is retained but hardware output is not active.

Restore path:

1. Confirm whether this board has a brake resistor circuit.
2. If yes, identify timer/channel/pin and polarity.
3. Implement brake PWM timing application.
4. Test overvoltage ramp logic at low bus voltage first.
5. If no brake resistor exists, set defaults so ODrive does not expect one.

Acceptance checks:

- Brake output stays off at boot and during fault.
- Overvoltage logic cannot enable a non-existent output.
- Motor arming logic does not fail because brake resistor is disabled.

### 12. General Purpose ADC / Analog Inputs

Files involved:

- `Odriver/Port/Board/motor_control_peripherals_stm32g4.cpp`
- `Core/Src/adc.c`
- `Odriver/communication/communication.cpp`

Current state:

- `start_general_purpose_adc()` only clears `adc_measurements_`.
- Regular ADC polling for command/vbus is done in `board.cpp`.
- Analog endpoint mapping is disabled by endpoint helper stubs.

Restore path:

1. Decide which ADC channels are command inputs, voltage sense, thermistors, or
   user analog inputs.
2. Implement regular ADC sampling into `adc_measurements_`.
3. Keep vbus measurement path deterministic.
4. Re-enable analog endpoint mapping only after endpoint helper is restored.

Acceptance checks:

- `get_adc_voltage(gpio)` returns real voltage.
- Thermistor update receives meaningful values.
- Regular ADC sampling does not interfere with injected current sampling.

### 13. Full ODrive Autogen Interfaces

Files involved:

- `Odriver/autogen/interfaces.hpp`
- `Odriver/autogen/type_info.hpp`
- `Odriver/autogen/endpoints.hpp`
- `Odriver/autogen/function_stubs.hpp`
- `Odriver/autogen/version.c`

Current state:

- `interfaces.hpp` is used by object definitions.
- `version.c` is compiled.
- `type_info.hpp`, `endpoints.hpp`, and `function_stubs.hpp` are present but
  not part of the active communication path.

Restore path:

1. Keep `interfaces.hpp` as the compile-time interface base.
2. Bring back autogen endpoint handling only when there is a memory plan.
3. Consider generating a reduced endpoint table for `AXIS_COUNT == 1`.
4. Remove unused axis1 endpoints if using ODrive v3 autogen data.

Acceptance checks:

- No reference to non-existent `axis1` at runtime.
- Endpoint CRC matches host tool expectations if using odrivetool.
- Flash and RAM remain within target.

## Current Memory Budget Notes

The current build is close to RAM limit:

```text
RAM used:   32016 B
RAM total:  32768 B
Free:       about 752 B
```

Before restoring any feature, measure:

```powershell
cmake --build Build/Debug
```

Do not judge only by link success. RTOS stacks and interrupt nesting also need
runtime headroom. Practical targets:

- Minimum near-term free RAM: 1.5 KB
- Better free RAM before communication restore: 3 KB or more
- Flash target before Fibre restore: less than 105 KB

Likely RAM reduction candidates:

- Reduce `configTOTAL_HEAP_SIZE` only if task creation still succeeds.
- Lower `stack_size_default_task`, `stack_size_analog_thread`, or axis thread
  stack only after checking high-water marks.
- Keep anticogging disabled or table small.
- Avoid static RX/TX buffers until the communication design is chosen.

## Recommended Recovery Order

1. Verify current motor-control boot on hardware with PWM disabled or current
   limited.
2. Confirm current ADC scaling, vbus scaling, and TIM1 timing.
3. Confirm encoder/Hall mode and calibration path.
4. Implement real fault/gate-driver behavior.
5. Add a minimal UART command path, not full Fibre.
6. Add NVM config persistence.
7. Add CAN or USB, one at a time.
8. Consider reduced autogen endpoints only after the above are stable.
9. Restore advanced features such as anticogging and PWM/analog endpoint mapping
   last.

## Files Intentionally Copied But Not Fully Active

These files are in the repo for later recovery but are not all active in the
current build:

- `Odriver/fibre-cpp/legacy_protocol.cpp`
- `Odriver/fibre-cpp/legacy_protocol.hpp`
- `Odriver/fibre-cpp/logging.hpp`
- `Odriver/fibre-cpp/print_utils.hpp`
- `Odriver/autogen/endpoints.hpp`
- `Odriver/autogen/type_info.hpp`
- `Odriver/autogen/function_stubs.hpp`

## Hardware Questions To Resolve Before Restoration

- Is the feedback device Hall only, quadrature encoder, or SPI absolute encoder?
- If SPI absolute encoder is used, what is the CS pin and is MISO configured?
- Does this board have a brake resistor output?
- Is there a gate-driver enable pin or only TIM1 MOE/COMP break?
- What are the exact current-sense gain and polarity?
- Which pins should be exposed as ODrive GPIO numbers?
- Is CAN physically populated and which FDCAN pins are used?
- Should USB be a command channel or debug-only?
