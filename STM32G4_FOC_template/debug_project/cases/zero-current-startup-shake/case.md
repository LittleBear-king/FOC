# Motor shakes during zero-current startup alignment

Date: 2026-07-28

## Symptom

At 12 V bring-up, the motor shakes for a short time after power-up and then `Sguan.status` becomes `4` (`MOTOR_STATUS_IDLE`). Manually writing `Sguan.status = 0` in the debugger makes the shake worse and the state returns to `4`.

## Scope

Current encoder-based mode (`Define_Run_Mode 3`) on the STM32G4 FOC template. This case only covers the startup alignment shake, not final phase order, current direction, or current-loop tuning.

## Current conclusion

`status = 4` is the expected end state of the SguanFOC startup sequence. The visible shake is caused by the startup D-axis alignment voltage: the original example applies `Ud_in = 3.0 V` for `1200 ms`, which is too aggressive for the current 12 V low-resistance bring-up setup.

## Change

The encoder startup alignment path now uses user-tunable parameters from `SguanFOC_3_1_0/UserData_Parameter.h`:

- `USER_START_ALIGN_VOLTAGE_V = 0.5f`
- `USER_START_ALIGN_HOLD_MS = 500U`
- `USER_START_ALIGN_RELEASE_MS = 300U`

## Validation

Firmware build passes with `cmake --build --preset Debug`.

