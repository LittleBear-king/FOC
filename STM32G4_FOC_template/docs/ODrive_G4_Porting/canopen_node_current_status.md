# CANopenNode Current Porting Status

Date: 2026-07-02

This document records the current CANopenNode implementation status in this STM32G4 ODrive port.

## What Is Implemented

The project now has a first-stage CANopenNode integration:

- FDCAN HAL module is enabled.
- FDCAN1 init files are added:
  - `Core/Inc/fdcan.h`
  - `Core/Src/fdcan.c`
- FDCAN HAL source is included in CMake.
- CANopenNode target driver is added:
  - `Odriver/Port/CANopen/CO_driver_target.h`
  - `Odriver/Port/CANopen/canopen_node_g4_driver.c`
- CANopenNode runtime thread is added:
  - `Odriver/Port/CANopen/canopen_node_g4.cpp`
  - `Odriver/Port/CANopen/canopen_node_g4.hpp`
- A minimal object dictionary is added:
  - `Odriver/Port/OD.h`
  - `Odriver/Port/canopen_od.c`
- The CANopenNode thread is started after the ODrive boot sequence reaches `fully_booted`.
- A first ODrive application bridge is enabled:
  - `0x6040` controlword can request idle/closed-loop and fault reset.
  - `0x6060` selects position, velocity or torque mode.
  - `0x607A`, `0x60FF`, `0x6071` write ODrive target position, velocity and torque.
  - `0x6041`, `0x6061`, `0x6064`, `0x606C` are updated from axis 0 runtime state.

The project builds successfully with:

```powershell
cmake --build Build\Debug
```

Current memory usage:

```text
RAM:   22760 B / 32 KB
FLASH: 93368 B / 112 KB
```

## Enabled Macros

```c
#define ODRIVE_G4_ENABLE_CANOPEN_NODE           1
#define ODRIVE_G4_CANOPEN_NODE_ID               1U
#define ODRIVE_G4_CANOPEN_BAUDRATE              1000000UL
#define ODRIVE_G4_CANOPEN_HEARTBEAT_MS          1000U
#define ODRIVE_G4_CANOPEN_USE_EXTENDED_ID       1
#define ODRIVE_G4_CANOPEN_ENABLE_ODRIVE_BRIDGE  ODRIVE_G4_CANOPEN_ENABLE_CIA402
```

FDCAN GPIO alternate function setup is enabled for the current board pinout:

```c
#define ODRIVE_G4_FDCAN_CONFIGURE_GPIO_AF       1
#define ODRIVE_G4_FDCAN_GPIO_PORT               GPIOA
#define ODRIVE_G4_FDCAN_RX_PIN                  GPIO_PIN_11
#define ODRIVE_G4_FDCAN_TX_PIN                  GPIO_PIN_12
#define ODRIVE_G4_DISABLE_USB_FOR_FDCAN_PA11_PA12 ODRIVE_G4_FDCAN_CONFIGURE_GPIO_AF
```

Note: `PA11/PA12` conflict with USB FS. When this FDCAN pinout is enabled, USB init is skipped by the ODrive main flow.

## Current 29-Bit ID Mapping

CANopenNode internally still uses standard CANopen 11-bit COB-ID semantics. The STM32G4 driver maps them to extended IDs at the FDCAN boundary:

```text
NMT       0x000      <-> 0x18FF0000
SYNC      0x080      <-> 0x18FF0080
EMCY      0x080+n    <-> 0x18FF0800 | node_id
TPDO1     0x180+n    <-> 0x18FF1800 | node_id
RPDO1     0x200+n    <-> 0x18FF2000 | node_id
SDO tx    0x580+n    <-> 0x18FF5800 | node_id
SDO rx    0x600+n    <-> 0x18FF6000 | node_id
Heartbeat 0x700+n    <-> 0x18FF7000 | node_id
```

With `node_id = 1`, heartbeat should be:

```text
Extended ID: 0x18FF7001
DLC: 1
Data[0]: NMT state
Period: 1000 ms
```

## Current Object Dictionary

The minimal OD currently contains:

```text
0x1000 Device Type
0x1001 Error Register
0x1003 Pre-defined Error Field
0x1014 EMCY COB-ID
0x1017 Producer Heartbeat Time
0x1018 Identity Object
0x1200 SDO Server Parameter
0x6040 Controlword
0x6041 Statusword
0x6060 Modes of Operation
0x6061 Modes of Operation Display
0x6064 Position Actual Value
0x606C Velocity Actual Value
0x6071 Target Torque
0x607A Target Position
0x60FF Target Velocity
```

## ODrive Bridge Semantics

The first bridge is intentionally simple and maps only axis 0.

Supported operation modes:

```text
0x6060 = 1   Profile position      -> ODrive position control + POS_FILTER
0x6060 = 3   Profile velocity      -> ODrive velocity control + VEL_RAMP
0x6060 = 4   Profile torque        -> ODrive torque control + TORQUE_RAMP
0x6060 = 8   Cyclic position       -> ODrive position control + PASSTHROUGH
0x6060 = 9   Cyclic velocity       -> ODrive velocity control + PASSTHROUGH
0x6060 = 10  Cyclic torque         -> ODrive torque control + PASSTHROUGH
```

Controlword handling:

```text
0x6040 bit7 rising edge  -> odrv.clear_errors(), request IDLE
0x6040 == 0x000F         -> configure mode, apply target, request CLOSED_LOOP_CONTROL
0x6040 != 0x000F         -> if currently closed-loop, request IDLE
```

Unit scaling is defined in `Odriver/Port/Configuration/odrive_g4_config.h`:

```text
0x607A target position: raw / 10000 = turns
0x60FF target velocity: raw / 10000 = turns/s
0x6071 target torque:   raw / 1000  = Nm
0x6064 position actual: turns   * 10000
0x606C velocity actual: turns/s * 10000
```

## Debug Variables

Watch these in the debugger:

```text
odrv_canopen_status
odrv_canopen_last_error
odrv_canopen_rx_count
odrv_canopen_tx_count
odrv_canopen_nmt_state
odrv_canopen_bridge_count
odrv_canopen_bridge_controlword
odrv_canopen_bridge_statusword
odrv_canopen_bridge_mode
odrv_canopen_bridge_target_position
odrv_canopen_bridge_target_velocity
odrv_canopen_bridge_target_torque
```

Status values:

```text
0          stopped
1          CANopen object allocated
2          CAN module initialized
3          running
0x80000000 initialization error
```

If `odrv_canopen_status == 3` and `odrv_canopen_tx_count` increases, CANopenNode is running and attempting to transmit.

## First Bus Test

1. Confirm CAN transceiver power, STB/EN pin state, CANH/CANL wiring, and 120R termination.
2. Confirm actual MCU FDCAN RX/TX pins.
3. Enable and fill GPIO AF setup in `Core/Src/fdcan.c`.
4. Build:

```powershell
cmake --build Build\Debug
```

5. Flash and run.
6. In debugger, check:

```text
odrv_canopen_status == 3
odrv_canopen_last_error == 0
odrv_canopen_tx_count increasing
```

7. Configure CAN analyzer:

```text
Classic CAN
1 Mbps
Extended ID
DLC <= 8
```

8. Look for heartbeat:

```text
ID: 0x18FF7001
Period: 1000 ms
```

9. Send NMT start:

```text
ID: 0x18FF0000
DLC: 2
Data: 01 01
```

10. Read `0x1000:00` through SDO:

```text
TX ID: 0x18FF6001
DLC: 8
Data: 40 00 10 00 00 00 00 00

RX ID: 0x18FF5801
Expected Data[0]: 0x43
```

## First Motor-Control SDO Test

Do this only after the normal ODrive bring-up is healthy: motor parameters are valid, encoder is ready, and entering closed loop manually works.

1. Clear errors:

```text
ID:   0x18FF6001
DLC:  8
Data: 2B 40 60 00 80 00 00 00
```

2. Select cyclic velocity mode (`0x6060 = 9`):

```text
ID:   0x18FF6001
DLC:  8
Data: 2F 60 60 00 09 00 00 00
```

3. Write a small target velocity. Example: `0.2 turn/s`, raw = `0.2 * 10000 = 2000 = 0x000007D0`:

```text
ID:   0x18FF6001
DLC:  8
Data: 23 FF 60 00 D0 07 00 00
```

4. Enable operation:

```text
ID:   0x18FF6001
DLC:  8
Data: 2B 40 60 00 0F 00 00 00
```

5. Read statusword:

```text
ID:   0x18FF6001
DLC:  8
Data: 40 41 60 00 00 00 00 00
```

Expected after entering closed loop:

```text
0x6041 bit2 = 1
axes[0].current_state_ == AXIS_STATE_CLOSED_LOOP_CONTROL
```

6. Disable operation / idle:

```text
ID:   0x18FF6001
DLC:  8
Data: 2B 40 60 00 00 00 00 00
```

## Next Step

Next implementation phase:

1. Add RPDO/TPDO so control can run without SDO overhead.
2. Add a stricter CiA402 state machine if the external master requires standard state transitions.
3. Add EMCY mapping from ODrive axis/motor/encoder/controller errors.
4. Generate an EDS/DCF that matches the extended-ID mapping and the custom unit scaling above.
