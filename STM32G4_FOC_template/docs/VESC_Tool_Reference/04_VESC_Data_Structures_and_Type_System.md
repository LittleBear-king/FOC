# VESC Data Structures and Type System

**Document Version:** 1.0  
**Applies to:** VESC FW 5.x / VESC Tool 3.x  
**Last Updated:** 2026-07-15

---

## Table of Contents

- [1. Introduction](#introduction)
- [2. VByteArray Serialization System](#vbytearray-serialization-system)
- [3. Fundamental Types and Enumerations](#fundamental-types-and-enumerations)
- [4. MC_VALUES -- Real-time Motor Values](#mc_values-real-time-motor-values)
- [5. mc_configuration (MCCONF)](#mc_configuration-mcconf)
- [6. app_configuration (APPCONF)](#app_configuration-appconf)
- [7. IMU_VALUES](#imu_values)
- [8. Detection Result Structures](#detection-result-structures)
- [9. Decoded Input Structures](#decoded-input-structures)
- [10. CAN Bus Communication Structures](#can-bus-communication-structures)
- [11. LOG_DATA Structures](#log_data-structures)
- [12. Message Validation and Safety](#message-validation-and-safety)
- [13. Memory Layout Considerations](#memory-layout-considerations)
- [14. C++ Wrapper Implementations](#c++-wrapper-implementations)
- [15. Python Serialization Reference](#python-serialization-reference)
- [16. Complete Serialization Tables](#complete-serialization-tables)

---

## 1. Introduction

The VESC (Vedder Electronic Speed Controller) project defines a comprehensive type system and data structure hierarchy used for real-time motor control, configuration management, telemetry reporting, and tool communication. This document provides a complete reference to all major data structures, their field-level specifications, byte-level serialization formats, and practical implementation guidance.

### 1.1 Scope

This document covers:
- All packet-serialized data structures used in VESC firmware and VESC Tool
- The VByteArray serialization primitive set
- Enumeration types defining control modes, fault codes, and states
- Configuration structs (mc_configuration, app_configuration) with all nested fields
- Detection and calibration result structures
- CAN bus messaging structures
- Memory layout, alignment, and packing considerations
- C++ and Python implementation patterns

### 1.2 Packet Communication Model

VESC uses a packet-based protocol layered over UART, USB, or CAN. Each packet carries:
- A **command byte** (COMM_*) identifying the payload type
- **Payload data** serialized using VByteArray primitives
- An **optional CRC32** for integrity verification

The general flow for reading a value structure is:
1. Host sends COMM_GET_VALUES (or variant)
2. VESC responds with a packet containing the serialized structure
3. Host deserializes using the same VByteArray primitives in the same order

### 1.3 Scaling Convention

All floating-point values in VESC wire protocol use **integer scaling** rather than raw IEEE 754 transmission. Each field is multiplied by a scale factor before being stored as an integer. The scale factor is documented per field as `/1eN` meaning divide stored integer by 10^N to recover the float.

For example, a field with scale `/1e2` storing the integer 12345 represents the float value 123.45.

### 1.4 Endianness

All multi-byte values in VESC protocol use **little-endian** byte order. This matches the ARM Cortex-M architecture used in all VESC hardware variants.

### 1.5 Common Command Codes

| Command | Code | Direction | Description |
| --- | --- | --- | --- |
| COMM_GET_VALUES | 4 | Host -> VESC | Request real-time motor values |
| COMM_GET_VALUES_SELECTIVE | 55 | Host -> VESC | Request selected values only |
| COMM_SET_DUTY | 5 | Host -> VESC | Set duty cycle target |
| COMM_SET_CURRENT | 6 | Host -> VESC | Set current (torque) target |
| COMM_SET_CURRENT_BRAKE | 7 | Host -> VESC | Set braking current |
| COMM_SET_RPM | 8 | Host -> VESC | Set RPM (velocity) target |
| COMM_SET_POS | 9 | Host -> VESC | Set position target |
| COMM_SET_DETECT | 23 | Host -> VESC | Run detection routine |
| COMM_GET_MCCONF | 24 | Host -> VESC | Request motor config |
| COMM_SET_MCCONF | 25 | Host -> VESC | Set motor config |
| COMM_GET_APPCONF | 26 | Host -> VESC | Request app config |
| COMM_SET_APPCONF | 27 | Host -> VESC | Set app config |
| COMM_GET_DECODED_PPM | 32 | VESC -> Host | Decoded PPM data |
| COMM_GET_DECODED_ADC | 33 | VESC -> Host | Decoded ADC data |
| COMM_GET_DECODED_CHUK | 34 | VESC -> Host | Decoded nunchuk data |
| COMM_SET_MCCONF_TAG | 72 | Host -> VESC | Set motor config with tag |
| COMM_GET_MCCONF_TAG | 73 | Host -> VESC | Get motor config with tag |

---

## 2. VByteArray Serialization System

The VByteArray (VESC Byte Array) system is the fundamental serialization layer for all VESC packet data. It provides a set of append and pop functions that serialize and deserialize typed data into a byte buffer with implicit little-endian encoding.

### 2.1 Integer Appenders

| Function | C Signature | Bytes | Range | Notes |
| --- | --- | --- | --- | --- |
| vbAppendInt8 | void vbAppendInt8(VBuffer* vb, int8_t val) | 1 | -128 to 127 | Signed byte |
| vbAppendInt16 | void vbAppendInt16(VBuffer* vb, int16_t val) | 2 | -32768 to 32767 | LE int16 |
| vbAppendInt32 | void vbAppendInt32(VBuffer* vb, int32_t val) | 4 | -2^31 to 2^31-1 | LE int32 |
| vbAppendInt64 | void vbAppendInt64(VBuffer* vb, int64_t val) | 8 | -2^63 to 2^63-1 | LE int64 |

### 2.2 Unsigned Integer Appenders

| Function | C Signature | Bytes | Range | Notes |
| --- | --- | --- | --- | --- |
| vbAppendUint8 | void vbAppendUint8(VBuffer* vb, uint8_t val) | 1 | 0 to 255 | Unsigned byte |
| vbAppendUint16 | void vbAppendUint16(VBuffer* vb, uint16_t val) | 2 | 0 to 65535 | LE uint16 |
| vbAppendUint32 | void vbAppendUint32(VBuffer* vb, uint32_t val) | 4 | 0 to 2^32-1 | LE uint32 |

### 2.3 Floating-Point Appenders (Scaled Integer)

| Function | C Signature | Bytes | Internal | Formula |
| --- | --- | --- | --- | --- |
| vbAppendFloat16 | void vbAppendFloat16(VBuffer* vb, float val, float scale) | 2 | int16_t | stored = (int16_t)(val * scale) |
| vbAppendFloat32 | void vbAppendFloat32(VBuffer* vb, float val, float scale) | 4 | int32_t | stored = (int32_t)(val * scale) |
| vbAppendDouble16 | void vbAppendDouble16(VBuffer* vb, double val, double scale) | 2 | int16_t | stored = (int16_t)(val * scale) |
| vbAppendDouble32 | void vbAppendDouble32(VBuffer* vb, double val, double scale) | 4 | int32_t | stored = (int32_t)(val * scale) |
| vbAppendDouble64 | void vbAppendDouble64(VBuffer* vb, double val, double scale) | 8 | int64_t | stored = (int64_t)(val * scale) |

### 2.4 Integer Poppers (Deserializers)

| Function | C Signature | Bytes Read | Return Type |
| --- | --- | --- | --- |
| vbPopFrontInt8 | int8_t vbPopFrontInt8(VBuffer* vb) | 1 | int8_t |
| vbPopFrontInt16 | int16_t vbPopFrontInt16(VBuffer* vb) | 2 | int16_t |
| vbPopFrontInt32 | int32_t vbPopFrontInt32(VBuffer* vb) | 4 | int32_t |
| vbPopFrontInt64 | int64_t vbPopFrontInt64(VBuffer* vb) | 8 | int64_t |
| vbPopFrontUint8 | uint8_t vbPopFrontUint8(VBuffer* vb) | 1 | uint8_t |
| vbPopFrontUint16 | uint16_t vbPopFrontUint16(VBuffer* vb) | 2 | uint16_t |
| vbPopFrontUint32 | uint32_t vbPopFrontUint32(VBuffer* vb) | 4 | uint32_t |

### 2.5 Floating-Point Poppers

| Function | C Signature | Bytes | Return |
| --- | --- | --- | --- |
| vbPopFrontFloat16 | float vbPopFrontFloat16(VBuffer* vb, float scale) | 2 | stored_int16 / scale |
| vbPopFrontFloat32 | float vbPopFrontFloat32(VBuffer* vb, float scale) | 4 | stored_int32 / scale |
| vbPopFrontDouble16 | double vbPopFrontDouble16(VBuffer* vb, double scale) | 2 | stored_int16 / scale |
| vbPopFrontDouble32 | double vbPopFrontDouble32(VBuffer* vb, double scale) | 4 | stored_int32 / scale |
| vbPopFrontDouble64 | double vbPopFrontDouble64(VBuffer* vb, double scale) | 8 | stored_int64 / scale |

### 2.6 String Functions

| Function | Signature | Description |
| --- | --- | --- |
| vbAppendString | void vbAppendString(VBuffer* vb, const char* str) | Appends null-terminated string |
| vbPopFrontString | char* vbPopFrontString(VBuffer* vb) | Reads until null terminator, returns allocated string |

### 2.7 VBuffer Structure

```c
typedef struct {
    uint8_t* data;        // Pointer to buffer memory
    int32_t len;          // Current data length in bytes
    int32_t max_len;      // Maximum allocated capacity
    int32_t pos;          // Current read/write position
} VBuffer;
```

### 2.8 Buffer API

| Function | Description |
| --- | --- |
| VBuffer_init(VBuffer* vb, uint8_t* buf, int32_t size) | Initialize buffer with external memory |
| VBuffer_append(VBuffer* vb, const uint8_t* data, int32_t len) | Raw byte append with bounds check |
| VBuffer_pop_front(VBuffer* vb, uint8_t* data, int32_t len) | Raw byte remove from front |
| VBuffer_clear(VBuffer* vb) | Reset position and length to zero |
| VBuffer_get_remaining(VBuffer* vb) | Return remaining readable bytes |

### 2.9 Implementation Pattern

All VByteArray functions follow a consistent pattern:
1. **Bounds checking:** Verify sufficient space before writing or reading
2. **Little-endian encoding:** Multi-byte values are LSB first
3. **Position advancement:** Both len (for writes) and pos (for reads) are updated
4. **No dynamic allocation:** The buffer must be pre-allocated by the caller

```c
void mc_values_to_buffer(mc_values* vals, VBuffer* vb) {
    vbAppendFloat32(vb, vals->v_in, 1e1);
    vbAppendFloat32(vb, vals->temp_mos, 1e1);
    vbAppendFloat32(vb, vals->current_motor, 1e2);
    vbAppendFloat32(vb, vals->current_in, 1e2);
    vbAppendInt32(vb, vals->tachometer);
    vbAppendInt32(vb, vals->tachometer_abs);
}

void mc_values_from_buffer(mc_values* vals, VBuffer* vb) {
    vals->v_in = vbPopFrontFloat32(vb, 1e1);
    vals->temp_mos = vbPopFrontFloat32(vb, 1e1);
    vals->current_motor = vbPopFrontFloat32(vb, 1e2);
    vals->current_in = vbPopFrontFloat32(vb, 1e2);
    vals->tachometer = vbPopFrontInt32(vb);
    vals->tachometer_abs = vbPopFrontInt32(vb);
}
```

---

## 3. Fundamental Types and Enumerations

### 3.1 mc_fault_code

The `mc_fault_code` enumeration defines all error conditions that the VESC firmware can report. Fault codes are transmitted as 32-bit integers via the packet protocol.

```c
typedef enum {
    FAULT_CODE_NONE                     = 0,
    FAULT_CODE_OVER_VOLTAGE             = 1,
    FAULT_CODE_UNDER_VOLTAGE            = 2,
    FAULT_CODE_DRV                      = 3,
    FAULT_CODE_ABS_OVER_CURRENT         = 4,
    FAULT_CODE_OVER_TEMP_FET            = 5,
    FAULT_CODE_OVER_TEMP_MOTOR          = 6,
    FAULT_CODE_GATE_DRIVER_OVER_VOLTAGE = 7,
    FAULT_CODE_GATE_DRIVER_UNDER_VOLTAGE = 8,
    FAULT_CODE_MCU_UNDER_VOLTAGE        = 9,
    FAULT_CODE_BOOTING_FROM_OTP         = 10,
    FAULT_CODE_HALL_SENSOR              = 11,
    FAULT_CODE_ENCODER                  = 12,
    FAULT_CODE_SENSORLESS_ENCODER_MISMATCH = 13,
    FAULT_CODE_DMA_FAILURE              = 14,
    FAULT_CODE_PWM_FAILURE              = 15,
    FAULT_CODE_CAN_COM_FAILURE          = 16,
    FAULT_CODE_NRF_COMM_FAILURE         = 17,
} mc_fault_code;
```

#### Fault Code Reference

| Code | Name | Cause | Recovery |
| --- | --- | --- | --- |
| 0 | FAULT_CODE_NONE | No fault, normal operation | N/A |
| 1 | FAULT_CODE_OVER_VOLTAGE | Input voltage exceeds safety limit | Reduce voltage or configure limit |
| 2 | FAULT_CODE_UNDER_VOLTAGE | Input voltage below minimum | Charge battery or adjust limits |
| 3 | FAULT_CODE_DRV | DRV8301/8302/8320 gate driver fault | Check motor phase wiring |
| 4 | FAULT_CODE_ABS_OVER_CURRENT | Absolute instantaneous overcurrent | Check for short circuits |
| 5 | FAULT_CODE_OVER_TEMP_FET | MOSFET temperature exceeds limit | Improve cooling, reduce current |
| 6 | FAULT_CODE_OVER_TEMP_MOTOR | Motor temperature exceeds limit | Reduce load or improve cooling |
| 7 | FAULT_CODE_GATE_DRIVER_OVER_VOLTAGE | Gate driver supply overvoltage | Check power supply |
| 8 | FAULT_CODE_GATE_DRIVER_UNDER_VOLTAGE | Gate driver undervoltage | Check power supply connections |
| 9 | FAULT_CODE_MCU_UNDER_VOLTAGE | Microcontroller undervoltage | Critical hardware fault |
| 10 | FAULT_CODE_BOOTING_FROM_OTP | Booted from OTP memory | Re-flash firmware |
| 11 | FAULT_CODE_HALL_SENSOR | Hall sensor reading invalid | Check hall wiring |
| 12 | FAULT_CODE_ENCODER | Encoder reading invalid | Check encoder connections |
| 13 | FAULT_CODE_SENSORLESS_ENCODER_MISMATCH | Encoder vs sensorless disagree | Calibrate encoder |
| 14 | FAULT_CODE_DMA_FAILURE | DMA transfer failure | Hardware fault, reset |
| 15 | FAULT_CODE_PWM_FAILURE | PWM timer failure | Hardware fault, reset |
| 16 | FAULT_CODE_CAN_COM_FAILURE | CAN bus communication lost | Check CAN bus wiring |
| 17 | FAULT_CODE_NRF_COMM_FAILURE | NRF radio communication lost | Check NRF module |

### 3.2 mc_state

```c
typedef enum {
    MC_STATE_OFF                   = 0,
    MC_STATE_DETECT                = 1,
    MC_STATE_IDLE                  = 2,
    MC_STATE_ALIGN                 = 3,
    MC_STATE_FOC_ALIGN             = 4,
    MC_STATE_OPENLOOP              = 5,
    MC_STATE_SENSORLESS_FOC        = 6,
    MC_STATE_SENSORED_FOC          = 7,
    MC_STATE_OPENLOOP_POS          = 8,
    MC_STATE_CURRENT               = 9,
    MC_STATE_CONTROLLER_RESET      = 10,
    MC_STATE_INDEX_SEARCH          = 11,
    MC_STATE_SENSORLESS_FOC_POS    = 12,
    MC_STATE_BRAKE                 = 13,
    MC_STATE_BRAKE_CURRENT         = 14,
    MC_STATE_SYNC_START            = 15,
    MC_STATE_TORQUE                = 16,
    MC_STATE_VELOCITY              = 17,
    MC_STATE_POSITION              = 18,
    MC_STATE_TORQUE_VELOCITY       = 19,
    MC_STATE_TORQUE_POSITION       = 20,
    MC_STATE_VELOCITY_POSITION     = 21,
    MC_STATE_ALL                   = 22,
} mc_state;
```

### 3.3 mc_control_mode

```c
typedef enum {
    CONTROL_MODE_DUTY           = 0,
    CONTROL_MODE_CURRENT        = 1,
    CONTROL_MODE_CURRENT_BRAKE  = 2,
    CONTROL_MODE_RPM            = 3,
    CONTROL_MODE_POS            = 4,
    CONTROL_MODE_TORQUE         = 5,
    CONTROL_MODE_VELOCITY       = 6,
    CONTROL_MODE_CURRENT_POS    = 7,
    CONTROL_MODE_CURRENT_VEL    = 8,
    CONTROL_MODE_POS_VEL        = 9,
    CONTROL_MODE_DUTY_VEL       = 10,
    CONTROL_MODE_DUTY_POS       = 11,
    CONTROL_MODE_CURRENT_POS_VEL = 12,
    CONTROL_MODE_NONE           = 13,
} mc_control_mode;
```

### 3.4 motor_type

```c
typedef enum {
    MOTOR_TYPE_BLDC     = 0,
    MOTOR_TYPE_DC       = 1,
    MOTOR_TYPE_FOC      = 2,
    MOTOR_TYPE_STEPPER  = 3,
    MOTOR_TYPE_ACIM     = 4,
} motor_type;
```

### 3.5 sensor_mode

```c
typedef enum {
    SENSOR_MODE_SENSORLESS                 = 0,
    SENSOR_MODE_SENSORED                   = 1,
    SENSOR_MODE_SENSORLESS_AND_SENSORED    = 2,
    SENSOR_MODE_ENCODER                    = 3,
    SENSOR_MODE_HALL_FOC                   = 4,
    SENSOR_MODE_ENCODER_AND_HALL           = 5,
    SENSOR_MODE_SENSORLESS_N_FOC           = 6,
    SENSOR_MODE_HALL_FOC_SENSORLESS        = 7,
    SENSOR_MODE_ENCODER_SENSORLESS         = 8,
} sensor_mode;
```

### 3.6 inverter_type

```c
typedef enum {
    INVERTER_TYPE_DRV8301   = 0,
    INVERTER_TYPE_DRV8303   = 1,
    INVERTER_TYPE_DRV8320   = 2,
    INVERTER_TYPE_DRV8323   = 3,
    INVERTER_TYPE_TMC6035   = 4,
    INVERTER_TYPE_GD3000    = 5,
    INVERTER_TYPE_IRS2110   = 6,
    INVERTER_TYPE_CUSTOM    = 7,
    INVERTER_TYPE_NONE      = 8,
} inverter_type;
```

### 3.7 comm_mode

```c
typedef enum {
    COMM_MODE_CAN_PACKET     = 0,
    COMM_MODE_CAN_PDO        = 1,
    COMM_MODE_UART           = 2,
    COMM_MODE_USB            = 3,
    COMM_MODE_NRF            = 4,
} comm_mode;
```


---

## 4. MC_VALUES -- Real-time Motor Values

The `mc_values` structure is the primary real-time telemetry structure returned in response to COMM_GET_VALUES and COMM_GET_VALUES_SELECTIVE.

### 4.1 Structure Definition

```c
typedef struct {
    float v_in;                // Input voltage [V]
    float temp_mos;            // Average MOSFET temperature [C]
    float temp_mos_1;          // MOSFET 1 temperature [C]
    float temp_mos_2;          // MOSFET 2 temperature [C]
    float temp_mos_3;          // MOSFET 3 temperature [C]
    float temp_motor;          // Motor temperature [C]
    float current_motor;       // Motor current [A]
    float current_in;          // Input current [A]
    float id;                  // D-axis current [A]
    float iq;                  // Q-axis current [A]
    float rpm;                 // Electrical RPM
    float duty_now;            // Duty cycle [0.0 - 1.0]
    float amp_hours;           // Amp-hours consumed
    float amp_hours_charged;   // Amp-hours regenerated
    float watt_hours;          // Watt-hours consumed
    float watt_hours_charged;  // Watt-hours regenerated
    int32_t tachometer;        // Tachometer counts
    int32_t tachometer_abs;    // Absolute tachometer
    float position;            // Rotor position [degrees]
    mc_fault_code fault_code;  // Current fault code
    int32_t vesc_id;           // VESC CAN ID
    float vd;                  // D-axis voltage [V]
    float vq;                  // Q-axis voltage [V]
    float temp_mos_4;          // MOSFET 4 temperature [C]
    float temp_mos_5;          // MOSFET 5 temperature [C]
    float temp_mos_6;          // MOSFET 6 temperature [C]
    float total_current;       // Total motor current magnitude [A]
    float ah_tot;              // Total Ah, direction agnostic
    float wh_tot;              // Total Wh, direction agnostic
    float temp_mos_1_latched;  // Latched peak MOS 1 temp
    float temp_mos_2_latched;  // Latched peak MOS 2 temp
    float temp_mos_3_latched;  // Latched peak MOS 3 temp
    float temp_mos_4_latched;  // Latched peak MOS 4 temp
    float temp_mos_5_latched;  // Latched peak MOS 5 temp
    float temp_mos_6_latched;  // Latched peak MOS 6 temp
    float temp_motor_latched;  // Latched peak motor temp
} mc_values;
```

### 4.2 Base Serialization Table (92 bytes)

| Offset | Field | Wire Type | Bytes | Scale | VByteArray Call |
| --- | --- | --- | --- | --- | --- |
| 0 | v_in | int32_t | 4 | /1e1 | vbAppendFloat32(vb, val, 1e1) |
| 4 | temp_mos | int32_t | 4 | /1e1 | vbAppendFloat32(vb, val, 1e1) |
| 8 | temp_mos_1 | int32_t | 4 | /1e1 | vbAppendFloat32(vb, val, 1e1) |
| 12 | temp_mos_2 | int32_t | 4 | /1e1 | vbAppendFloat32(vb, val, 1e1) |
| 16 | temp_mos_3 | int32_t | 4 | /1e1 | vbAppendFloat32(vb, val, 1e1) |
| 20 | temp_motor | int32_t | 4 | /1e1 | vbAppendFloat32(vb, val, 1e1) |
| 24 | current_motor | int32_t | 4 | /1e2 | vbAppendFloat32(vb, val, 1e2) |
| 28 | current_in | int32_t | 4 | /1e2 | vbAppendFloat32(vb, val, 1e2) |
| 32 | id | int32_t | 4 | /1e2 | vbAppendFloat32(vb, val, 1e2) |
| 36 | iq | int32_t | 4 | /1e2 | vbAppendFloat32(vb, val, 1e2) |
| 40 | rpm | int32_t | 4 | /1e0 | vbAppendFloat32(vb, val, 1e0) |
| 44 | duty_now | int32_t | 4 | /1e3 | vbAppendFloat32(vb, val, 1e3) |
| 48 | amp_hours | int32_t | 4 | /1e4 | vbAppendFloat32(vb, val, 1e4) |
| 52 | amp_hours_charged | int32_t | 4 | /1e4 | vbAppendFloat32(vb, val, 1e4) |
| 56 | watt_hours | int32_t | 4 | /1e4 | vbAppendFloat32(vb, val, 1e4) |
| 60 | watt_hours_charged | int32_t | 4 | /1e4 | vbAppendFloat32(vb, val, 1e4) |
| 64 | tachometer | int32_t | 4 | 1 | vbAppendInt32(vb, val) |
| 68 | tachometer_abs | int32_t | 4 | 1 | vbAppendInt32(vb, val) |
| 72 | position | int32_t | 4 | /1e6 | vbAppendFloat32(vb, val, 1e6) |
| 76 | fault_code | int32_t | 4 | 1 | vbAppendInt32(vb, val) |
| 80 | vesc_id | int32_t | 4 | 1 | vbAppendInt32(vb, val) |
| 84 | vd | int32_t | 4 | /1e3 | vbAppendFloat32(vb, val, 1e3) |
| 88 | vq | int32_t | 4 | /1e3 | vbAppendFloat32(vb, val, 1e3) |

**Base total:** 92 bytes (23 fields x 4 bytes each)

### 4.3 Extended Fields (FW 5.x+, 144 bytes total)

| Offset | Field | Wire Type | Bytes | Scale |
| --- | --- | --- | --- | --- |
| 92 | temp_mos_4 | int32_t | 4 | /1e1 |
| 96 | temp_mos_5 | int32_t | 4 | /1e1 |
| 100 | temp_mos_6 | int32_t | 4 | /1e1 |
| 104 | total_current | int32_t | 4 | /1e2 |
| 108 | ah_tot | int32_t | 4 | /1e4 |
| 112 | wh_tot | int32_t | 4 | /1e4 |
| 116 | temp_mos_1_latched | int32_t | 4 | /1e1 |
| 120 | temp_mos_2_latched | int32_t | 4 | /1e1 |
| 124 | temp_mos_3_latched | int32_t | 4 | /1e1 |
| 128 | temp_mos_4_latched | int32_t | 4 | /1e1 |
| 132 | temp_mos_5_latched | int32_t | 4 | /1e1 |
| 136 | temp_mos_6_latched | int32_t | 4 | /1e1 |
| 140 | temp_motor_latched | int32_t | 4 | /1e1 |

**Extended total:** 144 bytes (36 fields x 4 bytes each)

### 4.4 COMM_GET_VALUES_SELECTIVE Bitmask

COMM_GET_VALUES_SELECTIVE (command 55) allows requesting a subset of fields using a 64-bit bitmask.

| Bit | Field | Bit | Field |
| --- | --- | --- | --- |
| 0 | v_in | 12 | amp_hours_charged |
| 1 | temp_mos | 13 | watt_hours |
| 2 | temp_mos_1 | 14 | watt_hours_charged |
| 3 | temp_mos_2 | 15 | tachometer |
| 4 | temp_mos_3 | 16 | tachometer_abs |
| 5 | temp_motor | 17 | position |
| 6 | current_motor | 18 | fault_code |
| 7 | current_in | 19 | vesc_id |
| 8 | id | 20 | vd |
| 9 | iq | 21 | vq |
| 10 | rpm | 22 | temp_mos_4 |
| 11 | duty_now | 23+ | extended fields |

### 4.5 Python Unpacking

```python
import struct

def unpack_mc_values(data: bytes) -> dict:
    """Unpack mc_values from COMM_GET_VALUES response (92 byte base)."""
    fields = struct.unpack('<' + 'i' * 23, data[:92])
    return {
        'v_in': fields[0] / 10.0,
        'temp_mos': fields[1] / 10.0,
        'temp_mos_1': fields[2] / 10.0,
        'temp_mos_2': fields[3] / 10.0,
        'temp_mos_3': fields[4] / 10.0,
        'temp_motor': fields[5] / 10.0,
        'current_motor': fields[6] / 100.0,
        'current_in': fields[7] / 100.0,
        'id': fields[8] / 100.0,
        'iq': fields[9] / 100.0,
        'rpm': float(fields[10]),
        'duty_now': fields[11] / 1000.0,
        'amp_hours': fields[12] / 10000.0,
        'amp_hours_charged': fields[13] / 10000.0,
        'watt_hours': fields[14] / 10000.0,
        'watt_hours_charged': fields[15] / 10000.0,
        'tachometer': fields[16],
        'tachometer_abs': fields[17],
        'position': fields[18] / 1000000.0,
        'fault_code': fields[19],
        'vesc_id': fields[20],
        'vd': fields[21] / 1000.0,
        'vq': fields[22] / 1000.0,
    }
```

---

## 5. mc_configuration (MCCONF) -- Motor Controller Configuration

The `mc_configuration` structure (abbreviated MCCONF) contains all motor control parameters. It is read/written via COMM_GET_MCCONF (24) and COMM_SET_MCCONF (25). The structure is large (approximately 400+ bytes depending on firmware version) and is serialized field-by-field using VByteArray primitives.

### 5.1 PWM and Commutation Settings

| cDefine Name | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_PWM_MODE | pwm_mode | int32_t | PWM modulation mode (see pwm_mode enum) | PWM_MODE_SYNCHRONOUS | enum |
| CC_COMM_MODE | comm_mode | int32_t | Commutation mode (block vs FOC) | COMM_MODE_FOC | enum |
| CC_PWM_FREQUENCY | pwm_frequency | float | PWM switching frequency | 40000 | Hz |
| CC_DEAD_TIME | dead_time | float | Gate driver dead time | 100 | ns |
| CC_MIN_DUTY | min_duty | float | Minimum duty cycle | 0.0 | ratio |
| CC_MAX_DUTY | max_duty | float | Maximum duty cycle | 0.95 | ratio |
| CC_DUTY_RAMP | duty_ramp | float | Duty cycle ramp rate | 0.02 | per step |
| CC_MIN_DUTY_BOOST | min_duty_boost | float | Minimum duty for boost mode | 0.0 | ratio |

### 5.2 Current Limits

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_CURRENT_LIMIT | l_current_max | float | Motor current limit (forward) | 80.0 | A |
| CC_CURRENT_LIMIT_MIN | l_current_min | float | Motor current limit (reverse) | -80.0 | A |
| CC_CURRENT_IN_LIMIT | l_in_current_max | float | Input current limit | 80.0 | A |
| CC_CURRENT_IN_LIMIT_MIN | l_in_current_min | float | Input current limit (regen) | -80.0 | A |
| CC_ABS_CURRENT_MAX | l_abs_current_max | float | Absolute instantaneous overcurrent limit | 150.0 | A |
| CC_CURRENT_LIMIT_ACC | l_current_max_scale | float | Current limit scaling factor for acceleration | 1.0 | ratio |
| CC_CURRENT_LIMIT_DEC | l_current_min_scale | float | Current limit scaling for deceleration | 1.0 | ratio |
| CC_IOUT_ACCEL | l_out_current_max_accel | float | Output current limit during acceleration | 150.0 | A |
| CC_IOUT_DEACCEL | l_out_current_max_deaccel | float | Output current limit during deceleration | 300.0 | A |
| CC_CURRENT_OFFSET | current_offset | float | ADC current sense offset calibration | 0.0 | A |
| CC_CURRENT_OFFSET_2 | current_offset_2 | float | ADC current sense offset channel 2 | 0.0 | A |
| CC_CURRENT_OFFSET_3 | current_offset_3 | float | ADC current sense offset channel 3 | 0.0 | A |

### 5.3 Voltage Limits

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_V_IN_MIN | l_voltage_min | float | Minimum input voltage (under-voltage cutoff) | 8.0 | V |
| CC_V_IN_MAX | l_voltage_max | float | Maximum input voltage (over-voltage cutoff) | 60.0 | V |
| CC_V_IN_BRAKE_MIN | l_voltage_brake_min | float | Minimum voltage for brake mode | 10.0 | V |
| CC_V_IN_BRAKE_MAX | l_voltage_brake_max | float | Maximum voltage for brake mode | 56.0 | V |
| CC_V_IN_DUTY_BOOST | l_voltage_duty_boost | float | Voltage threshold for duty boost | 24.0 | V |
| CC_V_IN_DUTY_BOOST_MAX | l_voltage_duty_boost_max | float | Max voltage for duty boost | 48.0 | V |
| CC_V_IN_OVERCURRENT_MAX | l_voltage_overcurrent_max | float | Voltage for overcurrent detection | 50.0 | V |

### 5.4 RPM Limits

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_RPM_LIMIT | l_rpm_max | float | Maximum RPM (speed limit) | 50000.0 | RPM |
| CC_RPM_LIMIT_MIN | l_rpm_min | float | Minimum RPM (negative speed limit) | -50000.0 | RPM |
| CC_RPM_LIMIT_ACCEL | l_rpm_max_accel | float | RPM limit during acceleration | 60000.0 | RPM |
| CC_RPM_LIMIT_DEACCEL | l_rpm_max_deaccel | float | RPM limit during deceleration | 60000.0 | RPM |

### 5.5 Temperature Limits and Sensors

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_TEMP_FET_LIMIT | l_temp_fet_limit | float | MOSFET over-temperature cutoff | 80.0 | C |
| CC_TEMP_FET_START | l_temp_fet_start | float | MOSFET temperature derating start | 60.0 | C |
| CC_TEMP_FET_END | l_temp_fet_end | float | MOSFET temperature full derating | 100.0 | C |
| CC_TEMP_MOTOR_LIMIT | l_temp_motor_limit | float | Motor over-temperature cutoff | 90.0 | C |
| CC_TEMP_MOTOR_START | l_temp_motor_start | float | Motor temperature derating start | 70.0 | C |
| CC_TEMP_MOTOR_END | l_temp_motor_end | float | Motor temperature full derating | 110.0 | C |
| CC_TEMP_ACCEL_DEC | l_temp_accel_dec | float | Temperature coefficient of acceleration limit | 0.01 | per C |
| CC_TEMP_PWM_DEC | l_temp_pwm_dec | float | Temperature coefficient of PWM reduction | 0.005 | per C |
| CC_TEMP_SENSOR_ENABLE | temp_sensor_enable | int32_t | Enable temperature sensors | 1 | bool |
| CC_TEMP_SENSOR_1_TYPE | temp_sensor_1_type | int32_t | Temperature sensor 1 type (NTC/PTC/KTY) | 0 | enum |
| CC_TEMP_SENSOR_2_TYPE | temp_sensor_2_type | int32_t | Temperature sensor 2 type | 0 | enum |

### 5.6 FOC Settings

#### FOC Current PI Gains

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_FOC_CURRENT_KP | foc_current_kp | float | FOC current loop proportional gain | 0.1 | V/A |
| CC_FOC_CURRENT_KI | foc_current_ki | float | FOC current loop integral gain | 10.0 | V/(A*s) |
| CC_FOC_CURRENT_KP_D | foc_current_kp_d | float | D-axis current proportional gain | 0.1 | V/A |
| CC_FOC_CURRENT_KI_D | foc_current_ki_d | float | D-axis current integral gain | 10.0 | V/(A*s) |
| CC_FOC_CURRENT_KP_Q | foc_current_kp_q | float | Q-axis current proportional gain | 0.1 | V/A |
| CC_FOC_CURRENT_KI_Q | foc_current_ki_q | float | Q-axis current integral gain | 10.0 | V/(A*s) |
| CC_FOC_CURRENT_INT_LIM | foc_current_integral_limit | float | Current integral term limit | 1000.0 | V |
| CC_FOC_CURRENT_INT_LIM_D | foc_current_integral_limit_d | float | D-axis integral limit | 1000.0 | V |
| CC_FOC_CURRENT_INT_LIM_Q | foc_current_integral_limit_q | float | Q-axis integral limit | 1000.0 | V |

#### FOC Observer and Flux Estimation

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_FOC_OBSERVER_GAIN | foc_observer_gain | float | Sensorless observer gain | 10000.0 | Hz |
| CC_FOC_OBSERVER_GAIN_SLOW | foc_observer_gain_slow | float | Observer gain for low speed | 1000.0 | Hz |
| CC_FOC_OBSERVER_GAIN_FAST | foc_observer_gain_fast | float | Observer gain for high speed | 50000.0 | Hz |
| CC_FOC_OBSERVER_GAIN_2 | foc_observer_gain_2 | float | Secondary observer gain | 5000.0 | Hz |
| CC_FOC_FLUX_LINKAGE | foc_flux_linkage | float | Motor flux linkage (from detection) | 0.01 | Wb |
| CC_FOC_FLUX_LINKAGE_2 | foc_flux_linkage_2 | float | Secondary flux linkage | 0.01 | Wb |
| CC_FOC_FLUX_WEAKENING_ENABLE | foc_flux_weakening_enable | int32_t | Enable field weakening | 0 | bool |
| CC_FOC_FLUX_WEAKENING_MAX | foc_flux_weakening_max | float | Maximum field weakening current | 0.0 | A |
| CC_FOC_FLUX_WEAKENING_START_RPM | foc_flux_weakening_start_rpm | float | RPM to start field weakening | 40000.0 | RPM |

#### FOC Sensor Mode

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_SENSOR_MODE | sensor_mode | int32_t | Sensor mode selection | SENSOR_MODE_SENSORLESS | enum |
| CC_FOC_SENSOR_MODE | foc_sensor_mode | int32_t | FOC sensor mode (legacy alias) | 0 | enum |
| CC_FOC_HYBRID_SWITCH_RPM | foc_hybrid_switch_rpm | float | RPM to switch between hall and sensorless | 3000.0 | RPM |
| CC_FOC_HYBRID_HYSTERESIS | foc_hybrid_hysteresis | float | Hybrid switch hysteresis | 500.0 | RPM |

### 5.7 Speed PID Controller

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_SPEED_PID_KP | speed_pid_kp | float | Speed PI proportional gain | 0.05 | (A*s)/rad |
| CC_SPEED_PID_KI | speed_pid_ki | float | Speed PI integral gain | 0.5 | A/rad |
| CC_SPEED_PID_KD | speed_pid_kd | float | Speed PID derivative gain | 0.0 | A*s^2/rad |
| CC_SPEED_PID_KP_DIV | speed_pid_kp_div | float | KP divisor (internal scaling) | 1.0 |  |
| CC_SPEED_PID_KI_DIV | speed_pid_ki_div | float | KI divisor (internal scaling) | 1.0 |  |
| CC_SPEED_PID_KD_DIV | speed_pid_kd_div | float | KD divisor (internal scaling) | 1.0 |  |
| CC_SPEED_PID_INT_LIMIT | speed_pid_integral_limit | float | Speed PI integral term limit | 1000.0 | A |
| CC_SPEED_PID_INT_LIMIT_MIN | speed_pid_integral_limit_min | float | Speed PI integral lower limit | -1000.0 | A |
| CC_SPEED_PID_ANGULAR_RAMP | speed_pid_angular_ramp | float | Angular velocity ramp rate | 5000.0 | RPM/s |
| CC_SPEED_PID_POS_ERR_LIMIT | speed_pid_pos_error_limit | float | Position error limit for speed PI | 1000.0 | rad |
| CC_SPEED_PID_OUTPUT_LIMIT | speed_pid_output_limit | float | Speed PI output limit | 100.0 | A |
| CC_SPEED_PID_ACCEL_LIMIT | speed_pid_accel_limit | float | Acceleration limit | 10000.0 | RPM/s |
| CC_SPEED_PID_DEACCEL_LIMIT | speed_pid_deaccel_limit | float | Deceleration limit | 10000.0 | RPM/s |

### 5.8 Position PID Controller

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_POS_PID_KP | pos_pid_kp | float | Position PID proportional gain | 20.0 | A/rad |
| CC_POS_PID_KI | pos_pid_ki | float | Position PID integral gain | 0.0 | A/(rad*s) |
| CC_POS_PID_KD | pos_pid_kd | float | Position PID derivative gain | 0.5 | A*s/rad |
| CC_POS_PID_KP_DIV | pos_pid_kp_div | float | Position KP divisor | 1.0 |  |
| CC_POS_PID_KI_DIV | pos_pid_ki_div | float | Position KI divisor | 1.0 |  |
| CC_POS_PID_KD_DIV | pos_pid_kd_div | float | Position KD divisor | 1.0 |  |
| CC_POS_PID_INT_LIMIT | pos_pid_integral_limit | float | Position integral term limit | 1000.0 | A |
| CC_POS_PID_INT_LIMIT_MIN | pos_pid_integral_limit_min | float | Position integral lower limit | -1000.0 | A |
| CC_POS_PID_OUTPUT_LIMIT | pos_pid_output_limit | float | Position PID output limit | 100.0 | A |
| CC_POS_PID_ANGULAR_RAMP | pos_pid_angular_ramp | float | Position angular velocity ramp | 5000.0 | RPM/s |
| CC_POS_PID_POS_ERR_LIMIT | pos_pid_pos_error_limit | float | Position error limit | 100.0 | rad |
| CC_POS_PID_ACCEL_LIMIT | pos_pid_accel_limit | float | Position acceleration limit | 10000.0 | RPM/s |
| CC_POS_PID_DEACCEL_LIMIT | pos_pid_deaccel_limit | float | Position deceleration limit | 10000.0 | RPM/s |

### 5.9 Sensorless Settings

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_SL_STARTUP_MODE | sl_startup_mode | int32_t | Sensorless startup method | 0 | enum |
| CC_SL_STARTUP_RPM | sl_startup_rpm | float | Target RPM during startup ramp | 500.0 | RPM |
| CC_SL_STARTUP_CURRENT | sl_startup_current | float | Current during startup ramp | 2.0 | A |
| CC_SL_STARTUP_DUTY | sl_startup_duty | float | Duty cycle during startup ramp | 0.05 | ratio |
| CC_SL_STARTUP_TIME | sl_startup_time | float | Startup ramp duration | 1.0 | s |
| CC_SL_MIN_RPM | sl_min_rpm | float | Minimum RPM for closed-loop sensorless | 1000.0 | RPM |
| CC_SL_MIN_RPM_START | sl_min_rpm_start | float | Minimum RPM to start BEMF detection | 500.0 | RPM |
| CC_SL_CURRENT_CONTROL | sl_current_control | int32_t | Use current control during startup | 1 | bool |
| CC_SL_OBSERVER_TYPE | sl_observer_type | int32_t | Observer type (BEMF/flux) | 0 | enum |
| CC_SL_OBSERVER_FILTER | sl_observer_filter | float | Observer low-pass filter cutoff | 1000.0 | Hz |

### 5.10 Hall Sensor Settings

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_HALL_DIRECTION | hall_direction | int32_t | Hall sensor rotation direction | 1 | 1 or -1 |
| CC_HALL_POLE_PAIRS | hall_pole_pairs | int32_t | Motor pole pairs (from hall spacing) | 7 | poles/2 |
| CC_HALL_INTERPOLATION | hall_interpolation | int32_t | Enable hall sensor interpolation for FOC | 1 | bool |
| CC_HALL_POS_OFFSET | hall_pos_offset | float | Hall electrical position offset | 0.0 | deg |
| CC_HALL_PRE_ALIGN | hall_pre_align | int32_t | Run pre-alignment before hall FOC | 1 | bool |
| CC_HALL_ALIGN_CURRENT | hall_align_current | float | Alignment current for hall sensors | 5.0 | A |
| CC_HALL_ALIGN_TIME | hall_align_time | float | Alignment pulse duration | 0.5 | s |
| CC_HALL_SL_OPENLOOP_RPM | hall_sl_openloop_rpm | float | Open-loop RPM to start hall detection | 200.0 | RPM |
| CC_HALL_SL_OPENLOOP_TIME | hall_sl_openloop_time | float | Max open-loop time for hall sync | 3.0 | s |
| CC_HALL_TAB | hall_tab | int32_t[6] | Hall transition table (6 entries) | {0} | raw |

### 5.11 Encoder Settings

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_ENCODER_MODE | encoder_mode | int32_t | Encoder mode (ABI, SPI, etc.) | ENCODER_MODE_ABI | enum |
| CC_ENCODER_CPR | encoder_cpr | int32_t | Encoder counts per revolution | 4096 | counts |
| CC_ENCODER_USE_INDEX | encoder_use_index | int32_t | Use encoder index for homing | 1 | bool |
| CC_ENCODER_INDEX_OFFSET | encoder_index_offset | float | Index pulse electrical offset | 0.0 | deg |
| CC_ENCODER_INDEX_DIRECTION | encoder_index_direction | int32_t | Direction to search for index | 1 | 1 or -1 |
| CC_ENCODER_INDEX_SEARCH_SPEED | encoder_index_search_speed | float | RPM for index search | 200.0 | RPM |
| CC_ENCODER_INDEX_SEARCH_TIME | encoder_index_search_time | float | Max duration for index search | 5.0 | s |
| CC_ENCODER_PRE_ALIGN | encoder_pre_align | int32_t | Run pre-alignment before encoder use | 1 | bool |
| CC_ENCODER_ALIGN_CURRENT | encoder_align_current | float | Alignment current for encoder | 5.0 | A |
| CC_ENCODER_ALIGN_TIME | encoder_align_time | float | Alignment pulse duration | 1.0 | s |
| CC_ENCODER_OFFSET | encoder_offset | float | Encoder electrical offset (from detection) | 0.0 | deg |
| CC_ENCODER_FILTER | encoder_filter | float | Encoder speed estimation filter cutoff | 500.0 | Hz |
| CC_ENCODER_ERROR_CORRECTION | encoder_error_correction | int32_t | Enable encoder error correction | 1 | bool |
| CC_ENCODER_ERROR_THRESHOLD | encoder_error_threshold | float | Max allowable encoder error | 5.0 | % |

### 5.12 Motor Type and General Settings

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_MOTOR_TYPE | motor_type | int32_t | Motor type (BLDC/DC/FOC) | MOTOR_TYPE_BLDC | enum |
| CC_POLE_PAIRS | pole_pairs | int32_t | Number of motor pole pairs | 7 | pairs |
| CC_RESISTANCE | r_winding | float | Motor phase-to-neutral resistance | 0.05 | ohm |
| CC_INDUCTANCE | l_winding | float | Motor phase-to-neutral inductance | 1.5e-5 | H |
| CC_MOTOR_CURRENT_RAMP | current_ramp | float | Current command ramp rate | 100.0 | A/s |
| CC_MOTOR_CURRENT_FILTER | current_filter | float | Current measurement low-pass filter | 0.01 | Hz |
| CC_MOTOR_OVERLOAD | motor_overload | float | Motor thermal overload constant | 100.0 | A^2*s |
| CC_MOTOR_CURRENT_RAMP_TIME | current_ramp_time | float | Current ramp time constant | 0.01 | s |
| CC_MOTOR_VOLTAGE_RAMP | voltage_ramp | float | Voltage ramp rate limit | 0.5 | V/s |
| CC_MOTOR_MODEL | motor_model | int32_t | Motor model for simulation | 0 | enum |

### 5.13 Driver IC Protection

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_DRV_OC_LATCH | drv_oc_latch | int32_t | Overcurrent latch mode (auto-recover/latch-off) | 1 | bool |
| CC_DRV_OC_TRESH | drv_oc_thresh | float | Overcurrent threshold | 100.0 | A |
| CC_DRV_OC_TIME | drv_oc_time | float | Overcurrent blanking time | 2.0e-6 | s |
| CC_DRV_OC_DEGLITCH | drv_oc_deglitch | float | Overcurrent deglitch filter | 1.0e-6 | s |
| CC_DRV_UVLO | drv_uvlo | float | Gate driver undervoltage lockout | 8.0 | V |
| CC_DRV_OVLO | drv_ovlo | float | Gate driver overvoltage lockout | 60.0 | V |
| CC_DRV_CURRENT_LIMIT | drv_current_limit | float | Gate driver peak current limit | 1.5 | A |
| CC_DRV_GATE_SOURCE | drv_gate_source | float | Gate drive source current | 1.0 | A |
| CC_DRV_GATE_SINK | drv_gate_sink | float | Gate drive sink current | 2.0 | A |
| CC_DRV_OT_SHUTDOWN | drv_ot_shutdown | float | Driver over-temperature shutdown | 150.0 | C |
| CC_DRV_OT_WARNING | drv_ot_warning | float | Driver temperature warning | 125.0 | C |

### 5.14 MCCONF Serialization Notes

The MCCONF structure is serialized in a fixed field order matching the order shown in the tables above. Key serialization properties:

- Integer fields (int32_t) use `vbAppendInt32` / `vbPopFrontInt32`
- Float fields use `vbAppendFloat32` / `vbPopFrontFloat32` with appropriate scale factors
- Most float fields use scale 1e6 or 1e3 depending on precision requirements
- Arrays (hall_tab) are serialized element-by-element
- The total MCCONF size is firmware-version dependent; check firmware source for exact byte count


---

## 6. app_configuration (APPCONF) -- Application Configuration

The `app_configuration` structure (APPCONF) holds application-level settings for input mapping, communication, and power management. It is read/written via COMM_GET_APPCONF (26) and COMM_SET_APPCONF (27).

### 6.1 General Application Settings

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_APP_CONTROL_MODE | app_control_mode | int32_t | Application control mode | APP_CTRL_MODE_PPM | enum |
| CC_APP_TO_USE | app_to_use | int32_t | Which app input to use | APP_PPM_AND_ADC | enum |
| CC_APP_SAFETY_TIMEOUT | app_safety_timeout | float | Safety timeout for input loss | 1.0 | s |
| CC_APP_STARTUP_MODE | app_startup_mode | int32_t | Behavior on startup | APP_STARTUP_MODE_NORMAL | enum |
| CC_APP_HW_VER | app_hw_ver | int32_t | Hardware version identifier | 60 | id |

### 6.2 PPM Input Mapping

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_PPM_PULSE_LENGTH_MIN | ppm_pulse_length_min | float | Minimum PPM pulse width | 1.0e-3 | s |
| CC_PPM_PULSE_LENGTH_MAX | ppm_pulse_length_max | float | Maximum PPM pulse width | 2.0e-3 | s |
| CC_PPM_PULSE_LENGTH_NEUTRAL | ppm_pulse_length_neutral | float | Neutral PPM pulse width | 1.5e-3 | s |
| CC_PPM_PULSE_LENGTH_DEADBAND | ppm_pulse_length_deadband | float | PPM deadband around neutral | 0.02e-3 | s |
| CC_PPM_TIMEOUT | ppm_timeout | float | PPM signal timeout | 1.0 | s |
| CC_PPM_CONTROL_MODE | ppm_control_mode | int32_t | Control mode for PPM input | CONTROL_MODE_CURRENT | enum |
| CC_PPM_REVERSE | ppm_reverse | int32_t | Reverse PPM input direction | 0 | bool |
| CC_PPM_SLIDER_ACTIVE | ppm_slider_active | int32_t | Use PPM slider input | 0 | enum |
| CC_PPM_SLIDER_MIN | ppm_slider_min | float | Slider minimum value | 0.0 | ratio |
| CC_PPM_SLIDER_MAX | ppm_slider_max | float | Slider maximum value | 1.0 | ratio |
| CC_PPM_SLIDER_NEUTRAL | ppm_slider_neutral | float | Slider neutral value | 0.5 | ratio |
| CC_PPM_SLIDER_DEADBAND | ppm_slider_deadband | float | Slider deadband | 0.02 | ratio |
| CC_PPM_SLIDER_MAP_FORWARD | ppm_slider_map_forward | float | Slider forward mapping exponent | 1.0 |  |
| CC_PPM_SLIDER_MAP_REVERSE | ppm_slider_map_reverse | float | Slider reverse mapping exponent | 1.0 |  |
| CC_PPM_RAMP_TIME | ppm_ramp_time | float | PPM input ramp time | 0.5 | s |
| CC_PPM_RAMP_TIME_REVERSE | ppm_ramp_time_reverse | float | PPM reverse ramp time | 0.5 | s |
| CC_PPM_RAMP_TIME_FORWARD | ppm_ramp_time_forward | float | PPM forward ramp time | 0.5 | s |
| CC_PPM_EXPERT_MODE | ppm_expert_mode | int32_t | Expert PPM calibration mode | 0 | bool |

### 6.3 ADC Input Mapping

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_ADC_1_MIN | adc_1_min | float | ADC channel 1 minimum voltage | 0.0 | V |
| CC_ADC_1_MAX | adc_1_max | float | ADC channel 1 maximum voltage | 3.3 | V |
| CC_ADC_1_NEUTRAL | adc_1_neutral | float | ADC channel 1 neutral voltage | 1.65 | V |
| CC_ADC_1_DEADBAND | adc_1_deadband | float | ADC channel 1 deadband | 0.02 | V |
| CC_ADC_1_CONTROL_MODE | adc_1_control_mode | int32_t | Control mode for ADC 1 | CONTROL_MODE_CURRENT | enum |
| CC_ADC_1_REVERSE | adc_1_reverse | int32_t | Reverse ADC 1 direction | 0 | bool |
| CC_ADC_1_RAMP_TIME | adc_1_ramp_time | float | ADC 1 ramp time | 0.5 | s |
| CC_ADC_1_MAP_FORWARD | adc_1_map_forward | float | ADC 1 forward mapping exponent | 1.0 |  |
| CC_ADC_1_MAP_REVERSE | adc_1_map_reverse | float | ADC 1 reverse mapping exponent | 1.0 |  |
| CC_ADC_1_SLIDER_ACTIVE | adc_1_slider_active | int32_t | Use ADC 1 as slider input | 0 | bool |
| CC_ADC_1_SLIDER_MIN | adc_1_slider_min | float | ADC 1 slider minimum | 0.0 | V |
| CC_ADC_1_SLIDER_MAX | adc_1_slider_max | float | ADC 1 slider maximum | 3.3 | V |
| CC_ADC_2_MIN | adc_2_min | float | ADC channel 2 minimum | 0.0 | V |
| CC_ADC_2_MAX | adc_2_max | float | ADC channel 2 maximum | 3.3 | V |
| CC_ADC_2_NEUTRAL | adc_2_neutral | float | ADC channel 2 neutral | 1.65 | V |
| CC_ADC_2_DEADBAND | adc_2_deadband | float | ADC channel 2 deadband | 0.02 | V |
| CC_ADC_2_CONTROL_MODE | adc_2_control_mode | int32_t | Control mode for ADC 2 | CONTROL_MODE_CURRENT | enum |
| CC_ADC_2_REVERSE | adc_2_reverse | int32_t | Reverse ADC 2 | 0 | bool |
| CC_ADC_2_RAMP_TIME | adc_2_ramp_time | float | ADC 2 ramp time | 0.5 | s |

### 6.4 NRF / Nunchuk Settings

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_NRF_BASE_ADDR | nrf_base_addr | int32_t | NRF24 base address | 0xABCDABCD | hex |
| CC_NRF_CHANNEL | nrf_channel | int32_t | NRF24 radio channel | 100 | channel |
| CC_NRF_BAUD | nrf_baud | int32_t | NRF24 baud rate | NRF_BAUD_2M | enum |
| CC_NRF_CRC | nrf_crc | int32_t | NRF24 CRC mode | NRF_CRC_16BIT | enum |
| CC_NRF_RETRY_DELAY | nrf_retry_delay | int32_t | NRF retransmit delay | 1000 | us |
| CC_NRF_RETRY_COUNT | nrf_retry_count | int32_t | NRF retransmit count | 3 | count |
| CC_NRF_ACK_PAYLOAD | nrf_ack_payload | int32_t | Use NRF ACK payload | 1 | bool |
| CC_NRF_POWER | nrf_power | int32_t | NRF TX power | NRF_POWER_0DB | enum |
| CC_NCHUK_MODE | nchuk_mode | int32_t | Nunchuk mode (standard/joy) | NCHUK_MODE_STANDARD | enum |
| CC_NCHUK_CONTROL_MODE | nchuk_control_mode | int32_t | Nunchuk control mode | CONTROL_MODE_CURRENT | enum |
| CC_NCHUK_REVERSE | nchuk_reverse | int32_t | Reverse nunchuk direction | 0 | bool |
| CC_NCHUK_RAMP_TIME | nchuk_ramp_time | float | Nunchuk ramp time | 0.5 | s |
| CC_NCHUK_JOY_DEADBAND | nchuk_joy_deadband | float | Joystick deadband | 0.05 | ratio |

### 6.5 Communication Settings

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_BAUD_RATE | baud_rate | int32_t | UART baud rate | 115200 | baud |
| CC_CAN_BAUD_RATE | can_baud_rate | int32_t | CAN bus baud rate | 500000 | baud |
| CC_CAN_STATUS_RATE | can_status_rate | int32_t | CAN status message rate | 50 | Hz |
| CC_CAN_STATUS_MSG_1 | can_status_msg_1 | int32_t | CAN status message 1 config | 0 | enum |
| CC_CAN_STATUS_MSG_2 | can_status_msg_2 | int32_t | CAN status message 2 config | 0 | enum |
| CC_CAN_STATUS_MSG_3 | can_status_msg_3 | int32_t | CAN status message 3 config | 0 | enum |
| CC_CAN_STATUS_MSG_4 | can_status_msg_4 | int32_t | CAN status message 4 config | 0 | enum |
| CC_CAN_STATUS_MSG_5 | can_status_msg_5 | int32_t | CAN status message 5 config | 0 | enum |
| CC_CAN_ID | can_id | int32_t | CAN bus node ID | 0 | id |
| CC_CAN_BAUD_SWITCH | can_baud_switch | int32_t | Enable CAN FD baud switch | 0 | bool |
| CC_USB_MODE | usb_mode | int32_t | USB mode (CDC/HID) | USB_MODE_CDC | enum |
| CC_SERIAL_LINK | serial_link | int32_t | Serial link type | SERIAL_LINK_USB | enum |

### 6.6 Power and Battery Settings

| cDefine | Field | Type | Description | Default | Unit |
| --- | --- | --- | --- | --- | --- |
| CC_BATT_TYPE | batt_type | int32_t | Battery type (LiPo/LiIon/LiFe) | BATT_TYPE_LIPO | enum |
| CC_BATT_CELLS | batt_cells | int32_t | Number of battery cells in series | 12 | cells |
| CC_BATT_CAPACITY | batt_capacity | float | Battery capacity | 5000.0 | mAh |
| CC_BATT_CURRENT_MAX | batt_current_max | float | Max battery discharge current | 80.0 | A |
| CC_BATT_CURRENT_MAX_CHARGE | batt_current_max_charge | float | Max battery charge current | -20.0 | A |
| CC_BATT_VIN_MIN | batt_voltage_min | float | Minimum per-cell voltage | 3.0 | V/cell |
| CC_BATT_VIN_MAX | batt_voltage_max | float | Maximum per-cell voltage | 4.2 | V/cell |
| CC_BATT_CUT_START | batt_cut_start | float | Battery cutoff start voltage | 3.2 | V/cell |
| CC_BATT_CUT_END | batt_cut_end | float | Battery cutoff end voltage | 3.0 | V/cell |
| CC_LED_MODE | led_mode | int32_t | LED indicator mode | LED_MODE_OFF | enum |
| CC_LED_BRIGHTNESS | led_brightness | float | LED brightness | 0.5 | ratio |


---

## 7. IMU_VALUES -- Inertial Measurement Unit Data

The `imu_values` structure contains orientation and motion data from an onboard IMU sensor (typically MPU9250, ICM-20948, or BMI160).

### 7.1 Structure Definition

```c
typedef struct {
    float roll;          // Roll angle [degrees]
    float pitch;         // Pitch angle [degrees]
    float yaw;           // Yaw / heading angle [degrees]
    float accX;          // X-axis acceleration [G]
    float accY;          // Y-axis acceleration [G]
    float accZ;          // Z-axis acceleration [G]
    float gyroX;         // X-axis angular velocity [deg/s]
    float gyroY;         // Y-axis angular velocity [deg/s]
    float gyroZ;         // Z-axis angular velocity [deg/s]
    float magX;          // X-axis magnetic field [uT]
    float magY;          // Y-axis magnetic field [uT]
    float magZ;          // Z-axis magnetic field [uT]
    float temp;          // IMU die temperature [C]
} imu_values;
```

### 7.2 Serialization Table

| Offset | Field | Wire Type | Bytes | Scale |
| --- | --- | --- | --- | --- |
| 0 | roll | int32_t | 4 | /1e3 |
| 4 | pitch | int32_t | 4 | /1e3 |
| 8 | yaw | int32_t | 4 | /1e3 |
| 12 | accX | int32_t | 4 | /1e3 |
| 16 | accY | int32_t | 4 | /1e3 |
| 20 | accZ | int32_t | 4 | /1e3 |
| 24 | gyroX | int32_t | 4 | /1e3 |
| 28 | gyroY | int32_t | 4 | /1e3 |
| 32 | gyroZ | int32_t | 4 | /1e3 |
| 36 | magX | int32_t | 4 | /1e3 |
| 40 | magY | int32_t | 4 | /1e3 |
| 44 | magZ | int32_t | 4 | /1e3 |
| 48 | temp | int32_t | 4 | /1e1 |

**Total IMU size:** 52 bytes (13 fields x 4 bytes)


---

## 8. Detection Result Structures

These structures are returned by COMM_SET_DETECT (command 23) with different detection sub-commands.

### 8.1 DETECT_MOTOR_PARAM

Returned after complete motor parameter detection:

```c
typedef struct {
    float current_resistance;   // Phase resistance R [Ohm]
    float current_inductance;   // Phase inductance L [H]
    float flux_linkage;         // Flux linkage [Wb]
    float observer_gain;        // Recommended observer gain [Hz]
    float observer_gain_slow;   // Slow observer gain [Hz]
    float encoder_offset;       // Encoder electrical offset [rad]
    float hall_table[6];        // Hall sensor transition angles [rad]
    float hall_res;             // Hall resolution [rad]
    int32_t hall_pole_pairs;    // Detected pole pairs
} detect_motor_param;
```

### 8.2 DETECT_MOTOR_R_L

Phase resistance and inductance only:

```c
typedef struct {
    float resistance;           // Phase resistance [Ohm]
    float inductance;           // Phase inductance [H]
    float resistance_2;         // Secondary phase resistance [Ohm]
    float inductance_2;         // Secondary phase inductance [H]
} detect_motor_r_l;
```

### 8.3 DETECT_MOTOR_FLUX_LINKAGE

```c
typedef struct {
    float flux_linkage;         // Flux linkage [Wb]
    float observer_gain;        // Observer gain [Hz]
    float observer_gain_slow;   // Slow observer gain [Hz]
    float observer_gain_fast;   // Fast observer gain [Hz]
    float current_avg;          // Average current during test [A]
    float rpm_avg;              // Average RPM during test
} detect_motor_flux_linkage;
```

### 8.4 DETECT_ENCODER

```c
typedef struct {
    float offset;               // Electrical zero offset [rad]
    float offset_err;           // Offset estimation error [rad]
    float ratio;                // Encoder to motor pole ratio
    float accuracy;             // Detection accuracy [%]
    int32_t hall_pole_pairs;    // Pole pairs from encoder data
} detect_encoder;
```

### 8.5 DETECT_HALL_FOC

```c
typedef struct {
    float hall_table[6];        // Hall transition electrical angles [rad]
    float hall_res;             // Hall resolution [rad]
    int32_t pole_pairs;         // Number of pole pairs
    float offset;               // Electrical offset [rad]
    float error;                // Detection error [rad]
} detect_hall_foc;
```

### 8.6 FW_RX_PARAMS

Returned by COMM_FW_VERSION (command 0):

```c
typedef struct {
    int32_t version_major;      // Major firmware version
    int32_t version_minor;      // Minor firmware version
    char hw_type[32];           // Hardware type string
    int32_t hw_ver;             // Hardware version
    int32_t uuid[4];            // MCU unique identifier
    int32_t fw_commit[8];       // Git commit hash (hex chars)
    int32_t build_date;         // Build date (Unix timestamp)
    int32_t num_motors;         // Number of supported motors
} fw_rx_params;
```


---

## 9. Decoded Input Structures

### 9.1 DECODED_PPM

```c
typedef struct {
    float pulse_length;         // Measured PPM pulse width [s]
    float value;                // Normalized value [-1.0 to 1.0]
    float slider_value;         // Normalized slider value [0.0 to 1.0]
    int32_t signal_present;     // Signal presence flag
} decoded_ppm;
```

### 9.2 DECODED_ADC

```c
typedef struct {
    float voltage_1;            // ADC channel 1 voltage [V]
    float voltage_2;            // ADC channel 2 voltage [V]
    float value_1;              // Normalized value 1 [-1.0 to 1.0]
    float value_2;              // Normalized value 2 [-1.0 to 1.0]
    float slider_value_1;       // Slider value 1 [0.0 to 1.0]
    float slider_value_2;       // Slider value 2 [0.0 to 1.0]
    int32_t signal_present;     // Signal presence flag
} decoded_adc;
```

### 9.3 DECODED_CHUK (Nunchuk)

```c
typedef struct {
    float joy_x;                // Joystick X axis value
    float joy_y;                // Joystick Y axis value
    float accX;                 // Nunchuk accelerometer X [G]
    float accY;                 // Nunchuk accelerometer Y [G]
    float accZ;                 // Nunchuk accelerometer Z [G]
    int32_t bt_c;               // Button C state
    int32_t bt_z;               // Button Z state
    int32_t signal_present;     // Signal presence flag
} decoded_chuk;
```


---

## 10. CAN Bus Communication Structures

### 10.1 CAN_STATUS_MSG_1

CAN ID base: 0x080 + vesc_id. Contains RPM and current.

```c
typedef struct {
    int32_t rpm;                // Motor RPM [1 RPM/LSB]
    float current;              // Motor current [A, /1e2]
    float duty;                 // Duty cycle [/1e3]
} can_status_msg_1;
```

**CAN payload:** Bytes 0-3: RPM (int32), Bytes 4-5: current (int16, scale 1e2), Bytes 6-7: duty (int16, scale 1e3)

### 10.2 CAN_STATUS_MSG_2

CAN ID base: 0x090 + vesc_id. Contains position and temperature.

```c
typedef struct {
    float position;             // Rotor position [deg, /1e6]
    float temp_mos;             // FET temperature [C, /1e1]
    float temp_motor;           // Motor temperature [C, /1e1]
    float current_in;           // Input current [A, /1e2]
    float pid_pos;              // PID position setpoint [deg, /1e6]
} can_status_msg_2;
```

### 10.3 CAN_STATUS_MSG_3

CAN ID base: 0x0A0 + vesc_id. Contains voltages and fault code.

```c
typedef struct {
    float v_in;                 // Input voltage [V, /1e1]
    float vd;                   // D-axis voltage [V, /1e3]
    float vq;                   // Q-axis voltage [V, /1e3]
    mc_fault_code fault_code;   // Fault code
    float temp_mos_1;           // MOS 1 temp [C, /1e1]
    float temp_mos_2;           // MOS 2 temp [C, /1e1]
    float temp_mos_3;           // MOS 3 temp [C, /1e1]
} can_status_msg_3;
```

### 10.4 CAN_STATUS_MSG_4

CAN ID base: 0x0B0 + vesc_id. Contains energy and tachometer.

```c
typedef struct {
    float amp_hours;            // Amp-hours consumed [/1e4]
    float amp_hours_charged;    // Amp-hours regenerated [/1e4]
    int32_t tachometer;         // Tachometer
    int32_t tachometer_abs;     // Absolute tachometer
} can_status_msg_4;
```

### 10.5 CAN_STATUS_MSG_5

CAN ID base: 0x0C0 + vesc_id. Contains additional telemetry.

```c
typedef struct {
    float watt_hours;           // Watt-hours consumed [/1e4]
    float watt_hours_charged;   // Watt-hours regenerated [/1e4]
    float temp_mos_1;           // MOS 1 temp [C, /1e1]
    float temp_mos_2;           // MOS 2 temp [C, /1e1]
    float temp_mos_3;           // MOS 3 temp [C, /1e1]
    float temp_motor;           // Motor temp [C, /1e1]
} can_status_msg_5;
```

### 10.6 CAN Packet Format

| Field | Size (bytes) | Description |
| --- | --- | --- |
| CAN ID | 4 (standard), 4 (extended) | 11-bit or 29-bit identifier |
| DLC | 1 | Data length code (0-8) |
| Data | 0-8 | Payload bytes |
| Timestamp (optional) | 4 | Hardware timestamp (not part of CAN frame) |

VESC uses 11-bit standard CAN identifiers. The CAN ID format is:

```
Bit 10-8: Message type (1=status1, 2=status2, 3=status3, 4=status4, 5=status5)
Bit 7-0:  VESC ID (node address)
Example: CAN ID 0x084 = Status message 1 for VESC ID 4
```


---

## 11. LOG_DATA Structures

VESC Tool supports various log data formats for real-time plotting and analysis.

### 11.1 LOG_DATA_MAIN

Primary log data structure containing all key motor parameters:

```c
typedef struct {
    mc_values* mc_vals;             // Motor values (all fields)
    imu_values* imu_vals;           // IMU values
    float phase_current_1;          // Phase A current [A]
    float phase_current_2;          // Phase B current [A]
    float phase_current_3;          // Phase C current [A]
    float vd_setpoint;              // D-axis voltage setpoint [V]
    float vq_setpoint;              // Q-axis voltage setpoint [V]
    float id_setpoint;              // D-axis current setpoint [A]
    float iq_setpoint;              // Q-axis current setpoint [A]
    float rpm_setpoint;             // RPM setpoint
    float position_setpoint;        // Position setpoint [deg]
} log_data_main;
```

### 11.2 LOG_DATA_SAMPLE

```c
typedef struct {
    double timestamp;               // Sample timestamp [s]
    float v_in;                     // Input voltage [V]
    float current_motor;            // Motor current [A]
    float rpm;                      // RPM
    float duty;                     // Duty cycle
    float position;                 // Position [deg]
    float temp_mos;                 // FET temp [C]
    float temp_motor;               // Motor temp [C]
    float id;                       // D-axis current [A]
    float iq;                       // Q-axis current [A]
    int32_t error;                  // Error code
} log_data_sample;
```

### 11.3 Log Data Serialization

Log data is typically stored in CSV or binary format. The binary log format uses:

| Field | Format | Bytes |
| --- | --- | --- |
| timestamp | double | 8 |
| v_in / current / rpm / duty / position | float x 5 | 20 |
| temp_mos / temp_motor / id / iq | float x 4 | 16 |
| error | int32_t | 4 |
| Total per sample |  | 48 |


---

## 12. Message Validation and Safety

### 12.1 Packet CRC32

VESC packets include an optional CRC32 checksum for integrity. The CRC32 polynomial is 0x04C11DB7 (standard Ethernet CRC-32).

```c
uint32_t crc32_calc(const uint8_t* data, uint32_t len) {
    uint32_t crc = 0xFFFFFFFF;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 1) {
                crc = (crc >> 1) ^ 0xEDB88320;
            } else {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}
```

### 12.2 Packet Structure

| Byte | Field | Description |
| --- | --- | --- |
| 0 | Start byte | 0x02 (short) or 0x03 (long) |
| 1-2 (short) or 1-4 (long) | Length | Payload length (exclusive) |
| Next | Command | COMM_* code byte |
| Next N | Payload | Serialized data |
| Last 2 (short) or 4 (long) | Checksum | CRC16 or CRC32 |

### 12.3 Validation Pattern

When receiving a packet, the host should:
1. Verify start byte (0x02 or 0x03)
2. Read length field and verify packet size
3. Extract payload and command byte
4. Compute CRC over [length, command, payload]
5. Compare computed CRC with received CRC
6. If valid, deserialize payload using VByteArray

### 12.4 Safe Deserialization Guidelines

- Always check buffer bounds before calling VByteArray pop functions
- Verify received data length matches expected structure size
- For variable-length structures, use length-prefixed fields
- On CRC failure, discard the entire packet
- Implement a timeout for multi-packet exchanges
- Validate enum values after deserialization to catch invalid data


---

## 13. Memory Layout Considerations

### 13.1 Compiler Packing and Alignment

VESC firmware is compiled with ARM GCC, which by default aligns struct members to their natural alignment boundaries. However, the wire protocol is packed with no padding. This means:

- **Struct definition order must match serialization order exactly**
- Fields are implicitly packed sequentially with no gaps
- The firmware serializes directly from struct fields in order
- Any change to struct layout breaks wire compatibility

### 13.2 Alignment Rules for ARM Cortex-M

| Type | Size (bytes) | Natural Alignment |
| --- | --- | --- |
| int8_t / uint8_t | 1 | 1-byte aligned |
| int16_t / uint16_t | 2 | 2-byte aligned |
| int32_t / uint32_t / float | 4 | 4-byte aligned |
| int64_t / uint64_t / double | 8 | 8-byte aligned (may be 4 on M4F) |
| struct | sum of fields | largest member alignment |

### 13.3 Recommended Packing Directives

```c
// Recommended for wire-protocol structs (ARM GCC)
typedef struct __attribute__((packed)) {
    int32_t field1;
    float field2;
    int16_t field3;
} packed_struct;
```

### 13.4 Endianness and Cross-Platform Considerations

Since VESC protocol uses little-endian encoding:
- **ARM Cortex-M (native):** No conversion needed
- **x86/x64 (native LE):** No conversion needed
- **ARM big-endian:** Byte swap all multi-byte fields
- **Network-byte-order systems:** Convert LE to native

Key sizes and ranges to remember:

| Wire Type | Range | Float Resolution at Scale 1e2 | Float Resolution at Scale 1e6 |
| --- | --- | --- | --- |
| int16_t (2 bytes) | -32768 to 32767 | +- 0.01 | +- 1e-6 |
| int32_t (4 bytes) | -2^31 to 2^31-1 | +- 0.01 | +- 1e-6 |
| int64_t (8 bytes) | -2^63 to 2^63-1 | +- 0.01 | +- 1e-6 |


---

## 14. C++ Wrapper Implementations

### 14.1 VBuffer C++ Wrapper

```c
class VBufferCPP {
public:
    VBufferCPP(uint8_t* buf, int32_t size)
        : buf_(buf), size_(size), pos_(0), len_(0) {}

    void appendInt8(int8_t val) {
        vbAppendInt8(&vb_, val);
    }
    void appendInt16(int16_t val) {
        vbAppendInt16(&vb_, val);
    }
    void appendInt32(int32_t val) {
        vbAppendInt32(&vb_, val);
    }
    void appendFloat32(float val, float scale) {
        vbAppendFloat32(&vb_, val, scale);
    }

    int8_t popInt8() { return vbPopFrontInt8(&vb_); }
    int16_t popInt16() { return vbPopFrontInt16(&vb_); }
    int32_t popInt32() { return vbPopFrontInt32(&vb_); }
    float popFloat32(float scale) { return vbPopFrontFloat32(&vb_, scale); }

    int32_t position() const { return pos_; }
    int32_t length() const { return len_; }
    void clear() { pos_ = 0; len_ = 0; }

private:
    uint8_t* buf_;
    int32_t size_;
    int32_t pos_;
    int32_t len_;
    VBuffer vb_;
};
```

### 14.2 C++ mc_values Serialization

```c
class MCValuesSerializer {
public:
    static std::vector<uint8_t> serialize(const mc_values& vals) {
        std::vector<uint8_t> buf(256);
        VBuffer vb;
        VBuffer_init(&vb, buf.data(), buf.size());

        vbAppendFloat32(&vb, vals.v_in, 1e1);
        vbAppendFloat32(&vb, vals.temp_mos, 1e1);
        vbAppendFloat32(&vb, vals.temp_mos_1, 1e1);
        vbAppendFloat32(&vb, vals.temp_mos_2, 1e1);
        vbAppendFloat32(&vb, vals.temp_mos_3, 1e1);
        vbAppendFloat32(&vb, vals.temp_motor, 1e1);
        vbAppendFloat32(&vb, vals.current_motor, 1e2);
        vbAppendFloat32(&vb, vals.current_in, 1e2);
        vbAppendFloat32(&vb, vals.id, 1e2);
        vbAppendFloat32(&vb, vals.iq, 1e2);
        vbAppendFloat32(&vb, vals.rpm, 1e0);
        vbAppendFloat32(&vb, vals.duty_now, 1e3);
        vbAppendFloat32(&vb, vals.amp_hours, 1e4);
        vbAppendFloat32(&vb, vals.amp_hours_charged, 1e4);
        vbAppendFloat32(&vb, vals.watt_hours, 1e4);
        vbAppendFloat32(&vb, vals.watt_hours_charged, 1e4);
        vbAppendInt32(&vb, vals.tachometer);
        vbAppendInt32(&vb, vals.tachometer_abs);
        vbAppendFloat32(&vb, vals.position, 1e6);
        vbAppendInt32(&vb, vals.fault_code);
        vbAppendInt32(&vb, vals.vesc_id);
        vbAppendFloat32(&vb, vals.vd, 1e3);
        vbAppendFloat32(&vb, vals.vq, 1e3);

        buf.resize(vb.len);
        return buf;
    }

    static mc_values deserialize(const uint8_t* data, int32_t len) {
        mc_values vals = {0};
        VBuffer vb;
        VBuffer_init(&vb, const_cast<uint8_t*>(data), len);
        vb.len = len;

        vals.v_in = vbPopFrontFloat32(&vb, 1e1);
        vals.temp_mos = vbPopFrontFloat32(&vb, 1e1);
        vals.temp_mos_1 = vbPopFrontFloat32(&vb, 1e1);
        vals.temp_mos_2 = vbPopFrontFloat32(&vb, 1e1);
        vals.temp_mos_3 = vbPopFrontFloat32(&vb, 1e1);
        vals.temp_motor = vbPopFrontFloat32(&vb, 1e1);
        vals.current_motor = vbPopFrontFloat32(&vb, 1e2);
        vals.current_in = vbPopFrontFloat32(&vb, 1e2);
        vals.id = vbPopFrontFloat32(&vb, 1e2);
        vals.iq = vbPopFrontFloat32(&vb, 1e2);
        vals.rpm = vbPopFrontFloat32(&vb, 1e0);
        vals.duty_now = vbPopFrontFloat32(&vb, 1e3);
        vals.amp_hours = vbPopFrontFloat32(&vb, 1e4);
        vals.amp_hours_charged = vbPopFrontFloat32(&vb, 1e4);
        vals.watt_hours = vbPopFrontFloat32(&vb, 1e4);
        vals.watt_hours_charged = vbPopFrontFloat32(&vb, 1e4);
        vals.tachometer = vbPopFrontInt32(&vb);
        vals.tachometer_abs = vbPopFrontInt32(&vb);
        vals.position = vbPopFrontFloat32(&vb, 1e6);
        vals.fault_code = (mc_fault_code)vbPopFrontInt32(&vb);
        vals.vesc_id = vbPopFrontInt32(&vb);
        vals.vd = vbPopFrontFloat32(&vb, 1e3);
        vals.vq = vbPopFrontFloat32(&vb, 1e3);

        return vals;
    }
};
```

### 14.3 C++ CAN Message Wrapper

```c
struct CANStatusMsg1 {
    int32_t rpm;
    float current;
    float duty;

    static CANStatusMsg1 decode(const uint8_t* data, int32_t len) {
        CANStatusMsg1 msg;
        VBuffer vb;
        VBuffer_init(&vb, const_cast<uint8_t*>(data), len);
        vb.len = len;
        msg.rpm = vbPopFrontInt32(&vb);
        msg.current = vbPopFrontFloat16(&vb, 1e2);
        msg.duty = vbPopFrontFloat16(&vb, 1e3);
        return msg;
    }
};
```


---

## 15. Python Serialization Reference

### 15.1 Python struct Format Strings

Python's `struct` module can be used to pack and unpack VESC structures. The format string prefix `<` indicates little-endian byte order.

| Structure | Format String | Size (bytes) |
| --- | --- | --- |
| mc_values (base) | '<' + 'i'*23 | 92 |
| mc_values (extended) | '<' + 'i'*36 | 144 |
| imu_values | '<' + 'i'*13 | 52 |
| detect_motor_param | '<' + 'i' + 'f'*7 + 'i' | 36 |
| detect_motor_r_l | '<' + 'f'*4 | 16 |
| detect_motor_flux_linkage | '<' + 'f'*6 | 24 |
| detect_encoder | '<' + 'f'*4 + 'i' | 20 |
| detect_hall_foc | '<' + 'f'*8 + 'i' | 36 |
| decoded_ppm | '<' + 'f'*3 + 'i' | 16 |
| decoded_adc | '<' + 'f'*6 + 'i' | 28 |
| decoded_chuk | '<' + 'f'*5 + 'i'*3 | 32 |
| CAN status msg 1 | '<' + 'i' + 'h' + 'h' | 8 |
| CAN status msg 2 | '<' + 'i' + 'h'*4 | 12 |
| CAN status msg 3 | '<' + 'i'*2 + 'h'*3 | 14 |
| CAN status msg 4 | '<' + 'i'*4 | 16 |
| CAN status msg 5 | '<' + 'i'*6 | 24 |

### 15.2 Python VByteArray Implementation

```python
import struct

class VByteArray:
    """Pure Python implementation of VESC VByteArray."""
    def __init__(self, data=None):
        if data is not None:
            self.data = bytearray(data)
            self.pos = 0
        else:
            self.data = bytearray()
            self.pos = 0

    # --- Appenders ---
    def append_int8(self, val):
        self.data.extend(struct.pack('<b', val))
    def append_int16(self, val):
        self.data.extend(struct.pack('<h', val))
    def append_int32(self, val):
        self.data.extend(struct.pack('<i', val))
    def append_int64(self, val):
        self.data.extend(struct.pack('<q', val))
    def append_uint8(self, val):
        self.data.extend(struct.pack('<B', val))
    def append_uint16(self, val):
        self.data.extend(struct.pack('<H', val))
    def append_uint32(self, val):
        self.data.extend(struct.pack('<I', val))

    def append_float32(self, val, scale):
        self.append_int32(int(val * scale))
    def append_float16(self, val, scale):
        self.append_int16(int(val * scale))
    def append_double64(self, val, scale):
        self.append_int64(int(val * scale))

    def append_string(self, s):
        self.data.extend(s.encode('utf-8'))
        self.data.append(0)  # null terminator

    # --- Poppers ---
    def _ensure(self, n):
        if self.pos + n > len(self.data):
            raise ValueError(f'Buffer underflow: need {n}, have {len(self.data) - self.pos}')

    def pop_int8(self):
        self._ensure(1)
        val = struct.unpack_from('<b', self.data, self.pos)[0]
        self.pos += 1
        return val
    def pop_int16(self):
        self._ensure(2)
        val = struct.unpack_from('<h', self.data, self.pos)[0]
        self.pos += 2
        return val
    def pop_int32(self):
        self._ensure(4)
        val = struct.unpack_from('<i', self.data, self.pos)[0]
        self.pos += 4
        return val
    def pop_int64(self):
        self._ensure(8)
        val = struct.unpack_from('<q', self.data, self.pos)[0]
        self.pos += 8
        return val
    def pop_float32(self, scale):
        return self.pop_int32() / scale
    def pop_float16(self, scale):
        return self.pop_int16() / scale
    def pop_string(self):
        end = self.data.find(0, self.pos)
        if end < 0:
            raise ValueError('No null terminator found')
        s = self.data[self.pos:end].decode('utf-8')
        self.pos = end + 1
        return s
```

### 15.3 Python CAN Message Decoding

```python
def decode_can_status_1(data: bytes) -> dict:
    """Decode CAN status message 1 (CAN ID 0x080 + id)."""
    if len(data) < 8:
        raise ValueError('Status msg 1 requires 8 bytes')
    rpm = struct.unpack_from('<i', data, 0)[0]
    current = struct.unpack_from('<h', data, 4)[0] / 100.0
    duty = struct.unpack_from('<h', data, 6)[0] / 1000.0
    return {'rpm': rpm, 'current_motor': current, 'duty_now': duty}

def decode_can_status_2(data: bytes) -> dict:
    if len(data) < 12:
        raise ValueError('Status msg 2 requires 12 bytes')
    position = struct.unpack_from('<i', data, 0)[0] / 1000000.0
    temp_mos = struct.unpack_from('<h', data, 4)[0] / 10.0
    temp_motor = struct.unpack_from('<h', data, 6)[0] / 10.0
    current_in = struct.unpack_from('<h', data, 8)[0] / 100.0
    pid_pos = struct.unpack_from('<h', data, 10)[0] / 1000000.0
    return {'position': position, 'temp_mos': temp_mos,
            'temp_motor': temp_motor, 'current_in': current_in}

def decode_can_status_3(data: bytes) -> dict:
    if len(data) < 14:
        raise ValueError('Status msg 3 requires 14 bytes')
    v_in = struct.unpack_from('<i', data, 0)[0] / 10.0
    vd = struct.unpack_from('<h', data, 4)[0] / 1000.0
    vq = struct.unpack_from('<h', data, 6)[0] / 1000.0
    fault = struct.unpack_from('<h', data, 8)[0]
    temp_1 = struct.unpack_from('<h', data, 10)[0] / 10.0
    temp_2 = struct.unpack_from('<h', data, 12)[0] / 10.0
    return {'v_in': v_in, 'vd': vd, 'vq': vq, 'fault_code': fault,
            'temp_mos_1': temp_1, 'temp_mos_2': temp_2}

def decode_can_status_4(data: bytes) -> dict:
    if len(data) < 16:
        raise ValueError('Status msg 4 requires 16 bytes')
    ah = struct.unpack_from('<i', data, 0)[0] / 10000.0
    ah_charged = struct.unpack_from('<i', data, 4)[0] / 10000.0
    tacho = struct.unpack_from('<i', data, 8)[0]
    tacho_abs = struct.unpack_from('<i', data, 12)[0]
    return {'amp_hours': ah, 'amp_hours_charged': ah_charged,
            'tachometer': tacho, 'tachometer_abs': tacho_abs}

def decode_can_status_5(data: bytes) -> dict:
    if len(data) < 24:
        raise ValueError('Status msg 5 requires 24 bytes')
    wh = struct.unpack_from('<i', data, 0)[0] / 10000.0
    wh_charged = struct.unpack_from('<i', data, 4)[0] / 10000.0
    t1 = struct.unpack_from('<i', data, 8)[0] / 10.0
    t2 = struct.unpack_from('<i', data, 12)[0] / 10.0
    t3 = struct.unpack_from('<i', data, 16)[0] / 10.0
    tm = struct.unpack_from('<i', data, 20)[0] / 10.0
    return {'watt_hours': wh, 'watt_hours_charged': wh_charged,
            'temp_mos_1': t1, 'temp_mos_2': t2, 'temp_mos_3': t3,
            'temp_motor': tm}
```


---

## 16. Complete Serialization Tables

This section provides byte-level serialization maps for every major structure.

### 16.1 mc_values -- Byte Map (92-byte base)

| Byte Range | Field | Serialization | Conversion |
| --- | --- | --- | --- |
| 0-3 | v_in | vbAppendFloat32(vb, val, 1e1) | float = int32 / 10.0 |
| 4-7 | temp_mos | vbAppendFloat32(vb, val, 1e1) | float = int32 / 10.0 |
| 8-11 | temp_mos_1 | vbAppendFloat32(vb, val, 1e1) | float = int32 / 10.0 |
| 12-15 | temp_mos_2 | vbAppendFloat32(vb, val, 1e1) | float = int32 / 10.0 |
| 16-19 | temp_mos_3 | vbAppendFloat32(vb, val, 1e1) | float = int32 / 10.0 |
| 20-23 | temp_motor | vbAppendFloat32(vb, val, 1e1) | float = int32 / 10.0 |
| 24-27 | current_motor | vbAppendFloat32(vb, val, 1e2) | float = int32 / 100.0 |
| 28-31 | current_in | vbAppendFloat32(vb, val, 1e2) | float = int32 / 100.0 |
| 32-35 | id | vbAppendFloat32(vb, val, 1e2) | float = int32 / 100.0 |
| 36-39 | iq | vbAppendFloat32(vb, val, 1e2) | float = int32 / 100.0 |
| 40-43 | rpm | vbAppendFloat32(vb, val, 1e0) | float = int32 (no scale) |
| 44-47 | duty_now | vbAppendFloat32(vb, val, 1e3) | float = int32 / 1000.0 |
| 48-51 | amp_hours | vbAppendFloat32(vb, val, 1e4) | float = int32 / 10000.0 |
| 52-55 | amp_hours_charged | vbAppendFloat32(vb, val, 1e4) | float = int32 / 10000.0 |
| 56-59 | watt_hours | vbAppendFloat32(vb, val, 1e4) | float = int32 / 10000.0 |
| 60-63 | watt_hours_charged | vbAppendFloat32(vb, val, 1e4) | float = int32 / 10000.0 |
| 64-67 | tachometer | vbAppendInt32(vb, val) | int32_t direct |
| 68-71 | tachometer_abs | vbAppendInt32(vb, val) | int32_t direct |
| 72-75 | position | vbAppendFloat32(vb, val, 1e6) | float = int32 / 1000000.0 |
| 76-79 | fault_code | vbAppendInt32(vb, val) | int32_t direct (enum) |
| 80-83 | vesc_id | vbAppendInt32(vb, val) | int32_t direct |
| 84-87 | vd | vbAppendFloat32(vb, val, 1e3) | float = int32 / 1000.0 |
| 88-91 | vq | vbAppendFloat32(vb, val, 1e3) | float = int32 / 1000.0 |

### 16.2 mc_values Extended -- Byte Map (144 bytes total)

| Byte Range | Field | Scale |
| --- | --- | --- |
| 92-95 | temp_mos_4 | /1e1 |
| 96-99 | temp_mos_5 | /1e1 |
| 100-103 | temp_mos_6 | /1e1 |
| 104-107 | total_current | /1e2 |
| 108-111 | ah_tot | /1e4 |
| 112-115 | wh_tot | /1e4 |
| 116-119 | temp_mos_1_latched | /1e1 |
| 120-123 | temp_mos_2_latched | /1e1 |
| 124-127 | temp_mos_3_latched | /1e1 |
| 128-131 | temp_mos_4_latched | /1e1 |
| 132-135 | temp_mos_5_latched | /1e1 |
| 136-139 | temp_mos_6_latched | /1e1 |
| 140-143 | temp_motor_latched | /1e1 |

### 16.3 imu_values -- Byte Map

| Byte Range | Field | Scale |
| --- | --- | --- |
| 0-3 | roll | /1e3 |
| 4-7 | pitch | /1e3 |
| 8-11 | yaw | /1e3 |
| 12-15 | accX | /1e3 |
| 16-19 | accY | /1e3 |
| 20-23 | accZ | /1e3 |
| 24-27 | gyroX | /1e3 |
| 28-31 | gyroY | /1e3 |
| 32-35 | gyroZ | /1e3 |
| 36-39 | magX | /1e3 |
| 40-43 | magY | /1e3 |
| 44-47 | magZ | /1e3 |
| 48-51 | temp | /1e1 |

### 16.4 CAN Status Messages -- Byte Maps

#### CAN Status 1 (CAN ID 0x080 + id, 8 bytes)

| Byte | Field | Type | Scale |
| --- | --- | --- | --- |
| 0-3 | RPM | int32_t | 1 |
| 4-5 | Current | int16_t | /1e2 |
| 6-7 | Duty | int16_t | /1e3 |

#### CAN Status 2 (CAN ID 0x090 + id, 12 bytes)

| Byte | Field | Type | Scale |
| --- | --- | --- | --- |
| 0-3 | Position | int32_t | /1e6 |
| 4-5 | Temp MOS | int16_t | /1e1 |
| 6-7 | Temp Motor | int16_t | /1e1 |
| 8-9 | Current In | int16_t | /1e2 |
| 10-11 | PID Position | int16_t | /1e6 |

#### CAN Status 3 (CAN ID 0x0A0 + id, 14 bytes)

| Byte | Field | Type | Scale |
| --- | --- | --- | --- |
| 0-3 | V_in | int32_t | /1e1 |
| 4-5 | Vd | int16_t | /1e3 |
| 6-7 | Vq | int16_t | /1e3 |
| 8-9 | Fault Code | int16_t | 1 |
| 10-11 | Temp MOS 1 | int16_t | /1e1 |
| 12-13 | Temp MOS 2 | int16_t | /1e1 |

#### CAN Status 4 (CAN ID 0x0B0 + id, 16 bytes)

| Byte | Field | Type | Scale |
| --- | --- | --- | --- |
| 0-3 | Amp Hours | int32_t | /1e4 |
| 4-7 | Amp Hours Charged | int32_t | /1e4 |
| 8-11 | Tachometer | int32_t | 1 |
| 12-15 | Tachometer Abs | int32_t | 1 |

#### CAN Status 5 (CAN ID 0x0C0 + id, 24 bytes)

| Byte | Field | Type | Scale |
| --- | --- | --- | --- |
| 0-3 | Watt Hours | int32_t | /1e4 |
| 4-7 | Watt Hours Charged | int32_t | /1e4 |
| 8-11 | Temp MOS 1 | int32_t | /1e1 |
| 12-15 | Temp MOS 2 | int32_t | /1e1 |
| 16-19 | Temp MOS 3 | int32_t | /1e1 |
| 20-23 | Temp Motor | int32_t | /1e1 |

### 16.5 MCCONF Serialization Order

The MCCONF structure is serialized in the following field order. Each float field uses `vbAppendFloat32` and each int32_t field uses `vbAppendInt32`.

**Section order:**
1. PWM mode, commutation mode, pwm frequency, dead time
2. Min duty, max duty, duty ramp
3. Current limits (l_current_max, l_current_min, l_in_current_max, l_in_current_min)
4. Absolute current max, current offset, current offset 2, current offset 3
5. Voltage limits (l_voltage_min, l_voltage_max, l_voltage_brake_min, l_voltage_brake_max)
6. RPM limits (l_rpm_max, l_rpm_min)
7. Temperature limits (l_temp_fet_limit, l_temp_fet_start, l_temp_fet_end)
8. Motor temperature limits (l_temp_motor_limit, l_temp_motor_start, l_temp_motor_end)
9. FOC current Kp/Ki for D and Q axes
10. FOC observer gain, flux linkage
11. Sensor mode, hall settings, encoder settings
12. Speed PID Kp, Ki, Kd and limits
13. Position PID Kp, Ki, Kd and limits
14. Sensorless startup settings
15. Motor type, pole pairs, resistance, inductance
16. Driver IC protection settings

### 16.6 APPCONF Serialization Order

1. General app settings (app_control_mode, app_to_use, safety_timeout)
2. PPM settings (pulse min/max/neutral, deadband, control mode)
3. ADC settings (min/max/neutral for channels 1 and 2)
4. NRF settings (base address, channel, baud, power)
5. Nunchuk settings (mode, control mode, ramps)
6. Communication settings (baud, CAN baud, CAN status rate)
7. Battery settings (type, cells, capacity, voltage limits)
8. LED settings

### 16.7 Structure Size Summary

| Structure | Base Size (bytes) | Extended Size (bytes) | Wire Format |
| --- | --- | --- | --- |
| mc_values | 92 | 144 | 23-36 x int32_t |
| imu_values | 52 | N/A | 13 x int32_t |
| mc_configuration | ~400+ | N/A | Mixed int32/float |
| app_configuration | ~200+ | N/A | Mixed int32/float |
| fw_rx_params | ~64 | N/A | Mixed |
| detect_motor_param | 36+ | N/A | Mixed |
| detect_motor_r_l | 16 | N/A | 4 x float |
| detect_motor_flux_linkage | 24 | N/A | 6 x float |
| detect_encoder | 20 | N/A | Mixed |
| detect_hall_foc | 36 | N/A | Mixed |
| decoded_ppm | 16 | N/A | Mixed |
| decoded_adc | 28 | N/A | Mixed |
| decoded_chuk | 32 | N/A | Mixed |
| CAN status 1 | 8 | N/A | int32 + 2x int16 |
| CAN status 2 | 12 | N/A | int32 + 4x int16 |
| CAN status 3 | 14 | N/A | int32 + 5x int16 |
| CAN status 4 | 16 | N/A | 4x int32 |
| CAN status 5 | 24 | N/A | 6x int32 |

### 16.8 Common Serialization Pitfalls

1. **Scale factor mismatch:** Using the wrong scale factor during deserialization produces garbage values. Always verify scale factors against the firmware source.
2. **Field order mismatch:** The wire order must exactly match the struct member order. Reordering fields breaks compatibility.
3. **Enum size assumption:** Enums on the wire are always 4 bytes (int32_t), even if the C enum compresses to a smaller size.
4. **Packed vs aligned:** The wire protocol has no padding. C structs may have padding between members. Always use __attribute__((packed)) or serialize member-by-member.
5. **Extended fields:** Reading extended mc_values from an older firmware returns fewer bytes. Always check received length and handle gracefully.
6. **Integer overflow:** Scaled values can overflow int32_t. For example, position at scale /1e6: max position ~2147 degrees before overflow. Use appropriate scale factors.
7. **Sign extension:** Deserializing int16_t to int32_t requires sign extension. Python's struct module handles this automatically with 'h' format.
8. **Buffer sizing:** Allocate sufficient buffer space before serialization. mc_values requires at least 144 bytes, MCCONF requires 512+ bytes.

### 16.9 Debugging Serialization

```python
def hex_dump(data: bytes, label: str = "") -> None:
    """Print a hex dump of serialized data for debugging."""
    print(f"=== {label} ({len(data)} bytes) ===")
    for i in range(0, len(data), 16):
        hex_str = ' '.join(f'{b:02x}' for b in data[i:i+16])
        ascii_str = ''.join(chr(b) if 32 <= b < 127 else '.' for b in data[i:i+16])
        print(f"{i:04x}: {hex_str:<48} {ascii_str}")

def verify_mc_values(data: bytes) -> bool:
    """Verify mc_values data looks plausible."""
    if len(data) < 92:
        return False
    vals = unpack_mc_values(data)
    # Plausibility checks
    if vals['v_in'] < 0 or vals['v_in'] > 100:
        return False  # unlikely voltage
    if abs(vals['rpm']) > 200000:
        return False  # unlikely RPM
    if abs(vals['tachometer']) > 1000000000:
        return False  # unlikely tachometer
    return True
```

---

## Appendix A: Revision History

| Version | Date | Author | Changes |
| --- | --- | --- | --- |
| 1.0 | 2026-07-15 | VESC Reference | Initial comprehensive document |

## Appendix B: Related Documents

- VESC Protocol Specification (COMM_* codes)
- VESC CAN Bus Protocol
- VESC Tool Source Code (datatypes.cpp, commands.cpp)
- VESC Firmware Source Code (mc_interface.c, app.c)
- VESC Packet Format Specification

## Appendix C: License and Attribution

This document is based on the open-source VESC project by Benjamin Vedder. All structure definitions and protocol specifications are derived from the VESC firmware and VESC Tool source code, available at https://github.com/vedderb.

VESC is open hardware and open firmware. Protocol specifications are maintained by the community.

