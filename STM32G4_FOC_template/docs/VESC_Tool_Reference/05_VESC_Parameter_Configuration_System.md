# VESC Parameter Configuration System

## Table of Contents

1. [Configuration Architecture Overview](#1-configuration-architecture-overview)
2. [XML Parameter Definition System](#2-xml-parameter-definition-system)
3. [Parameter Types Detailed Reference](#3-parameter-types-detailed-reference)
4. [Version Management](#4-version-management)
5. [Binary Serialization](#5-binary-serialization)
6. [Configuration Commands](#6-configuration-commands)
7. [ConfigParams Class Deep Dive](#7-configparams-class-deep-dive)
8. [ParamEdit Widget System](#8-paramedit-widget-system)
9. [Configuration File I/O](#9-configuration-file-io)
10. [Complete MCCONF Parameter Reference](#10-complete-mcconf-parameter-reference)
11. [Complete APPCONF Parameter Reference](#11-complete-appconf-parameter-reference)
12. [How to Design Your Own Config System](#12-how-to-design-your-own-config-system)

---

## 1. Configuration Architecture Overview

The VESC parameter configuration system is a comprehensive framework for defining, storing, transmitting, and editing motor controller and application parameters. It spans three major firmware structures, a companion XML-based code generation toolchain, and a rich Qt-based GUI layer in VESC Tool.

### 1.1 MCCONF vs APPCONF vs INFO Configs

The VESC firmware defines three top-level configuration structures, each with distinct responsibilities and lifecycles:

| Structure | C Type | Purpose | Persistence |
|-----------|--------|---------|-------------|
| **MCCONF** | `mc_configuration` | Motor control parameters (current loops, PIDs, limits, sensor config) | Stored in flash, loaded at boot |
| **APPCONF** | `app_configuration` | Application-layer settings (PPM, ADC, NRF, UART, CAN, etc.) | Stored in flash, loaded at boot |
| **INFO** | `config_info` | Inferred/advisory values (FW version, UUID, calibration state) | Not stored -- computed at runtime |

The MCCONF and APPCONF structures are serialized to a binary format for transmission over communication protocols (UART, USB, CAN) and stored persistently in the firmware's flash memory. The INFO structure is read-only and generated on the fly by the firmware in response to a `COMM_GET_CONFIG_INFO` request.

**Code Location (firmware):**
- `conf/general.h` -- Top-level includes and version definitions
- `conf/mc_configuration.h` -- `mc_configuration` struct definition
- `conf/app_configuration.h` -- `app_configuration` struct definition
- `conf/config_info.h` -- `config_info` struct definition

**Code Location (VESC Tool):**
- `configparams.h` / `configparams.cpp` -- `ConfigParams` class
- `pages/paramedit.h` / `pages/paramedit.cpp` -- ParamEdit widget hierarchy
- `utility/xmlparamsbuilder.h` -- XML parsing helper

### 1.2 Configuration Lifecycle

The lifecycle of a configuration follows this sequence:

```
Reader/Importer -> Editor/Modifier -> Validator -> Writer/Exporter -> Backup
```

**Step 1: Read**
- At boot, the firmware reads the stored configuration from flash memory using `storage_read_config()`.
- In VESC Tool, configurations arrive via USB/UART using the `COMM_GET_MCCONF` or `COMM_GET_APPCONF` commands. The raw binary packet is deserialized into the `ConfigParams` object.

**Step 2: Edit**
- The user interacts with the VESC Tool GUI, which exposes each parameter through a ParamEdit widget (spin box, combo box, check box, etc.).
- Each change triggers a `ParamEdit::valueChanged()` signal, which propagates to the `ConfigParams` object, updating its internal parameter map.

**Step 3: Validate**
- Range validation is performed by the ParamEdit widgets based on min/max metadata from the XML.
- Cross-parameter validation (e.g., current limit vs. absolute maximum) can be implemented in the firmware's `validate_mc_configuration()` function or in the VESC Tool's `ConfigParams::validate()` method.

**Step 4: Write**
- The modified configuration is serialized to binary using `COMM_SET_MCCONF` / `COMM_SET_APPCONF`.
- The firmware receives the packet, deserializes it, and optionally writes it to flash via `storage_store_config()`.
- A reboot is typically required for some parameters to take effect.

**Step 5: Backup**
- VESC Tool can export configurations to XML files for sharing and backup.
- The firmware maintains a backup slot in flash to recover from corrupt configurations.

### 1.3 Memory Management on Firmware Side (Mempools)

The VESC firmware uses a lightweight memory pool (`mempool`) system to manage dynamically allocated objects that must not be freed during normal operation. This is particularly relevant for configuration objects that need to survive across different parts of the firmware lifecycle.

```c
// mempool.h (simplified)
typedef struct {
    void *mem;
    int size;
    int used;
} mempool_t;

void mempool_init(mempool_t *pool, void *mem, int size);
void *mempool_alloc(mempool_t *pool, int size);
void mempool_free_all(mempool_t *pool);
```

The pattern for configuration allocation:

```c
// Static storage for the configuration
static uint8_t mc_config_storage[sizeof(mc_configuration)];
static mempool_t mc_config_pool;

void init_configuration(void) {
    mempool_init(&mc_config_pool, mc_config_storage, sizeof(mc_config_storage));
    mc_configuration *conf = (mc_configuration *)mempool_alloc(&mc_config_pool, sizeof(mc_configuration));

    if (storage_read_config(CONF_MCCONF, conf) == ERR_OK) {
        // Configuration loaded successfully from flash
    } else {
        // Flash read failed; load defaults
        mc_interface_set_defaults(conf);
    }
}
```

This approach avoids heap fragmentation and ensures that configuration pointers remain valid for the entire lifetime of the firmware without requiring manual free operations.

## 2. XML Parameter Definition System

The heart of VESC's parameter system is an XML-based metadata format that defines every parameter in `mc_configuration` and `app_configuration`. The XML files serve a dual purpose:

1. **Code Generation:** A Python script parses the XML and generates C++ source code (via `confgenerator`) that is compiled into VESC Tool.
2. **Runtime Metadata:** VESC Tool uses the generated code to populate the GUI, handle serialization, and perform validation.

### 2.1 Complete XML Schema Specification

The XML schema defines a hierarchical structure of configuration parameters using a well-defined set of elements and attributes.

**Schema Overview (DTD-style):**

```xml
<!-- Root elements -->
<!ELEMENT vescConfig (configGroup+)>

<!-- Configuration group (maps to firmware struct) -->
<!ELEMENT configGroup
    (longName, description, cDefine, transmittable?, serialization?, signature?, params?, (
        group+
    ))>
<!ATTLIST configGroup
    name CDATA #REQUIRED
    type (main|motor) "main">

<!-- Parameter group (organizational grouping in GUI) -->
<!ELEMENT group
    (longName, description, cDefine?, transmittable?, params?, (
        param | group
    )*)>
<!ATTLIST group name CDATA #REQUIRED>

<!-- Individual parameter definition -->
<!ELEMENT param
    (longName, description, cDefine?, type, min?, max?, step?, scale?, unit?,
     default?, transmitterId?, receiverId?, transmittable?, mode?)>
<!ATTLIST param
    name CDATA #REQUIRED
    id CDATA #IMPLIED>

<!-- Element content models -->
<!ELEMENT longName (#PCDATA)>
<!ELEMENT description (#PCDATA)>
<!ELEMENT cDefine (#PCDATA)>
<!ELEMENT type (#PCDATA)>
<!ELEMENT min (#PCDATA)>
<!ELEMENT max (#PCDATA)>
<!ELEMENT step (#PCDATA)>
<!ELEMENT scale (#PCDATA)>
<!ELEMENT unit (#PCDATA)>
<!ELEMENT default (#PCDATA)>
<!ELEMENT transmittable (#PCDATA)>
<!ELEMENT transmitterId (#PCDATA)>
<!ELEMENT receiverId (#PCDATA)>
<!ELEMENT signature (#PCDATA)>
<!ELEMENT serialization (#PCDATA)>
<!ELEMENT mode (#PCDATA)>
```

### 2.2 Annotated Example: parameters_mcconf.xml

Below is a complete, annotated example of a `parameters_mcconf.xml` file showing the full range of parameter types and organizational features.

```xml
<?xml version="1.0" encoding="utf-8"?>
<!--
  parameters_mcconf.xml
  Defines all parameters for mc_configuration struct.
  This file is processed by confgenerator.py to produce C++ VESC Tool code.
-->
<vescConfig name="MCCONF">

    <!--
    ================================================================
    configGroup: The top-level grouping in the firmware C struct.
    The "name" attribute matches the C struct field name in
    mc_configuration.h.
    ================================================================
    -->
    <configGroup name="motor_type">
        <longName>Motor Type</longName>
        <description>Selection of motor type and control mode.</description>
        <cDefine>MCCONF_MOTOR_TYPE</cDefine>
        <transmittable>true</transmittable>

        <param name="motor_type">
            <longName>Motor Type</longName>
            <description>Type of motor being used.</description>
            <type>CFG_T_ENUM</type>
            <min>0</min>
            <max>3</max>
            <!-- Enum options are defined in the C++ side via addOption() -->
            <default>0</default>
        </param>
    </configGroup>

    <!--
    ================================================================
    configGroup: FOC Current Controller
    ================================================================
    -->
    <configGroup name="foc">
        <longName>FOC Current Controller</longName>
        <description>Field-oriented control current loop parameters.</description>
        <cDefine>MCCONF_FOC</cDefine>
        <transmittable>true</transmittable>

        <!-- Floating-point parameter: Current Kp -->
        <param name="foc_current_kp">
            <longName>Current Kp</longName>
            <description>Proportional gain for the FOC current controller. Higher values give faster response but may cause instability.</description>
            <type>CFG_T_DOUBLE</type>
            <min>0.0</min>
            <max>1.0</max>
            <step>0.001</step>
            <scale>1</scale>
            <unit>A</unit>
            <default>0.05</default>
        </param>

        <!-- Floating-point parameter: Current Ki -->
        <param name="foc_current_ki">
            <longName>Current Ki</longName>
            <description>Integral gain for the FOC current controller.</description>
            <type>CFG_T_DOUBLE</type>
            <min>0.0</min>
            <max>1.0</max>
            <step>0.001</step>
            <scale>1</scale>
            <default>0.1</default>
        </param>

        <!-- Floating-point parameter: Observer Gain -->
        <param name="foc_observer_gain">
            <longName>Observer Gain</longName>
            <description>Gain for the flux observer.</description>
            <type>CFG_T_DOUBLE</type>
            <min>0.0</min>
            <max>10.0</max>
            <step>0.01</step>
            <scale>1</scale>
            <default>0.5</default>
        </param>
    </configGroup>

    <!--
    ================================================================
    configGroup: Speed PID
    ================================================================
    -->
    <configGroup name="speed_pid">
        <longName>Speed PID Controller</longName>
        <description>PID parameters for speed control loop.</description>
        <cDefine>MCCONF_SPEED_PID</cDefine>
        <transmittable>true</transmittable>

        <param name="pid_speed_kp">
            <longName>Speed PID Kp</longName>
            <description>Proportional gain for speed controller.</description>
            <type>CFG_T_DOUBLE</type>
            <min>0.0</min>
            <max>500.0</max>
            <step>0.1</step>
            <scale>1</scale>
            <default>5.0</default>
        </param>

        <param name="pid_speed_ki">
            <longName>Speed PID Ki</longName>
            <description>Integral gain for speed controller.</description>
            <type>CFG_T_DOUBLE</type>
            <min>0.0</min>
            <max>500.0</max>
            <step>0.1</step>
            <scale>1</scale>
            <default>0.5</default>
        </param>

        <param name="pid_speed_kd">
            <longName>Speed PID Kd</longName>
            <description>Derivative gain for speed controller.</description>
            <type>CFG_T_DOUBLE</type>
            <min>0.0</min>
            <max>100.0</max>
            <step>0.01</step>
            <scale>1</scale>
            <default>0.0</default>
        </param>
    </configGroup>

    <!--
    ================================================================
    configGroup: Position PID
    ================================================================
    -->
    <configGroup name="pos_pid">
        <longName>Position PID Controller</longName>
        <description>PID parameters for position control loop.</description>
        <cDefine>MCCONF_POS_PID</cDefine>
        <transmittable>true</transmittable>

        <param name="pid_pos_kp">
            <longName>Position PID Kp</longName>
            <description>Proportional gain for position controller.</description>
            <type>CFG_T_DOUBLE</type>
            <min>0.0</min>
            <max>500.0</max>
            <step>0.1</step>
            <scale>1</scale>
            <default>20.0</default>
        </param>

        <param name="pid_pos_ki">
            <longName>Position PID Ki</longName>
            <description>Integral gain for position controller.</description>
            <type>CFG_T_DOUBLE</type>
            <min>0.0</min>
            <max>500.0</max>
            <step>0.1</step>
            <scale>1</scale>
            <default>0.0</default>
        </param>

        <param name="pid_pos_kd">
            <longName>Position PID Kd</longName>
            <description>Derivative gain for position controller.</description>
            <type>CFG_T_DOUBLE</type>
            <min>0.0</min>
            <max>100.0</max>
            <step>0.01</step>
            <scale>1</scale>
            <default>0.0</default>
        </param>
    </configGroup>

    <!--
    ================================================================
    configGroup: Limits
    ================================================================
    -->
    <configGroup name="limits">
        <longName>Limits</longName>
        <description>Current, speed, voltage and temperature limits.</description>
        <cDefine>MCCONF_LIMITS</cDefine>
        <transmittable>true</transmittable>

        <param name="l_current_max">
            <longName>Motor Current Max</longName>
            <description>Maximum motor current in Amperes.</description>
            <type>CFG_T_DOUBLE</type>
            <min>0.0</min>
            <max>200.0</max>
            <step>0.5</step>
            <scale>1</scale>
            <unit>A</unit>
            <default>10.0</default>
        </param>

        <param name="l_current_min">
            <longName>Motor Current Min</longName>
            <description>Minimum (regen) motor current in Amperes (negative).</description>
            <type>CFG_T_DOUBLE</type>
            <min>-200.0</min>
            <max>0.0</max>
            <step>0.5</step>
            <scale>1</scale>
            <unit>A</unit>
            <default>-10.0</default>
        </param>
    </configGroup>

    <!--
    ================================================================
    configGroup: Sensorless
    ================================================================
    -->
    <configGroup name="sensorless">
        <longName>Sensorless</longName>
        <description>Sensorless observer and startup parameters.</description>
        <cDefine>MCCONF_SENSORLESS</cDefine>
        <transmittable>true</transmittable>

        <param name="sensorless_startup_current">
            <longName>Startup Current</longName>
            <description>Current used during sensorless open-loop startup.</description>
            <type>CFG_T_DOUBLE</type>
            <min>0.0</min>
            <max>50.0</max>
            <step>0.1</step>
            <scale>1</scale>
            <unit>A</unit>
            <default>5.0</default>
        </param>
    </configGroup>

    <!--
    ================================================================
    configGroup: Encoder
    ================================================================
    -->
    <configGroup name="encoder">
        <longName>Encoder</longName>
        <description>Encoder configuration parameters.</description>
        <cDefine>MCCONF_ENCODER</cDefine>
        <transmittable>true</transmittable>

        <param name="encoder_mode">
            <longName>Encoder Mode</longName>
            <description>Encoder type selection.</description>
            <type>CFG_T_ENUM</type>
            <min>0</min>
            <max>9</max>
            <default>0</default>
        </param>

        <param name="encoder_cpr">
            <longName>Encoder Counts Per Revolution</longName>
            <description>Number of encoder counts per mechanical revolution.</description>
            <type>CFG_T_INT</type>
            <min>1</min>
            <max>2000000</max>
            <step>1</step>
            <scale>1</scale>
            <default>8192</default>
        </param>

        <param name="encoder_offset">
            <longName>Encoder Offset</longName>
            <description>Offset between encoder zero and electrical zero.</description>
            <type>CFG_T_DOUBLE</type>
            <min>-360.0</min>
            <max>360.0</max>
            <step>0.1</step>
            <scale>1</scale>
            <unit>deg</unit>
            <default>0.0</default>
        </param>
    </configGroup>

    <signature>MCCONF_SIGNATURE</signature>
    <serialization>confgenerator_serialize_mcconf</serialization>
</vescConfig>
```

### 2.3 Parameter Metadata Elements

Each `<param>` element in the XML can contain the following metadata sub-elements:

| Element | Required | Description | Example |
|---------|----------|-------------|---------|
| `<longName>` | Yes | Human-readable display name shown in the GUI | `Motor Current Max` |
| `<description>` | Yes | Detailed tooltip description | `Maximum motor current in Amperes.` |
| `<cDefine>` | No | C preprocessor macro name for code generation | `MCCONF_L_CURRENT_MAX` |
| `<type>` | Yes | Parameter type constant | `CFG_T_DOUBLE` |
| `<min>` | Yes | Minimum allowed value | `0.0` |
| `<max>` | Yes | Maximum allowed value | `200.0` |
| `<step>` | No | Step increment for the GUI spinner | `0.5` |
| `<scale>` | No | Scale factor for display (value = stored * scale) | `1` |
| `<unit>` | No | Physical unit string | `A`, `V`, `degC`, `ERPM` |
| `<default>` | Yes | Default/fallback value | `10.0` |
| `<transmittable>` | No | Whether this param is included in binary serialization | `true` / `false` |
| `<transmitterId>` | No | CAN transmitter node ID | `0` |
| `<receiverId>` | No | CAN receiver node ID | `0` |
| `<mode>` | No | Operating mode filter (e.g., `foc`, `bldc`) | `foc` |

### 2.4 Group/Subgroup Hierarchy for UI Organization

Parameters are organized in a hierarchical tree structure using nested `<group>` elements within `<configGroup>` elements. This hierarchy maps directly to the tree view and page navigation in VESC Tool.

**Example of nested group hierarchy:**

```xml
<configGroup name="foc">
    <longName>FOC Current Controller</longName>
    <description>FOC current loop settings</description>

    <group name="current_control">
        <longName>Current Control</longName>
        <description>PI controller gains</description>
        <param name="foc_current_kp">...</param>
        <param name="foc_current_ki">...</param>
    </group>

    <group name="observer">
        <longName>Observer</longName>
        <description>Flux observer settings</description>

        <group name="observer_gains">
            <longName>Observer Gains</longName>
            <param name="foc_observer_gain">...</param>
        </group>

        <group name="observer_config">
            <longName>Observer Config</longName>
            <param name="foc_observer_type">...</param>
        </group>
    </group>
</configGroup>
```

This produces a GUI tree like:

```
FOC Current Controller
  +-- Current Control
  |     +-- Current Kp
  |     +-- Current Ki
  +-- Observer
        +-- Observer Gains
        |     +-- Observer Gain
        +-- Observer Config
              +-- Observer Type
```

---

## 3. Parameter Types Detailed Reference

The VESC parameter system defines six fundamental parameter types, each identified by a unique integer constant. These types control how the parameter value is stored in the `ConfigParams` map, how it is serialized to binary for transmission, and what Qt widget is used for editing.

| Type Constant | ID | C++ Storage Type | Widget | Binary Size |
|--------------|----|-------------------|--------|-------------|
| `CFG_T_DOUBLE` | 0 | `double` | `QDoubleSpinBox` | 4 or 8 bytes |
| `CFG_T_INT` | 1 | `int` | `QSpinBox` | 4 bytes |
| `CFG_T_QSTRING` | 2 | `QString` | `QLineEdit` | Variable (length-prefixed) |
| `CFG_T_ENUM` | 3 | `int` (enum index) | `QComboBox` | 4 bytes |
| `CFG_T_BOOL` | 4 | `bool` | `QCheckBox` | 1 byte |
| `CFG_T_BITFIELD` | 5 | `int` (bitmask) | Custom widget | 4 bytes |

### 3.1 CFG_T_DOUBLE (Type 0) -- Floating Point with Editor Range

The most commonly used type in the VESC configuration system. All physical quantities (currents, voltages, gains, temperatures, speeds) are represented as double-precision floats in the `ConfigParams` map, but serialized as 32-bit floats for transmission to save bandwidth.

**XML Syntax:**

```xml
<param name="foc_current_kp">
    <longName>Current Kp</longName>
    <description>Proportional gain for FOC current controller</description>
    <type>CFG_T_DOUBLE</type>
    <min>0.0</min>
    <max>1.0</max>
    <step>0.001</step>
    <scale>1</scale>
    <unit>A</unit>
    <default>0.05</default>
</param>
```

**ConfigParams Internal Storage:**

```cpp
// Inside ConfigParams, the parameter is stored in a QMap<QString, QVariant>:
paramMap["foc_current_kp"] = QVariant(0.05);  // Stored as double

// The paramStruct entry holds metadata:
ConfigParam cp;
cp.name = "foc_current_kp";
cp.longName = "Current Kp";
cp.type = CFG_T_DOUBLE;
cp.minDouble = 0.0;
cp.maxDouble = 1.0;
cp.stepDouble = 0.001;
cp.scale = 1.0;
cp.unit = "A";
```

**Serialization Format (I2C/SPI Binary):**

```c
// Serialized as 32-bit float (4 bytes, IEEE 754)
// Example: value 0.05 -> 0x3D4CCCCD
void serialize_double(uint8_t *buf, double value) {
    float f = (float)value;
    memcpy(buf, &f, 4);
}

double deserialize_double(const uint8_t *buf) {
    float f;
    memcpy(&f, buf, 4);
    return (double)f;
}
```

**Editor Behavior:**
- `QDoubleSpinBox` with range `[minDouble, maxDouble]`
- Step increments by `stepDouble`
- Displays unit suffix from `<unit>`
- Decoration (number of decimals) auto-calculated from step size: `-log10(step)`

### 3.2 CFG_T_INT (Type 1) -- Integer with Validation

Used for discrete integer values such as encoder counts, sample counts, dead time in nanoseconds, and PWM frequency dividers.

**XML Syntax:**

```xml
<param name="encoder_cpr">
    <longName>Encoder Counts Per Revolution</longName>
    <description>Number of encoder counts per revolution</description>
    <type>CFG_T_INT</type>
    <min>1</min>
    <max>2000000</max>
    <step>1</step>
    <scale>1</scale>
    <default>8192</default>
</param>
```

**ConfigParams Internal Storage:**

```cpp
paramMap["encoder_cpr"] = QVariant(8192);  // Stored as int

ConfigParam cp;
cp.name = "encoder_cpr";
cp.type = CFG_T_INT;
cp.minInt = 1;
cp.maxInt = 2000000;
cp.stepInt = 1;
```

**Serialization Format:**
```c
// Serialized as 32-bit signed integer (4 bytes, little-endian)
void serialize_int(uint8_t *buf, int value) {
    buf[0] = value & 0xFF;
    buf[1] = (value >> 8) & 0xFF;
    buf[2] = (value >> 16) & 0xFF;
    buf[3] = (value >> 24) & 0xFF;
}

int deserialize_int(const uint8_t *buf) {
    return (int32_t)(buf[0] | (buf[1] << 8) | (buf[2] << 16) | (buf[3] << 24));
}
```

**Editor Behavior:**
- `QSpinBox` with range `[minInt, maxInt]`
- Step by `stepInt`
- Integer display, no decimals

### 3.3 CFG_T_QSTRING (Type 2) -- Text Strings with Max Length

Used for device names, SSID strings, and other human-readable text fields. Less common in MCCONF, more relevant in APPCONF for labeling.

**XML Syntax:**

```xml
<param name="device_name">
    <longName>Device Name</longName>
    <description>Custom name for this VESC device</description>
    <type>CFG_T_QSTRING</type>
    <min>0</min>
    <max>32</max>
    <!-- max specifies maximum string length in characters -->
    <default></default>
</param>
```

**ConfigParams Internal Storage:**

```cpp
paramMap["device_name"] = QVariant(QString("MyVESC"));

ConfigParam cp;
cp.name = "device_name";
cp.type = CFG_T_QSTRING;
cp.maxLength = 32;
```

**Serialization Format:**
```c
// Serialized as length-prefixed ASCII string
// Format: [length_byte][string_bytes...]
// Example: "MyVESC" -> 0x05 'M' 'y' 'V' 'E' 'S' 'C'
void serialize_string(uint8_t *buf, const char *str, int max_len) {
    int len = strlen(str);
    if (len > max_len) len = max_len;
    buf[0] = (uint8_t)len;
    memcpy(buf + 1, str, len);
}

void deserialize_string(const uint8_t *buf, char *str, int max_len) {
    int len = buf[0];
    if (len > max_len) len = max_len;
    memcpy(str, buf + 1, len);
    str[len] = '\0';
}
```

**Editor Behavior:**
- `QLineEdit` with `setMaxLength(maxLength)`
- Standard text input with optional placeholder

### 3.4 CFG_T_ENUM (Type 3) -- Enumeration with Option Labels

Used for selection among a fixed set of named choices (motor type, control mode, sensor type, comm protocol).

**XML Syntax:**

```xml
<param name="motor_type">
    <longName>Motor Type</longName>
    <description>Select the motor type for control algorithm</description>
    <type>CFG_T_ENUM</type>
    <min>0</min>
    <max>4</max>
    <default>0</default>
</param>
```

**Enum options are defined in C++ after parsing, not in XML:**

```cpp
// In confgenerator generated code:
ConfigParam cp;
cp.type = CFG_T_ENUM;
cp.enumOptions << "None" << "FOC" << "BLDC" << "PMSM" << "Induction";
cp.enumStrings << "none" << "foc" << "bldc" << "pmsm" << "induction";
```

**ConfigParams Internal Storage:**

```cpp
paramMap["motor_type"] = QVariant(1);  // Stored as integer (enum index)

// To get the human-readable name:
int idx = paramMap["motor_type"].toInt();
QString name = cp.enumOptions[idx];  // e.g., "FOC"
```

**Serialization Format:**
```c
// Serialized as 32-bit signed integer (4 bytes, little-endian)
// Same format as CFG_T_INT
// Value is the enum index, not the string
```

**Editor Behavior:**
- `QComboBox` populated with `enumOptions`
- Selecting an item sets the integer index as the parameter value
- Display text is the human-readable option name

### 3.5 CFG_T_BOOL (Type 4) -- Boolean Checkbox

Used for simple on/off flags, enable/disable toggles, and binary configuration choices.

**XML Syntax:**

```xml
<param name="has_sensor">
    <longName>Has Sensor</longName>
    <description>Enable if a rotor position sensor is connected</description>
    <type>CFG_T_BOOL</type>
    <default>false</default>
</param>
```

**ConfigParams Internal Storage:**

```cpp
paramMap["has_sensor"] = QVariant(false);  // Stored as bool

ConfigParam cp;
cp.type = CFG_T_BOOL;
cp.longName = "Has Sensor";
```

**Serialization Format:**
```c
// Serialized as 1 byte: 0x00 = false, 0x01 = true
void serialize_bool(uint8_t *buf, bool value) {
    buf[0] = value ? 1 : 0;
}

bool deserialize_bool(const uint8_t *buf) {
    return buf[0] != 0;
}
```

**Editor Behavior:**
- `QCheckBox` with label = longName
- Checked = true, unchecked = false

### 3.6 CFG_T_BITFIELD (Type 5) -- Bitmask with Named Bits

Used for hardware option flags, feature enables, and status fields where individual bits have distinct meanings.

**XML Syntax:**

```xml
<param name="hall_table">
    <longName>Hall Sensor Table</longName>
    <description>Mapping of hall sensor states to electrical angles</description>
    <type>CFG_T_BITFIELD</type>
    <min>0</min>
    <max>7</max>
    <default>0</default>
</param>
```

**Named bit definitions in C++:**

```cpp
ConfigParam cp;
cp.type = CFG_T_BITFIELD;
cp.bitBits << "Hall State 0" << "Hall State 1" << "Hall State 2"
          << "Hall State 3" << "Hall State 4" << "Hall State 5"
          << "Hall State 6" << "Hall State 7";
```

**ConfigParams Internal Storage:**

```cpp
paramMap["hall_table"] = QVariant(0x1F);  // Stored as integer bitmask

// To check individual bits:
int mask = paramMap["hall_table"].toInt();
bool bit2 = (mask >> 2) & 1;
```

**Serialization Format:**
```c
// Serialized as 32-bit integer (4 bytes, little-endian)
// Same format as CFG_T_INT
```

**Editor Behavior:**
- Custom widget with checkboxes for each named bit
- Each checkbox toggles the corresponding bit in the integer bitmask
- The widget shows the bit name from `bitBits`

## 4. Version Management

### 4.1 XML Configuration Versioning

Each VESC firmware release ships with specific versions of `parameters_mcconf.xml` and `parameters_appconf.xml`. The version is embedded in the generated C++ code and in the firmware binary.

```cpp
// Generated by confgenerator from XML file hash
#define MCCONF_VERSION 2
#define APPCONF_VERSION 24
```

The version number is incremented whenever:
- A new parameter is added
- An existing parameter is removed
- The storage format or serialization order changes
- A parameter type changes (e.g., CFG_T_DOUBLE -> CFG_T_INT)

### 4.2 Backward Compatibility Strategy

VESC maintains backward compatibility for configuration structures across firmware versions. The compatibility mechanism works as follows:

1. **Signature check:** Each configuration struct begins with a signature word. If the signature does not match, the firmware knows the config was written by a different version.
2. **Version field:** The second field in each struct is the configuration version number. The firmware can check this version and apply migration if needed.
3. **Size-based detection:** The firmware checks the size of the stored configuration against the expected size. A mismatch triggers default loading.
4. **Conservative field placement:** New fields are always appended to the end of the struct, never inserted in the middle. This ensures that old firmware can still read the first N fields correctly.

```c
// mc_configuration.h -- backward compatibility structure
typedef struct {
    uint32_t signature;             // MUST BE FIRST - for identity check
    uint32_t version;               // MUST BE SECOND - for version check

    // Fields ordered by stability (most stable first)
    double l_current_max;
    double l_current_min;
    double l_in_current_max;
    double l_in_current_min;
    double l_max_erpm;
    double l_min_erpm;
    // ... more fields ...

    // New fields appended at the end
    double l_temp_mos_max;          // Added in version 2
    double l_temp_motor_max;        // Added in version 2
    double l_temp_mos_start;        // Added in version 3
    double l_temp_motor_start;      // Added in version 3
} mc_configuration;
```

### 4.3 Signature Validation

Each configuration struct has a signature constant used to validate that the flash contents are valid for the current firmware version.

```c
// conf/general.h
#define MCCONF_SIGNATURE  0x4D434F4E  // "MCON" in ASCII
#define APPCONF_SIGNATURE 0x41504346  // "APCF" in ASCII

// Validation function
bool validate_mc_configuration(const mc_configuration *conf) {
    if (conf->signature != MCCONF_SIGNATURE) {
        return false;  // Corrupted or wrong version
    }
    if (conf->version != MCCONF_VERSION) {
        return false;  // Version mismatch
    }
    // Validate field ranges
    if (conf->l_current_max < 0.0 || conf->l_current_max > 200.0) {
        return false;
    }
    return true;
}
```

### 4.4 Configuration Migration Between Versions

When the firmware is updated and the stored configuration has an older version number, the firmware can migrate it to the new format.

```c
// Migration function for MCCONF
void migrate_mc_configuration(mc_configuration *conf) {
    if (conf->signature != MCCONF_SIGNATURE) {
        // Unknown signature; load defaults
        mc_interface_set_defaults(conf);
        return;
    }

    if (conf->version >= MCCONF_VERSION) {
        return;  // Already up to date
    }

    if (conf->version < 2) {
        // Migrate from version 1 to 2
        conf->l_temp_mos_max = 80.0;     // New default
        conf->l_temp_motor_max = 100.0;   // New default
        conf->version = 2;
    }

    if (conf->version < 3) {
        // Migrate from version 2 to 3
        conf->l_temp_mos_start = 60.0;   // New default
        conf->l_temp_motor_start = 80.0;  // New default
        conf->version = 3;
    }

    // Update to current version
    conf->version = MCCONF_VERSION;

    // Re-write to flash with new format
    storage_store_config(CONF_MCCONF, conf);
}
```

This migration approach means that firmware can be upgraded across multiple major versions without losing configuration. Each migration step is small and well-defined, and the final write to flash ensures that the upgraded configuration is persisted.

---

## 5. Binary Serialization

Binary serialization is the core mechanism by which VESC Tool communicates configuration data to the firmware. The serialization format is tightly coupled to the XML parameter definitions and is auto-generated by the `confgenerator` tool.

### 5.1 confgenerator_serialize_mcconf() Algorithm

The serialization function is generated by `confgenerator` based on all parameters marked `<transmittable>true</transmittable>` in the XML. The function writes parameters into a byte buffer in the same order they appear in the XML file.

```c
// Auto-generated serialization function (simplified)
int confgenerator_serialize_mcconf(const mc_configuration *conf, uint8_t *buffer) {
    int offset = 0;

    // Signature and version always come first
    buffer[offset++] = (MCCONF_SIGNATURE >> 0) & 0xFF;
    buffer[offset++] = (MCCONF_SIGNATURE >> 8) & 0xFF;
    buffer[offset++] = (MCCONF_SIGNATURE >> 16) & 0xFF;
    buffer[offset++] = (MCCONF_SIGNATURE >> 24) & 0xFF;

    buffer[offset++] = (MCCONF_VERSION >> 0) & 0xFF;
    buffer[offset++] = (MCCONF_VERSION >> 8) & 0xFF;
    buffer[offset++] = (MCCONF_VERSION >> 16) & 0xFF;
    buffer[offset++] = (MCCONF_VERSION >> 24) & 0xFF;

    // Transmittable parameters are serialized in XML order
    // For each transmittable param:
    //   - CFG_T_DOUBLE: 4 bytes (float)
    //   - CFG_T_INT:    4 bytes (int32_t LE)
    //   - CFG_T_ENUM:   4 bytes (int32_t LE)
    //   - CFG_T_BOOL:   1 byte
    //   - CFG_T_BITFIELD: 4 bytes (int32_t LE)
    //   - CFG_T_QSTRING: 1 + strlen bytes (length-prefixed)

    // Example: double parameter l_current_max
    float tmp_f = (float)conf->l_current_max;
    memcpy(buffer + offset, &tmp_f, 4);
    offset += 4;

    // Example: double parameter l_current_min
    tmp_f = (float)conf->l_current_min;
    memcpy(buffer + offset, &tmp_f, 4);
    offset += 4;

    // Example: int parameter encoder_cpr
    buffer[offset++] = (conf->encoder_cpr >> 0) & 0xFF;
    buffer[offset++] = (conf->encoder_cpr >> 8) & 0xFF;
    buffer[offset++] = (conf->encoder_cpr >> 16) & 0xFF;
    buffer[offset++] = (conf->encoder_cpr >> 24) & 0xFF;

    // ... continue for all transmittable parameters ...

    return offset;  // Return total bytes written
}
```

### 5.2 confgenerator_deserialize_mcconf() Algorithm

The deserialization function reverses the serialization process. It reads bytes from the buffer and populates the C struct field by field.

```c
// Auto-generated deserialization function (simplified)
int confgenerator_deserialize_mcconf(mc_configuration *conf, const uint8_t *buffer) {
    int offset = 0;

    // Read and validate signature
    uint32_t sig = buffer[0] | (buffer[1] << 8) | (buffer[2] << 16) | (buffer[3] << 24);
    offset += 4;
    if (sig != MCCONF_SIGNATURE) {
        return -1;  // Signature mismatch
    }

    // Read and validate version
    uint32_t ver = buffer[4] | (buffer[5] << 8) | (buffer[6] << 16) | (buffer[7] << 24);
    offset += 4;
    if (ver != MCCONF_VERSION) {
        return -2;  // Version mismatch
    }

    // Deserialize parameters in XML order
    float tmp_f;
    memcpy(&tmp_f, buffer + offset, 4);
    conf->l_current_max = (double)tmp_f;
    offset += 4;

    memcpy(&tmp_f, buffer + offset, 4);
    conf->l_current_min = (double)tmp_f;
    offset += 4;

    conf->encoder_cpr = (int32_t)(
        buffer[offset] | (buffer[offset+1] << 8) |
        buffer[offset+2] << 16 | (buffer[offset+3] << 24));
    offset += 4;

    // ... continue for all transmittable parameters ...

    return offset;  // Return total bytes read
}
```

### 5.3 Complete Byte-by-Byte Serialization Map for mc_configuration

The following table documents every byte in the serialized `mc_configuration` packet. The exact layout depends on the firmware version and the generated code, but the structure is as follows:

| Byte Offset | Size | Parameter Name | Type | Description |
|------------|------|---------------|------|-------------|
| 0 | 4 | signature | uint32 | Magic number 0x4D434F4E ("MCON") |
| 4 | 4 | version | uint32 | Configuration format version |
| 8 | 4 | motor_type | int32 | Motor type enum index |
| 12 | 4 | l_current_max | float | Max motor current (A) |
| 16 | 4 | l_current_min | float | Min motor current (A) |
| 20 | 4 | l_in_current_max | float | Max input current (A) |
| 24 | 4 | l_in_current_min | float | Min input current (A) |
| 28 | 4 | l_max_erpm | float | Max electrical RPM |
| 32 | 4 | l_min_erpm | float | Min electrical RPM |
| 36 | 4 | l_max_erpm_fbrake | float | Max ERPM for flux braking |
| 40 | 4 | l_max_erpm_fbrake_cc | float | Max ERPM for flux braking (current control) |
| 44 | 4 | l_min_vin | float | Min input voltage (V) |
| 48 | 4 | l_max_vin | float | Max input voltage (V) |
| 52 | 4 | l_temp_mos_max | float | Max MOSFET temperature (degC) |
| 56 | 4 | l_temp_motor_max | float | Max motor temperature (degC) |
| 60 | 4 | l_temp_mos_start | float | MOSFET derating start temp (degC) |
| 64 | 4 | l_temp_motor_start | float | Motor derating start temp (degC) |
| 68 | 4 | l_min_duty | float | Min duty cycle |
| 72 | 4 | l_max_duty | float | Max duty cycle |
| 76 | 4 | lo_current_max | float | Max observer current (A) |
| 80 | 4 | lo_current_min | float | Min observer current (A) |
| 84 | 4 | sl_min_erpm | float | Min sensorless ERPM |
| 88 | 4 | sl_min_erpm_pp | float | Min sensorless ERPM (per pole pair) |
| 92 | 4 | sl_max_erpm | float | Max sensorless ERPM |
| 96 | 4 | sl_cycl_int_limit | float | Sensorless cycle integral limit |
| 100 | 4 | sl_observer_gain | float | Sensorless observer gain |
| 104 | 4 | sl_observer_gain_slow | float | Sensorless observer gain (slow) |
| 108 | 4 | sl_phase_filter_const | float | Sensorless phase filter constant |
| 112 | 4 | sl_openloop_rpm | float | Sensorless open loop RPM |
| 116 | 4 | sl_openloop_rpm_diff | float | Open loop RPM difference |
| 120 | 4 | sl_openloop_time | float | Open loop time (s) |
| 124 | 4 | sl_openloop_time_rpm_ramp | float | Open loop RPM ramp time |
| 128 | 4 | sl_openloop_current | float | Open loop current (A) |
| 132 | 4 | sl_openloop_current_range | float | Open loop current range |
| 136 | 4 | sl_observer_type | int32 | Observer type enum |
| 140 | 4 | sl_pll_kp | float | Sensorless PLL Kp |
| 144 | 4 | sl_pll_ki | float | Sensorless PLL Ki |
| 148 | 4 | foc_current_kp | float | FOC current Kp |
| 152 | 4 | foc_current_ki | float | FOC current Ki |
| 156 | 4 | foc_current_kp_d | float | FOC D-axis current Kp |
| 160 | 4 | foc_current_ki_d | float | FOC D-axis current Ki |
| 164 | 4 | foc_pll_kp | float | FOC PLL Kp |
| 168 | 4 | foc_pll_ki | float | FOC PLL Ki |
| 172 | 4 | foc_motor_l | float | Motor inductance (H) |
| 176 | 4 | foc_motor_r | float | Motor resistance (Ohm) |
| 180 | 4 | foc_motor_flux_linkage | float | Motor flux linkage (Wb) |
| 184 | 4 | foc_observer_gain | float | FOC observer gain |
| 188 | 4 | foc_observer_gain_slow | float | FOC observer gain (slow) |
| 192 | 4 | foc_phase_filter_constant | float | FOC phase filter constant |
| 196 | 4 | foc_sample_rate | int32 | FOC sample rate divider |
| 200 | 4 | foc_svm_mode | int32 | SVPWM mode enum |
| 204 | 4 | foc_dead_time | int32 | Dead time (ns) |
| 208 | 4 | foc_min_pulse_width | int32 | Min PWM pulse width (ns) |
| 212 | 4 | foc_offsets_calib_on_boot | int32 | Calibrate offsets on boot |
| 216 | 4 | foc_offsets_current | float | Current offset calibration |
| 220 | 4 | foc_offsets_voltage | float | Voltage offset calibration |
| 224 | 4 | foc_offsets_voltage_d | float | D voltage offset calibration |
| 228 | 4 | foc_offsets_voltage_q | float | Q voltage offset calibration |
| 232 | 4 | pid_speed_kp | float | Speed PID Kp |
| 236 | 4 | pid_speed_ki | float | Speed PID Ki |
| 240 | 4 | pid_speed_kd | float | Speed PID Kd |
| 244 | 4 | pid_speed_ilim | float | Speed PID integral limit |
| 248 | 4 | pid_pos_kp | float | Position PID Kp |
| 252 | 4 | pid_pos_ki | float | Position PID Ki |
| 256 | 4 | pid_pos_kd | float | Position PID Kd |
| 260 | 4 | pid_pos_ilim | float | Position PID integral limit |
| 264 | 4 | encoder_mode | int32 | Encoder mode enum |
| 268 | 4 | encoder_cpr | int32 | Encoder counts per revolution |
| 272 | 4 | encoder_offset | float | Encoder offset (deg) |
| 276 | 4 | encoder_ratio | float | Encoder gear ratio |
| 280 | 4 | encoder_inverted | int32 | Encoder direction inverted |
| 284 | 4 | encoder_use_index | int32 | Use index signal |
| 288 | 4 | hal_extra_samples | int32 | Hall extra samples |
| 292 | 4 | hal_table[0..7] | int32[8] | Hall sensor table (32 bytes) |
| 324 | 4 | vs_task_id | int32 | Task ID for VS |
| 328 | 4 | vs_hw_config | int32 | Hardware config |
| 332 | 4 | vs_autophase_detect | int32 | Auto phase detection |
| 336 | 4 | vs_auto_encoder_cal | int32 | Auto encoder calibration |
| 340 | 4 | vs_motor_pole_pairs | int32 | Motor pole pairs |
| Total | 344 | | | |

**Total serialized size: 344 bytes** (varies by firmware version)

### 5.4 Complete Byte-by-Byte Serialization Map for app_configuration

The APPCONF serialization follows the same pattern but contains application-layer parameters.

| Byte Offset | Size | Parameter Name | Type | Description |
|------------|------|---------------|------|-------------|
| 0 | 4 | signature | uint32 | Magic number 0x41504346 ("APCF") |
| 4 | 4 | version | uint32 | Configuration format version |
| 8 | 4 | controller_id | int32 | VESC CAN controller ID |
| 12 | 4 | timeout_msec | int32 | Communication timeout (ms) |
| 16 | 4 | timeout_brake_current | float | Brake current on timeout (A) |
| 20 | 4 | timeout_duty | float | Duty cycle on timeout |
| 24 | 4 | timeout_rpm | float | RPM on timeout |
| 28 | 4 | timeout_current | float | Current on timeout (A) |
| 32 | 4 | timeout_position | float | Position on timeout (deg) |
| 36 | 4 | send_can_status | int32 | Send CAN status messages |
| 40 | 4 | send_can_status_rate_hz | int32 | CAN status send rate (Hz) |
| 44 | 4 | can_baud_rate | int32 | CAN bus baud rate |
| 48 | 4 | uart_baud_rate | int32 | UART baud rate |
| 52 | 4 | ppm_control_type | int32 | PPM control type enum |
| 56 | 4 | ppm_timeout | int32 | PPM timeout (ms) |
| 60 | 4 | ppm_conf | float | PPM pulse length (us) |
| 64 | 4 | ppm_min | float | Minimum PPM pulse (us) |
| 68 | 4 | ppm_max | float | Maximum PPM pulse (us) |
| 72 | 4 | ppm_center | float | Center PPM pulse (us) |
| 76 | 4 | ppm_median_filter | int32 | PPM median filter samples |
| 80 | 4 | ppm_safe_start | int32 | PPM safe start enable |
| 84 | 4 | ppm_ramp_time | float | PPM ramp time (s) |
| 88 | 4 | ppm_hyst | float | PPM hysteresis |
| 92 | 4 | adc_control_type | int32 | ADC control type enum |
| 96 | 4 | adc_timeout | int32 | ADC timeout (ms) |
| 100 | 4 | adc_conf | float | ADC voltage config |
| 104 | 4 | adc_min | float | Minimum ADC voltage (V) |
| 108 | 4 | adc_max | float | Maximum ADC voltage (V) |
| 112 | 4 | adc_center | float | Center ADC voltage (V) |
| 116 | 4 | adc_median_filter | int32 | ADC median filter samples |
| 120 | 4 | adc_safe_start | int32 | ADC safe start enable |
| 124 | 4 | adc_ramp_time | float | ADC ramp time (s) |
| 128 | 4 | adc_hyst | float | ADC hysteresis |
| 132 | 4 | nrf_speed | int32 | NRF speed enum |
| 136 | 4 | nrf_power | int32 | NRF power enum |
| 140 | 4 | nrf_retry_delay | int32 | NRF retry delay (ms) |
| 144 | 4 | nrf_retries | int32 | NRF retry count |
| 148 | 4 | nrf_channel | int32 | NRF channel |
| 152 | 4 | nrf_address | int32 | NRF address |
| 156 | 4 | nrf_send_crc | int32 | NRF send CRC |
| 160 | 4 | nrf_auto_status | int32 | NRF auto status |
| 164 | 4 | nrf_ext_antenna | int32 | NRF external antenna |
| 168 | 4 | app_signal1 | int32 | Application signal 1 |
| 172 | 4 | app_signal2 | int32 | Application signal 2 |
| 176 | 4 | app_signal3 | int32 | Application signal 3 |
| 180 | 4 | app_setting1 | int32 | Application setting 1 |
| 184 | 4 | app_setting2 | int32 | Application setting 2 |
| 188 | 4 | app_setting3 | int32 | Application setting 3 |
| 192 | 4 | app_setting4 | int32 | Application setting 4 |
| 196 | 4 | app_setting5 | int32 | Application setting 5 |
| 200 | 4 | app_setting6 | int32 | Application setting 6 |
| 204 | 4 | app_chuck_type | int32 | Nunchuk type enum |
| 208 | 4 | app_chuck_deadband | float | Nunchuk deadband |
| 212 | 4 | app_chuck_speed | float | Nunchuk max speed |
| 216 | 4 | app_chuck_curve_acc | int32 | Nunchuk curve acceleration |
| 220 | 4 | app_chuck_curve_brake | int32 | Nunchuk curve braking |
| 224 | 4 | app_chuck_ramp_time | float | Nunchuk ramp time (s) |
| 228 | 4 | app_chuck_joy_speed | float | Nunchuk joystick speed |
| 232 | 4 | app_chuck_joy_acc | float | Nunchuk joystick acceleration |
| 236 | 4 | app_balance_mode | int32 | Balance mode enable |
| 240 | 4 | app_balance_angle_p | float | Balance angle Kp |
| 244 | 4 | app_balance_angle_i | float | Balance angle Ki |
| 248 | 4 | app_balance_angle_d | float | Balance angle Kd |
| 252 | 4 | app_balance_current_kp | float | Balance current Kp |
| 256 | 4 | app_balance_current_ki | float | Balance current Ki |
| 260 | 4 | app_balance_roll | float | Balance roll compensation |
| 264 | 4 | app_balance_pitch | float | Balance pitch compensation |
| Total | 268 | | | |

**Total serialized size: 268 bytes** (varies by firmware version)

## 6. Configuration Commands

The VESC Tool communicates with the firmware using a packet-based protocol. Configuration commands are a subset of the VESC COMMAND enumeration (`COMMAND_PACKET_ID`).

### 6.1 COMM_GET_MCCONF / COMM_SET_MCCONF

These are the primary commands for reading and writing motor configuration parameters.

**COMM_GET_MCCONF (ID: 21):**
- Direction: Tool -> Firmware
- Payload: None (empty command)
- Response: Serialized `mc_configuration` binary blob (see serialization map above)
- Usage: Request the current motor configuration from the firmware

```c
// Firmware handler for COMM_GET_MCCONF
void comm_get_mcconf(uint8_t *data_out, int *len_out) {
    *len_out = confgenerator_serialize_mcconf(&mc_config, data_out);
}
```

**COMM_SET_MCCONF (ID: 22):**
- Direction: Tool -> Firmware
- Payload: Serialized `mc_configuration` binary blob
- Response: COMM_RESULT with success/failure code
- Usage: Write a new motor configuration to the firmware (RAM only; use COMM_STORE_CONFIG to persist)

```c
// Firmware handler for COMM_SET_MCCONF
void comm_set_mcconf(const uint8_t *data, int len) {
    mc_configuration new_conf;
    int result = confgenerator_deserialize_mcconf(&new_conf, data);

    if (result < 0) {
        // Deserialization failed (signature or version mismatch)
        comm_print("Config load failed");
        return;
    }

    // Validate the new configuration
    if (!validate_mc_configuration(&new_conf)) {
        comm_print("Config validation failed");
        return;
    }

    // Apply the configuration (RAM only)
    mc_interface_set_configuration(&new_conf);
    comm_print("Config applied to RAM");
}
```

### 6.2 COMM_GET_APPCONF / COMM_SET_APPCONF

These commands follow the same pattern as MCCONF but for application-layer settings.

**COMM_GET_APPCONF (ID: 23):**
- Direction: Tool -> Firmware
- Payload: None (empty command)
- Response: Serialized `app_configuration` binary blob

**COMM_SET_APPCONF (ID: 24):**
- Direction: Tool -> Firmware
- Payload: Serialized `app_configuration` binary blob
- Response: COMM_RESULT with success/failure code

### 6.3 COMM_GET_MCCONF_DEFAULT / COMM_GET_APPCONF_DEFAULT

These commands retrieve the factory-default configuration, which is compiled into the firmware. This is useful for resetting parameters or comparing against the current configuration.

**COMM_GET_MCCONF_DEFAULT (ID: 25):**
- Direction: Tool -> Firmware
- Payload: None (empty command)
- Response: Serialized default `mc_configuration`
- Implementation:

```c
void comm_get_mcconf_default(uint8_t *data_out, int *len_out) {
    mc_configuration default_conf;
    mc_interface_set_defaults(&default_conf);
    *len_out = confgenerator_serialize_mcconf(&default_conf, data_out);
}
```

**COMM_GET_APPCONF_DEFAULT (ID: 26):**
- Direction: Tool -> Firmware
- Payload: None (empty command)
- Response: Serialized default `app_configuration`

### 6.4 Configuration Apply Flow (Write to RAM vs Commit to Flash)

VESC separates configuration application into a two-step process to prevent excessive flash wear from frequent writes:

**Step 1: Write to RAM (COMM_SET_MCCONF / COMM_SET_APPCONF)**
- The configuration is deserialized and validated
- The active configuration struct in RAM is updated
- Changes take effect immediately for runtime parameters
- Some parameters (motor type, dead time) require a reboot to take effect
- No flash write is performed

**Step 2: Commit to Flash (COMM_STORE_CONFIG)**
```c
#define COMM_STORE_CONFIG 85

// Firmware handler
void comm_store_config(const uint8_t *data, int len) {
    // data[0] identifies which config to store
    if (data[0] == 0) {
        storage_store_config(CONF_MCCONF, &mc_config);
    } else if (data[0] == 1) {
        storage_store_config(CONF_APPCONF, &app_config);
    }
    comm_print("Config saved to flash");
}
```

**VESC Tool flow when the user clicks 'Write':**
```cpp
// VESC Tool pseudocode for writing configuration
void VESCTool::writeConfiguration() {
    // 1. Serialize current params to binary
    QByteArray mcconfData = configParams->serialize();

    // 2. Send COMM_SET_MCCONF to apply to RAM
    sendCommand(COMM_SET_MCCONF, mcconfData);

    // 3. Send COMM_STORE_CONFIG to persist to flash
    QByteArray storePayload;
    storePayload.append((char)0x00);  // Store MCCONF
    sendCommand(COMM_STORE_CONFIG, storePayload);

    // 4. Optionally reboot to activate boot-time parameters
    sendCommand(COMM_REBOOT, QByteArray());
}
```

---

## 7. ConfigParams Class Deep Dive

`ConfigParams` is the central C++ class in VESC Tool that manages configuration parameters. It provides parameter storage, XML-based metadata, serialization/deserialization, and signal-based change notification. The class lives in `configparams.h` and `configparams.cpp`.

### 7.1 Complete Class Interface

```cpp
// configparams.h (abbreviated interface)
class ConfigParams : public QObject {
    Q_OBJECT
public:
    // Constructor: loads from XML or empty
    explicit ConfigParams(QObject *parent = nullptr);

    // ============================================================
    // Parameter Structure Definition
    // ============================================================
    struct ConfigParam {
        QString name;               // XML param name (key)
        QString longName;           // Human-readable display name
        QString description;        // Tooltip description
        int type;                   // CFG_T_DOUBLE, CFG_T_INT, etc.

        // Numeric bounds (type-dependent)
        double minDouble;
        double maxDouble;
        double stepDouble;
        double scale;
        int minInt;
        int maxInt;
        int stepInt;

        // String constraints
        int maxLength;

        // Enum data
        QStringList enumOptions;    // Display names
        QStringList enumStrings;    // Internal string values

        // Bitfield data
        QStringList bitBits;        // Names for each bit

        // Display unit
        QString unit;

        // Serialization control
        bool transmittable;
        int transmitterId;
        int receiverId;

        // Operating mode filter
        QString mode;
    };

    // ============================================================
    // Parameter Map Access
    // ============================================================
    // Get/set parameter values by name (thread-safe signals)
    QVariant getParam(const QString &name) const;
    void setParam(const QString &name, const QVariant &value);
    void setParamDouble(const QString &name, double value);
    void setParamInt(const QString &name, int value);
    void setParamBool(const QString &name, bool value);

    // ============================================================
    // Metadata Access
    // ============================================================
    const ConfigParam *getConfigParam(const QString &name) const;
    QString getLongName(const QString &name) const;
    QString getDescription(const QString &name) const;
    int getParamType(const QString &name) const;
    double getMin(const QString &name) const;
    double getMax(const QString &name) const;
    double getStep(const QString &name) const;
    QString getUnit(const QString &name) const;

    // ============================================================
    // Enum/Bitfield Support
    // ============================================================
    QStringList getEnumOptions(const QString &name) const;
    QStringList getEnumStrings(const QString &name) const;
    QStringList getBitBits(const QString &name) const;
    QString getEnumString(const QString &name) const;
    void setEnumString(const QString &name, const QString &str);

    // ============================================================
    // Serialization
    // ============================================================
    QByteArray serialize() const;
    void deserialize(const QByteArray &data);

    // ============================================================
    // File I/O
    // ============================================================
    bool saveXml(const QString &filename) const;
    bool loadXml(const QString &filename);
    QString generateHeaderDefines() const;

    // ============================================================
    // State Management
    // ============================================================
    bool isDefault() const;
    void setDefaults();
    void updateParamMap(const ConfigParams &other);

    // ============================================================
    // Group/Subgroup Hierarchy
    // ============================================================
    struct ParamGroup {
        QString name;
        QString longName;
        QString description;
        QList<ParamGroup> children;
        QStringList paramNames;
    };

    QList<ParamGroup> getGroups() const;
    QStringList getParamsInGroup(const QString &groupName) const;

signals:
    // Emitted when any parameter changes
    void paramChanged(const QString &name, const QVariant &value);

    // Emitted when the entire config is reloaded
    void configReloaded();

private:
    QMap<QString, QVariant> m_params;          // Current values
    QMap<QString, ConfigParam> m_meta;          // Parameter metadata
    QList<ParamGroup> m_groups;                 // Group hierarchy
    QMap<QString, QString> m_shortNames;        // Name aliases
};
```

### 7.2 XML Parsing Implementation

The `ConfigParams` class parses XML using the `QXmlStreamReader` API. The parsing logic walks the XML tree and constructs the internal `ConfigParam` metadata map, the parameter value map, and the group hierarchy.

```cpp
bool ConfigParams::parseXml(const QByteArray &xmlData) {
    QXmlStreamReader xml(xmlData);

    // Clear existing data
    m_params.clear();
    m_meta.clear();
    m_groups.clear();

    while (!xml.atEnd() && !xml.hasError()) {
        QXmlStreamReader::TokenType token = xml.readNext();

        if (token == QXmlStreamReader::StartElement) {
            if (xml.name() == "vescConfig") {
                m_name = xml.attributes().value("name").toString();
            } else if (xml.name() == "configGroup") {
                parseConfigGroup(xml);
            } else if (xml.name() == "param") {
                parseParam(xml);
            }
        }
    }

    if (xml.hasError()) {
        qWarning() << "XML parse error:" << xml.errorString();
        return false;
    }

    emit configReloaded();
    return true;
}

void ConfigParams::parseParam(QXmlStreamReader &xml) {
    ConfigParam cp;
    cp.name = xml.attributes().value("name").toString();

    while (!(xml.tokenType() == QXmlStreamReader::EndElement &&
             xml.name() == "param")) {
        xml.readNext();

        if (xml.tokenType() == QXmlStreamReader::StartElement) {
            QStringRef elName = xml.name();
            QString value = xml.readElementText().trimmed();

            if (elName == "longName") cp.longName = value;
            else if (elName == "description") cp.description = value;
            else if (elName == "cDefine") cp.cDefine = value;
            else if (elName == "type") cp.type = typeFromString(value);
            else if (elName == "min") {
                cp.minDouble = value.toDouble();
                cp.minInt = value.toInt();
            } else if (elName == "max") {
                cp.maxDouble = value.toDouble();
                cp.maxInt = value.toInt();
            } else if (elName == "step") {
                cp.stepDouble = value.toDouble();
                cp.stepInt = value.toInt();
            } else if (elName == "scale") cp.scale = value.toDouble();
            else if (elName == "unit") cp.unit = value;
            else if (elName == "default") {
                setDefaultValue(cp, value);
            }
            else if (elName == "transmittable") cp.transmittable = (value == "true");
            else if (elName == "mode") cp.mode = value;
        }
    }

    // Store metadata and default value
    m_meta[cp.name] = cp;
}
```

### 7.3 Parameter Lookup and Modification

Parameter access is designed to be efficient and safe. The `getParam()` method performs a lookup in the `QVariant` map, and `setParam()` updates the value and emits a change signal.

```cpp
QVariant ConfigParams::getParam(const QString &name) const {
    if (m_params.contains(name)) {
        return m_params[name];
    }
    // Fall back to default if available
    if (m_meta.contains(name)) {
        return getDefaultValue(m_meta[name]);
    }
    return QVariant();
}

void ConfigParams::setParam(const QString &name, const QVariant &value) {
    // Validate that the parameter exists
    if (!m_meta.contains(name)) {
        qWarning() << "Unknown parameter:" << name;
        return;
    }

    // Clamp value to valid range
    const ConfigParam &meta = m_meta[name];
    QVariant clamped = clampToRange(value, meta);

    // Update if changed
    if (m_params[name] != clamped) {
        m_params[name] = clamped;
        emit paramChanged(name, clamped);
    }
}

void ConfigParams::setParamDouble(const QString &name, double value) {
    if (m_meta.contains(name)) {
        value = qBound(m_meta[name].minDouble, value, m_meta[name].maxDouble);
        setParam(name, QVariant(value));
    }
}

void ConfigParams::setParamInt(const QString &name, int value) {
    if (m_meta.contains(name)) {
        value = qBound(m_meta[name].minInt, value, m_meta[name].maxInt);
        setParam(name, QVariant(value));
    }
}
```

### 7.4 Signal Notifications for Changes

The Qt signal/slot mechanism is central to VESC Tool's reactive UI. When a parameter changes, the `paramChanged` signal propagates the change to all connected widgets and data displays.

```cpp
// Connecting to param changes
ConfigParams *params = new ConfigParams(this);

// Connect to individual parameter changes
connect(params, &ConfigParams::paramChanged, this,
    [](const QString &name, const QVariant &value) {
        qDebug() << "Parameter changed:" << name << "=" << value;

        // Update motor display
        if (name == "l_current_max") {
            ui->currentMaxLabel->setText(value.toString() + " A");
        }

        // Recompute derived values
        if (name == "l_current_max" || name == "l_current_min") {
            recomputePowerLimits();
        }
    });

// Connect to full config reload
connect(params, &ConfigParams::configReloaded, this, &MainWindow::refreshUI);
```

### 7.5 Editor Widget Generation

`ConfigParams` includes a factory method that creates the appropriate `ParamEdit` widget for each parameter type. This is used by the dynamic UI system to build configuration pages.

```cpp
ParamEdit *ConfigParams::createEditor(const QString &paramName, QWidget *parent) {
    if (!m_meta.contains(paramName)) return nullptr;

    const ConfigParam &cp = m_meta[paramName];

    switch (cp.type) {
    case CFG_T_DOUBLE:
        return new ParamEditDouble(paramName, this, parent);
    case CFG_T_INT:
        return new ParamEditInt(paramName, this, parent);
    case CFG_T_QSTRING:
        return new ParamEditString(paramName, this, parent);
    case CFG_T_ENUM:
        return new ParamEditEnum(paramName, this, parent);
    case CFG_T_BOOL:
        return new ParamEditBool(paramName, this, parent);
    case CFG_T_BITFIELD:
        return new ParamEditBitfield(paramName, this, parent);
    default:
        return nullptr;
    }
}
```

## 8. ParamEdit Widget System

The `ParamEdit` widget hierarchy provides self-configuring Qt widgets that bind directly to `ConfigParams` parameters. Each widget type corresponds to a `CFG_T_*` parameter type and encapsulates the editor logic, validation, and signal wiring.

### 8.1 ParamEdit Base Class

```cpp
// pages/paramedit.h
class ParamEdit : public QWidget {
    Q_OBJECT
public:
    ParamEdit(const QString &name, ConfigParams *params, QWidget *parent = nullptr);

    QString parameterName() const { return m_name; }
    ConfigParams *configParams() const { return m_params; }

    virtual QVariant value() const = 0;
    virtual void setValue(const QVariant &val) = 0;
    virtual void resetToDefault();

signals:
    void valueChanged(const QVariant &val);

protected slots:
    virtual void onParamChanged(const QString &name, const QVariant &val);

protected:
    void setupLayout();
    void setNameLabel();
    QString m_name;
    ConfigParams *m_params;
    QLabel *m_label;
    QLabel *m_unitLabel;
};
```

The base class provides:
- Automatic binding to `ConfigParams::paramChanged` signal
- A label widget showing `longName`
- A unit label showing the parameter unit
- A `resetToDefault()` slot that restores the XML default value

```cpp
ParamEdit::ParamEdit(const QString &name, ConfigParams *params, QWidget *parent)
    : QWidget(parent), m_name(name), m_params(params)
{
    // Auto-connect to config param changes
    connect(m_params, &ConfigParams::paramChanged,
            this, &ParamEdit::onParamChanged);

    // Setup basic layout
    QHBoxLayout *lay = new QHBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);

    m_label = new QLabel(m_params->getLongName(m_name), this);
    m_label->setMinimumWidth(200);
    lay->addWidget(m_label);

    lay->addStretch();

    // Editor widget goes here (subclass adds it)
    m_editorWidget = createEditorWidget();
    lay->addWidget(m_editorWidget);

    QString unit = m_params->getUnit(m_name);
    if (!unit.isEmpty()) {
        m_unitLabel = new QLabel(unit, this);
        lay->addWidget(m_unitLabel);
    }
}
```

### 8.2 ParamEditDouble (QDoubleSpinBox)

Used for `CFG_T_DOUBLE` parameters. Creates a `QDoubleSpinBox` with the min/max/step/decimals from the parameter metadata.

```cpp
class ParamEditDouble : public ParamEdit {
    Q_OBJECT
public:
    ParamEditDouble(const QString &name, ConfigParams *params, QWidget *parent = nullptr);

    QVariant value() const override {
        return QVariant(m_spinBox->value());
    }
    void setValue(const QVariant &val) override {
        m_spinBox->setValue(val.toDouble());
    }

protected:
    void onParamChanged(const QString &name, const QVariant &val) override {
        if (name == m_name) {
            m_spinBox->setValue(val.toDouble());
        }
    }

private:
    QDoubleSpinBox *m_spinBox;
};

// Constructor configures the spin box from metadata
ParamEditDouble::ParamEditDouble(const QString &name,
                                 ConfigParams *params, QWidget *parent)
    : ParamEdit(name, params, parent)
{
    m_spinBox = new QDoubleSpinBox(this);
    m_spinBox->setRange(params->getMin(name), params->getMax(name));
    m_spinBox->setSingleStep(params->getStep(name));

    // Calculate decimals from step size
    double step = params->getStep(name);
    int decimals = qMax(0, (int)(-log10(step) + 0.5));
    m_spinBox->setDecimals(decimals);

    // Set current value
    m_spinBox->setValue(params->getParam(name).toDouble());

    // Forward value changes to config params
    connect(m_spinBox, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, [this](double val) {
                m_params->setParam(m_name, QVariant(val));
                emit valueChanged(QVariant(val));
            });
}
```

### 8.3 ParamEditInt (QSpinBox)

Used for `CFG_T_INT` parameters. Creates a `QSpinBox` configured with integer bounds.

```cpp
class ParamEditInt : public ParamEdit {
    Q_OBJECT
public:
    ParamEditInt(const QString &name, ConfigParams *params, QWidget *parent = nullptr);

    QVariant value() const override { return QVariant(m_spinBox->value()); }
    void setValue(const QVariant &val) override {
        m_spinBox->setValue(val.toInt());
    }

private:
    QSpinBox *m_spinBox;
};

ParamEditInt::ParamEditInt(const QString &name, ConfigParams *params, QWidget *parent)
    : ParamEdit(name, params, parent)
{
    m_spinBox = new QSpinBox(this);
    m_spinBox->setRange((int)params->getMin(name), (int)params->getMax(name));
    m_spinBox->setSingleStep((int)params->getStep(name));
    m_spinBox->setValue(params->getParam(name).toInt());

    connect(m_spinBox, QOverload<int>::of(&QSpinBox::valueChanged),
            this, [this](int val) {
                m_params->setParam(m_name, QVariant(val));
                emit valueChanged(QVariant(val));
            });
}
```

### 8.4 ParamEditString (QLineEdit)

Used for `CFG_T_QSTRING` parameters. Creates a `QLineEdit` with max length constraint.

```cpp
class ParamEditString : public ParamEdit {
    Q_OBJECT
public:
    ParamEditString(const QString &name, ConfigParams *params, QWidget *parent = nullptr);
    QVariant value() const override { return QVariant(m_lineEdit->text()); }
    void setValue(const QVariant &val) override {
        m_lineEdit->setText(val.toString());
    }

private:
    QLineEdit *m_lineEdit;
};

ParamEditString::ParamEditString(const QString &name,
                                 ConfigParams *params, QWidget *parent)
    : ParamEdit(name, params, parent)
{
    m_lineEdit = new QLineEdit(this);
    m_lineEdit->setMaxLength(params->getConfigParam(name)->maxLength);
    m_lineEdit->setText(params->getParam(name).toString());

    connect(m_lineEdit, &QLineEdit::textChanged,
            this, [this](const QString &text) {
                m_params->setParam(m_name, QVariant(text));
                emit valueChanged(QVariant(text));
            });
}
```

### 8.5 ParamEditEnum (QComboBox)

Used for `CFG_T_ENUM` parameters. Creates a `QComboBox` populated with the enum options from the parameter metadata.

```cpp
class ParamEditEnum : public ParamEdit {
    Q_OBJECT
public:
    ParamEditEnum(const QString &name, ConfigParams *params, QWidget *parent = nullptr);
    QVariant value() const override { return QVariant(m_combo->currentIndex()); }
    void setValue(const QVariant &val) override {
        m_combo->setCurrentIndex(val.toInt());
    }

private:
    QComboBox *m_combo;
};

ParamEditEnum::ParamEditEnum(const QString &name,
                             ConfigParams *params, QWidget *parent)
    : ParamEdit(name, params, parent)
{
    m_combo = new QComboBox(this);
    m_combo->addItems(params->getEnumOptions(name));
    m_combo->setCurrentIndex(params->getParam(name).toInt());

    connect(m_combo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int idx) {
                m_params->setParam(m_name, QVariant(idx));
                emit valueChanged(QVariant(idx));
            });
}
```

### 8.6 ParamEditBool (QCheckBox)

Used for `CFG_T_BOOL` parameters. Creates a `QCheckBox` checked when the parameter value is true.

```cpp
class ParamEditBool : public ParamEdit {
    Q_OBJECT
public:
    ParamEditBool(const QString &name, ConfigParams *params, QWidget *parent = nullptr);
    QVariant value() const override { return QVariant(m_checkBox->isChecked()); }
    void setValue(const QVariant &val) override {
        m_checkBox->setChecked(val.toBool());
    }

private:
    QCheckBox *m_checkBox;
};

ParamEditBool::ParamEditBool(const QString &name,
                             ConfigParams *params, QWidget *parent)
    : ParamEdit(name, params, parent)
{
    // For booleans, the checkbox IS the label
    m_label->hide();  // Hide the default label
    m_checkBox = new QCheckBox(params->getLongName(name), this);
    m_checkBox->setChecked(params->getParam(name).toBool());

    connect(m_checkBox, &QCheckBox::toggled,
            this, [this](bool checked) {
                m_params->setParam(m_name, QVariant(checked));
                emit valueChanged(QVariant(checked));
            });
}
```

### 8.7 ParamEditBitfield (Custom Bitfield Editor)

Used for `CFG_T_BITFIELD` parameters. Creates a group of checkboxes, one per named bit.

```cpp
class ParamEditBitfield : public ParamEdit {
    Q_OBJECT
public:
    ParamEditBitfield(const QString &name, ConfigParams *params, QWidget *parent = nullptr);
    QVariant value() const override { return QVariant(m_bitmask); }
    void setValue(const QVariant &val) override;

private:
    int m_bitmask = 0;
    QList<QCheckBox*> m_bitCheckBoxes;
    void updateBitmask();
};

ParamEditBitfield::ParamEditBitfield(const QString &name,
                                     ConfigParams *params, QWidget *parent)
    : ParamEdit(name, params, parent)
{
    QStringList bitNames = params->getBitBits(name);
    QVBoxLayout *bitLayout = new QVBoxLayout;

    m_bitmask = params->getParam(name).toInt();

    for (int i = 0; i < bitNames.size(); i++) {
        QCheckBox *cb = new QCheckBox(bitNames[i], this);
        cb->setChecked((m_bitmask >> i) & 1);

        connect(cb, &QCheckBox::toggled, this, [this]() {
            updateBitmask();
            m_params->setParam(m_name, QVariant(m_bitmask));
            emit valueChanged(QVariant(m_bitmask));
        });

        m_bitCheckBoxes.append(cb);
        bitLayout->addWidget(cb);
    }

    // Replace default editor widget with custom bitfield layout
    delete layout()->takeAt(1);  // Remove default widget
    layout()->addLayout(bitLayout);
}

void ParamEditBitfield::updateBitmask() {
    m_bitmask = 0;
    for (int i = 0; i < m_bitCheckBoxes.size(); i++) {
        if (m_bitCheckBoxes[i]->isChecked()) {
            m_bitmask |= (1 << i);
        }
    }
}
```

---

## 9. Configuration File I/O

VESC Tool provides comprehensive file I/O capabilities for configuration data, including XML import/export for backup and sharing, and C header export for firmware developers.

### 9.1 XML Config Export (Save to File)

The `ConfigParams::saveXml()` method serializes the current parameter map to an XML file. This preserves not only the parameter values but also the metadata structure, making the file self-describing and portable across VESC Tool versions.

```cpp
bool ConfigParams::saveXml(const QString &filename) const {
    QFile file(filename);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        qWarning() << "Cannot open file for writing:" << filename;
        return false;
    }

    QXmlStreamWriter xml(&file);
    xml.setAutoFormatting(true);
    xml.writeStartDocument();

    // Root element
    xml.writeStartElement("vescConfig");
    xml.writeAttribute("name", m_name);
    xml.writeAttribute("version", QString::number(m_version));

    // Write all parameter groups and their values
    for (const ParamGroup &group : m_groups) {
        xml.writeStartElement("configGroup");
        xml.writeAttribute("name", group.name);
        xml.writeTextElement("longName", group.longName);
        xml.writeTextElement("description", group.description);

        for (const QString &paramName : group.paramNames) {
            const ConfigParam &cp = m_meta[paramName];
            xml.writeStartElement("param");
            xml.writeAttribute("name", paramName);
            xml.writeTextElement("longName", cp.longName);

            // Write the value based on type
            switch (cp.type) {
            case CFG_T_DOUBLE:
                xml.writeTextElement("value",
                    QString::number(m_params[paramName].toDouble(), 'f', 6));
                break;
            case CFG_T_INT:
            case CFG_T_ENUM:
            case CFG_T_BITFIELD:
                xml.writeTextElement("value",
                    QString::number(m_params[paramName].toInt()));
                break;
            case CFG_T_BOOL:
                xml.writeTextElement("value",
                    m_params[paramName].toBool() ? "true" : "false");
                break;
            case CFG_T_QSTRING:
                xml.writeTextElement("value",
                    m_params[paramName].toString());
                break;
            }

            xml.writeEndElement();  // param
        }

        xml.writeEndElement();  // configGroup
    }

    xml.writeEndElement();  // vescConfig
    xml.writeEndDocument();

    file.close();
    return true;
}
```

**Example of an exported XML config file:**

```xml
<?xml version="1.0" encoding="UTF-8"?>
<vescConfig name="MCCONF" version="2">
  <configGroup name="motor_type">
    <longName>Motor Type</longName>
    <description>Motor type selection.</description>
    <param name="motor_type">
      <longName>Motor Type</longName>
      <value>1</value>
    </param>
  </configGroup>
  <configGroup name="foc">
    <longName>FOC Current Controller</longName>
    <description>FOC current loop parameters.</description>
    <param name="foc_current_kp">
      <longName>Current Kp</longName>
      <value>0.085000</value>
    </param>
    <param name="foc_current_ki">
      <longName>Current Ki</longName>
      <value>0.120000</value>
    </param>
  </configGroup>
  <configGroup name="limits">
    <longName>Limits</longName>
    <description>Current and speed limits.</description>
    <param name="l_current_max">
      <longName>Motor Current Max</longName>
      <value>15.000000</value>
    </param>
    <param name="l_current_min">
      <longName>Motor Current Min</longName>
      <value>-15.000000</value>
    </param>
    <param name="l_max_erpm">
      <longName>Max ERPM</longName>
      <value>80000.000000</value>
    </param>
  </configGroup>
</vescConfig>
```

### 9.2 XML Config Import (Load from File)

The `ConfigParams::loadXml()` method reads an XML file produced by `saveXml()` and updates the parameter map.

```cpp
bool ConfigParams::loadXml(const QString &filename) {
    QFile file(filename);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        qWarning() << "Cannot open file for reading:" << filename;
        return false;
    }

    QXmlStreamReader xml(&file);

    // Track which params we've loaded (for validation)
    QStringList loadedParams;

    while (!xml.atEnd() && !xml.hasError()) {
        xml.readNext();

        if (xml.isStartElement() && xml.name() == "param") {
            QString paramName = xml.attributes().value("name").toString();

            // Read until we find the <value> element
            QString value;
            while (!(xml.isEndElement() && xml.name() == "param")) {
                xml.readNext();
                if (xml.isStartElement() && xml.name() == "value") {
                    value = xml.readElementText();
                }
            }

            // Only update if the parameter exists in current config
            if (m_meta.contains(paramName)) {
                const ConfigParam &cp = m_meta[paramName];
                QVariant typedValue;

                switch (cp.type) {
                case CFG_T_DOUBLE:
                    typedValue = QVariant(value.toDouble());
                    break;
                case CFG_T_INT: case CFG_T_ENUM: case CFG_T_BITFIELD:
                    typedValue = QVariant(value.toInt());
                    break;
                case CFG_T_BOOL:
                    typedValue = QVariant(value == "true");
                    break;
                case CFG_T_QSTRING:
                    typedValue = QVariant(value);
                    break;
                }

                setParam(paramName, typedValue);
                loadedParams.append(paramName);
            } else {
                qWarning() << "Unknown parameter in imported XML:" << paramName;
            }
        }
    }

    if (xml.hasError()) {
        qWarning() << "XML parse error:" << xml.errorString();
        return false;
    }

    qInfo() << "Loaded" << loadedParams.size() << "parameters from" << filename;
    return true;
}
```

### 9.3 C Header Export (Generate #define Statements)

VESC Tool can generate a C header file containing `#define` constants that can be `#include`-d into firmware code for compile-time configuration. This is useful for developers who want to hard-code a known-good configuration.

```cpp
QString ConfigParams::generateHeaderDefines() const {
    QString result;
    result += "// Auto-generated by VESC Tool\n";
    result += "// Configuration: " + m_name + "\n";
    result += "// Generated: " + QDateTime::currentDateTime().toString() + "\n\n";

    for (auto it = m_params.constBegin(); it != m_params.constEnd(); ++it) {
        const ConfigParam &cp = m_meta[it.key()];
        if (cp.cDefine.isEmpty()) continue;

        result += "#ifndef " + cp.cDefine + "\n";

        switch (cp.type) {
        case CFG_T_DOUBLE:
            result += QStringLiteral("#define  %1  %2\n")
                .arg(cp.cDefine, QString::number(it.value().toDouble(), 'f', 8));
            break;
        case CFG_T_INT:
        case CFG_T_ENUM:
        case CFG_T_BITFIELD:
            result += QStringLiteral("#define  %1  %2\n")
                .arg(cp.cDefine, QString::number(it.value().toInt()));
            break;
        case CFG_T_BOOL:
            result += QStringLiteral("#define  %1  %2\n")
                .arg(cp.cDefine, it.value().toBool() ? "1" : "0");
            break;
        default:
            break;
        }

        result += "#endif\n";
    }

    return result;
}
```

**Example output:**

```c
// Auto-generated by VESC Tool
// Configuration: MCCONF

#ifndef MCCONF_MOTOR_TYPE
#define  MCCONF_MOTOR_TYPE  1
#endif
#ifndef MCCONF_L_CURRENT_MAX
#define  MCCONF_L_CURRENT_MAX  15.00000000
#endif
#ifndef MCCONF_L_CURRENT_MIN
#define  MCCONF_L_CURRENT_MIN  -15.00000000
#endif
#ifndef MCCONF_FOC_CURRENT_KP
#define  MCCONF_FOC_CURRENT_KP  0.08500000
#endif
```

### 9.4 Motor Configuration Backup (XML)

VESC Tool automatically creates XML backups of motor configurations when performing firmware updates or factory resets. The backup workflow is:

1. Read the current configuration from the firmware (`COMM_GET_MCCONF`)
2. Export to XML using `saveXml()`
3. Save the file to a timestamped backup directory:
   - Windows: `%APPDATA%/VESC Tool/backups/`
   - Linux: `~/.config/VESC Tool/backups/`
   - macOS: `~/Library/Application Support/VESC Tool/backups/`
4. Proceed with the firmware update or reset

```cpp
void VESCTool::backupMotorConfig() {
    // Create backup directory
    QString backupDir = QStandardPaths::writableLocation(
        QStandardPaths::AppDataLocation) + "/backups";
    QDir().mkpath(backupDir);

    // Generate filename with timestamp
    QString timestamp = QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss");
    QString filename = backupDir + "/mcconf_" + timestamp + ".xml";

    // Save the current configuration
    if (m_mcConfigParams->saveXml(filename)) {
        qInfo() << "Motor configuration backed up to" << filename;
    } else {
        qWarning() << "Failed to backup motor configuration";
    }
}
```

### 9.5 Application Configuration Backup (XML)

Application configuration (APPCONF) follows the same backup pattern.

```cpp
void VESCTool::backupAppConfig() {
    QString backupDir = QStandardPaths::writableLocation(
        QStandardPaths::AppDataLocation) + "/backups";
    QDir().mkpath(backupDir);

    QString timestamp = QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss");
    QString filename = backupDir + "/appconf_" + timestamp + ".xml";

    if (m_appConfigParams->saveXml(filename)) {
        qInfo() << "Application configuration backed up to" << filename;
    }
}
```

---

## 10. Complete MCCONF Parameter Reference

This section provides a comprehensive reference for ALL parameters in the `mc_configuration` structure, organized by functional group as they appear in the XML definition and VESC Tool GUI.

### 10.1 Motor Type Settings

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `motor_type` | CFG_T_ENUM | 0 | 0 | 3 | Motor type: 0=None, 1=FOC, 2=BLDC, 3=PMSM, 4=Induction |
| `sensor_mode` | CFG_T_ENUM | 0 | 0 | 3 | Sensor mode: 0=Sensorless, 1=Hall, 2=Encoder, 3=Hybrid |
| `control_mode` | CFG_T_ENUM | 0 | 0 | 4 | Control mode: 0=Duty, 1=Current, 2=Speed, 3=Position, 4=Current+Speed |
| `foc_current_kp` | CFG_T_DOUBLE | 0.05 | 0.0 | 1.0 | FOC current controller proportional gain for Q-axis |
| `foc_current_ki` | CFG_T_DOUBLE | 0.10 | 0.0 | 1.0 | FOC current controller integral gain for Q-axis |
| `foc_current_kp_d` | CFG_T_DOUBLE | 0.05 | 0.0 | 1.0 | FOC current controller proportional gain for D-axis |
| `foc_current_ki_d` | CFG_T_DOUBLE | 0.10 | 0.0 | 1.0 | FOC current controller integral gain for D-axis |

### 10.2 FOC Current Controller Parameters

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `foc_current_kp` | CFG_T_DOUBLE | 0.05 | 0.0 | 1.0 | Q-axis current proportional gain |
| `foc_current_ki` | CFG_T_DOUBLE | 0.10 | 0.0 | 1.0 | Q-axis current integral gain |
| `foc_current_kp_d` | CFG_T_DOUBLE | 0.05 | 0.0 | 1.0 | D-axis current proportional gain |
| `foc_current_ki_d` | CFG_T_DOUBLE | 0.10 | 0.0 | 1.0 | D-axis current integral gain |
| `foc_motor_l` | CFG_T_DOUBLE | 0.000013 | 0.0 | 0.1 | Motor phase inductance (Henry), used for decoupling |
| `foc_motor_r` | CFG_T_DOUBLE | 0.045 | 0.0 | 1.0 | Motor phase resistance (Ohms), used for decoupling |
| `foc_motor_flux_linkage` | CFG_T_DOUBLE | 0.005 | 0.0 | 1.0 | Motor flux linkage (Weber), used for MTPA/field weakening |
| `foc_observer_gain` | CFG_T_DOUBLE | 0.5 | 0.0 | 10.0 | Flux observer gain |
| `foc_observer_gain_slow` | CFG_T_DOUBLE | 0.1 | 0.0 | 10.0 | Slow flux observer gain (used at low speed) |
| `foc_phase_filter_const` | CFG_T_DOUBLE | 0.5 | 0.0 | 1.0 | Phase voltage filter constant |
| `foc_pll_kp` | CFG_T_DOUBLE | 100.0 | 0.0 | 10000.0 | FOC PLL proportional gain |
| `foc_pll_ki` | CFG_T_DOUBLE | 500.0 | 0.0 | 10000.0 | FOC PLL integral gain |
| `foc_sample_rate` | CFG_T_INT | 1 | 1 | 16 | Current control sample rate divider (1 = fastest) |
| `foc_svm_mode` | CFG_T_ENUM | 0 | 0 | 2 | SVPWM mode: 0=Standard, 1=Modulation, 2=Mixed |
| `foc_dead_time` | CFG_T_INT | 50 | 0 | 1000 | Dead time inserted in PWM (nanoseconds) |
| `foc_min_pulse_width` | CFG_T_INT | 0 | 0 | 1000 | Minimum PWM pulse width (nanoseconds) |
| `foc_offsets_calib_on_boot` | CFG_T_BOOL | true | - | - | Calibrate ADC offsets on boot |
| `foc_offsets_current` | CFG_T_DOUBLE | 0.0 | -1.0 | 1.0 | Current offset calibration value |
| `foc_offsets_voltage` | CFG_T_DOUBLE | 0.0 | -1.0 | 1.0 | Voltage offset calibration value |
| `foc_offsets_voltage_d` | CFG_T_DOUBLE | 0.0 | -1.0 | 1.0 | D-axis voltage offset calibration |
| `foc_offsets_voltage_q` | CFG_T_DOUBLE | 0.0 | -1.0 | 1.0 | Q-axis voltage offset calibration |
| `foc_hall_table` | CFG_T_BITFIELD | 0 | 0 | 255 | Hall sensor electrical position mapping table |
| `foc_hall_interp` | CFG_T_DOUBLE | 0.1 | 0.0 | 1.0 | Hall sensor interpolation coefficient |

### 10.3 Speed PID Parameters

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `pid_speed_kp` | CFG_T_DOUBLE | 5.0 | 0.0 | 500.0 | Speed controller proportional gain |
| `pid_speed_ki` | CFG_T_DOUBLE | 0.5 | 0.0 | 500.0 | Speed controller integral gain |
| `pid_speed_kd` | CFG_T_DOUBLE | 0.0 | 0.0 | 100.0 | Speed controller derivative gain |
| `pid_speed_ilim` | CFG_T_DOUBLE | 1000.0 | 0.0 | 100000.0 | Speed controller integral limit (clamp) |
| `pid_speed_erpm_per_sec` | CFG_T_DOUBLE | 1000.0 | 0.1 | 1000000.0 | ERPM per second scaling factor |
| `pid_speed_ramp_rate` | CFG_T_DOUBLE | 10000.0 | 0.0 | 1000000.0 | Speed ramp rate limit (ERPM/s) |
| `pid_speed_ff_ramp_rate` | CFG_T_DOUBLE | 10000.0 | 0.0 | 1000000.0 | Speed feed-forward ramp rate |
| `pid_speed_ff_const_on_err` | CFG_T_DOUBLE | 0.0 | 0.0 | 1.0 | Feed-forward constant applied on error |
| `pid_speed_ff_const` | CFG_T_DOUBLE | 0.0 | -1.0 | 1.0 | Speed feed-forward constant |
| `pid_speed_ff_erpm` | CFG_T_DOUBLE | 10000.0 | 0.0 | 1000000.0 | ERPM for feed-forward calibration |
| `pid_speed_ff_smooth` | CFG_T_DOUBLE | 0.0 | 0.0 | 1.0 | Speed feed-forward smooth factor |
| `pid_speed_ff_range` | CFG_T_DOUBLE | 0.0 | 0.0 | 1.0 | Speed feed-forward range |

### 10.4 Position PID Parameters

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `pid_pos_kp` | CFG_T_DOUBLE | 20.0 | 0.0 | 500.0 | Position controller proportional gain |
| `pid_pos_ki` | CFG_T_DOUBLE | 0.0 | 0.0 | 500.0 | Position controller integral gain |
| `pid_pos_kd` | CFG_T_DOUBLE | 0.0 | 0.0 | 100.0 | Position controller derivative gain |
| `pid_pos_ilim` | CFG_T_DOUBLE | 0.0 | 0.0 | 100000.0 | Position controller integral limit |
| `pid_pos_erpm_per_deg` | CFG_T_DOUBLE | 100.0 | 0.1 | 100000.0 | ERPM per degree scaling factor |
| `pid_pos_ramp_rate` | CFG_T_DOUBLE | 10000.0 | 0.0 | 1000000.0 | Position ramp rate limit (deg/s) |
| `pid_pos_ff_const` | CFG_T_DOUBLE | 0.0 | -1.0 | 1.0 | Position feed-forward constant |
| `pid_pos_ff_range` | CFG_T_DOUBLE | 0.0 | 0.0 | 1.0 | Position feed-forward range |
| `pid_pos_angle_limit` | CFG_T_DOUBLE | 0.0 | 0.0 | 360.0 | Position angle limit (0 = disabled) |
| `pid_pos_angle_limit_mode` | CFG_T_ENUM | 0 | 0 | 2 | Angle limit mode: 0=Off, 1=Soft, 2=Hard |

### 10.5 Current Limits

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `l_current_max` | CFG_T_DOUBLE | 10.0 | 0.0 | 200.0 | Maximum motor current (Amperes), positive direction |
| `l_current_min` | CFG_T_DOUBLE | -10.0 | -200.0 | 0.0 | Minimum motor current (Amperes), negative direction |
| `l_in_current_max` | CFG_T_DOUBLE | 10.0 | 0.0 | 200.0 | Maximum input/battery current (Amperes) |
| `l_in_current_min` | CFG_T_DOUBLE | -10.0 | -200.0 | 0.0 | Minimum input/battery current, negative = charging |
| `lo_current_max` | CFG_T_DOUBLE | 10.0 | 0.0 | 200.0 | Absolute maximum motor current limit (hard limiter) |
| `lo_current_min` | CFG_T_DOUBLE | -10.0 | -200.0 | 0.0 | Absolute minimum motor current limit (hard limiter) |

### 10.6 Speed Limits

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `l_max_erpm` | CFG_T_DOUBLE | 60000.0 | 1000.0 | 300000.0 | Maximum electrical RPM (hard limit) |
| `l_min_erpm` | CFG_T_DOUBLE | -60000.0 | -300000.0 | -1000.0 | Minimum electrical RPM (hard limit, negative) |
| `l_max_erpm_fbrake` | CFG_T_DOUBLE | 60000.0 | 1000.0 | 300000.0 | Maximum ERPM for flux braking |
| `l_max_erpm_fbrake_cc` | CFG_T_DOUBLE | 60000.0 | 1000.0 | 300000.0 | Max ERPM for flux braking with current control |
| `sl_min_erpm` | CFG_T_DOUBLE | 500.0 | 0.0 | 5000.0 | Minimum sensorless ERPM for observer operation |
| `sl_min_erpm_pp` | CFG_T_DOUBLE | 500.0 | 0.0 | 5000.0 | Min sensorless ERPM per pole pair |
| `sl_max_erpm` | CFG_T_DOUBLE | 60000.0 | 1000.0 | 300000.0 | Maximum sensorless ERPM |

### 10.7 Voltage and Duty Limits

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `l_min_vin` | CFG_T_DOUBLE | 8.0 | 0.0 | 60.0 | Minimum input voltage (undervoltage cutoff) |
| `l_max_vin` | CFG_T_DOUBLE | 57.0 | 0.0 | 60.0 | Maximum input voltage (overvoltage cutoff) |
| `l_min_duty` | CFG_T_DOUBLE | 0.0 | -1.0 | 1.0 | Minimum duty cycle |
| `l_max_duty` | CFG_T_DOUBLE | 1.0 | 0.0 | 1.0 | Maximum duty cycle (1.0 = 100%) |

### 10.8 Temperature Limits

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `l_temp_mos_max` | CFG_T_DOUBLE | 80.0 | 20.0 | 150.0 | MOSFET over-temperature shutdown threshold (degC) |
| `l_temp_motor_max` | CFG_T_DOUBLE | 100.0 | 20.0 | 200.0 | Motor over-temperature shutdown threshold (degC) |
| `l_temp_mos_start` | CFG_T_DOUBLE | 60.0 | 20.0 | 150.0 | MOSFET derating start temperature (degC) |
| `l_temp_motor_start` | CFG_T_DOUBLE | 80.0 | 20.0 | 200.0 | Motor derating start temperature (degC) |
| `l_temp_mos_end` | CFG_T_DOUBLE | 100.0 | 20.0 | 150.0 | MOSFET derating end temperature (degC) |
| `l_temp_motor_end` | CFG_T_DOUBLE | 120.0 | 20.0 | 200.0 | Motor derating end temperature (degC) |

### 10.9 Sensorless Parameters

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `sl_observer_type` | CFG_T_ENUM | 0 | 0 | 2 | Sensorless observer type: 0=Flux linkage, 1=Back EMF, 2=Extended |
| `sl_observer_gain` | CFG_T_DOUBLE | 0.5 | 0.0 | 10.0 | Sensorless observer gain |
| `sl_observer_gain_slow` | CFG_T_DOUBLE | 0.1 | 0.0 | 10.0 | Sensorless observer slow gain (low speed) |
| `sl_phase_filter_const` | CFG_T_DOUBLE | 0.5 | 0.0 | 1.0 | Sensorless phase filter constant |
| `sl_cycl_int_limit` | CFG_T_DOUBLE | 1000.0 | 0.0 | 100000.0 | Sensorless cycle integral limit |
| `sl_pll_kp` | CFG_T_DOUBLE | 100.0 | 0.0 | 10000.0 | Sensorless PLL proportional gain |
| `sl_pll_ki` | CFG_T_DOUBLE | 500.0 | 0.0 | 10000.0 | Sensorless PLL integral gain |
| `sl_openloop_rpm` | CFG_T_DOUBLE | 300.0 | 0.0 | 5000.0 | Open loop startup RPM |
| `sl_openloop_rpm_diff` | CFG_T_DOUBLE | 50.0 | 0.0 | 1000.0 | Open loop RPM delta for transition detection |
| `sl_openloop_time` | CFG_T_DOUBLE | 0.5 | 0.0 | 10.0 | Open loop startup duration (seconds) |
| `sl_openloop_time_rpm_ramp` | CFG_T_DOUBLE | 0.25 | 0.0 | 10.0 | RPM ramp time during open loop (seconds) |
| `sl_openloop_current` | CFG_T_DOUBLE | 5.0 | 0.0 | 50.0 | Open loop startup current (Amperes) |
| `sl_openloop_current_range` | CFG_T_DOUBLE | 2.0 | 0.0 | 50.0 | Open loop current range (Amperes) |

### 10.10 Hall Sensor Parameters

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `hall_extra_samples` | CFG_T_INT | 5 | 0 | 100 | Number of extra samples for hall sensor filtering |
| `hall_table[0]` | CFG_T_INT | 0 | 0 | 7 | Hall state to electrical angle mapping, sector 0 |
| `hall_table[1]` | CFG_T_INT | 0 | 0 | 7 | Hall state to electrical angle mapping, sector 1 |
| `hall_table[2]` | CFG_T_INT | 0 | 0 | 7 | Hall state to electrical angle mapping, sector 2 |
| `hall_table[3]` | CFG_T_INT | 0 | 0 | 7 | Hall state to electrical angle mapping, sector 3 |
| `hall_table[4]` | CFG_T_INT | 0 | 0 | 7 | Hall state to electrical angle mapping, sector 4 |
| `hall_table[5]` | CFG_T_INT | 0 | 0 | 7 | Hall state to electrical angle mapping, sector 5 |
| `hall_table[6]` | CFG_T_INT | 0 | 0 | 7 | Hall state to electrical angle mapping, sector 6 |
| `hall_table[7]` | CFG_T_INT | 0 | 0 | 7 | Hall state to electrical angle mapping, sector 7 |
| `hall_interp` | CFG_T_DOUBLE | 0.1 | 0.0 | 1.0 | Hall sensor interpolation coefficient |
| `hall_dir` | CFG_T_ENUM | 0 | 0 | 1 | Hall sensor direction: 0=Normal, 1=Reversed |

### 10.11 Encoder Parameters

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `encoder_mode` | CFG_T_ENUM | 0 | 0 | 9 | Encoder mode: 0=ABI, 1=AS5045/AS5048 SPI, 2=AS5047 SPI, 3=MT6816, 4=MA702, 5=TS5700, 6=Hall, 7=Huebner, 8=I2C, 9=Custom |
| `encoder_cpr` | CFG_T_INT | 8192 | 1 | 2000000 | Encoder counts per mechanical revolution |
| `encoder_offset` | CFG_T_DOUBLE | 0.0 | -360.0 | 360.0 | Encoder electrical offset (degrees) |
| `encoder_ratio` | CFG_T_DOUBLE | 1.0 | 0.01 | 100.0 | Encoder gear ratio (mechanical / encoder turns) |
| `encoder_inverted` | CFG_T_BOOL | false | - | - | Invert encoder direction |
| `encoder_use_index` | CFG_T_BOOL | false | - | - | Use encoder index signal for zero reference |
| `encoder_pre_offset` | CFG_T_DOUBLE | 0.0 | -360.0 | 360.0 | Pre-calibration offset (degrees) |
| `encoder_post_offset` | CFG_T_DOUBLE | 0.0 | -360.0 | 360.0 | Post-calibration offset (degrees) |
| `encoder_sin_cos_filter` | CFG_T_DOUBLE | 0.0 | 0.0 | 1.0 | SIN/COS encoder filter constant |
| `encoder_sin_cos_max_error` | CFG_T_DOUBLE | 0.1 | 0.0 | 1.0 | Max SIN/COS error before fault |

### 10.12 SVPWM Parameters

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `svpwm_mode` | CFG_T_ENUM | 0 | 0 | 2 | SVPWM modulation mode: 0=Standard, 1=Third harmonic, 2=Space vector |
| `dead_time` | CFG_T_INT | 50 | 0 | 1000 | Dead time (nanoseconds) |
| `min_pulse_width` | CFG_T_INT | 0 | 0 | 1000 | Minimum pulse width (nanoseconds) |
| `svpwm_comp` | CFG_T_ENUM | 0 | 0 | 2 | SVPWM compensation: 0=Off, 1=Voltage, 2=Timing |

### 10.13 Motor-Specific Electrical Parameters

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `m_pole_pairs` | CFG_T_INT | 7 | 1 | 128 | Motor pole pairs |
| `m_phase_resistance` | CFG_T_DOUBLE | 0.045 | 0.001 | 1.0 | Phase-to-phase resistance (Ohms) |
| `m_phase_inductance` | CFG_T_DOUBLE | 0.000013 | 0.000001 | 0.1 | Phase-to-phase inductance (Henry) |
| `m_flux_linkage` | CFG_T_DOUBLE | 0.005 | 0.0 | 1.0 | Motor flux linkage (Weber) |
| `m_winding_type` | CFG_T_ENUM | 0 | 0 | 1 | Winding type: 0=Star (Wye), 1=Delta |
| `m_mass` | CFG_T_DOUBLE | 0.0 | 0.0 | 1000.0 | Rotor mass (kg) for inertia compensation |
| `m_inertia` | CFG_T_DOUBLE | 0.0 | 0.0 | 1000.0 | Rotor inertia (kg*m^2) |

### 10.14 Flux Braking Parameters

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `fbrake_current_max` | CFG_T_DOUBLE | 0.0 | 0.0 | 200.0 | Maximum flux braking current (0 = disabled) |
| `fbrake_current_min` | CFG_T_DOUBLE | 0.0 | -200.0 | 0.0 | Minimum flux braking current |
| `fbrake_erpm` | CFG_T_DOUBLE | 50000.0 | 0.0 | 300000.0 | ERPM threshold for flux braking |
| `fbrake_erpm_hyst` | CFG_T_DOUBLE | 5000.0 | 0.0 | 50000.0 | Flux braking hysteresis (ERPM) |

## 11. Complete APPCONF Parameter Reference

This section provides a comprehensive reference for ALL parameters in the `app_configuration` structure.

### 11.1 General Application Settings

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `controller_id` | CFG_T_INT | 0 | 0 | 255 | VESC CAN bus node ID |
| `timeout_msec` | CFG_T_INT | 1000 | 10 | 60000 | Communication timeout (milliseconds) |
| `timeout_brake_current` | CFG_T_DOUBLE | 0.0 | -200.0 | 200.0 | Brake current applied on timeout |
| `timeout_duty` | CFG_T_DOUBLE | 0.0 | -1.0 | 1.0 | Duty cycle applied on timeout |
| `timeout_rpm` | CFG_T_DOUBLE | 0.0 | -300000.0 | 300000.0 | ERPM setpoint on timeout |
| `timeout_current` | CFG_T_DOUBLE | 0.0 | -200.0 | 200.0 | Current setpoint on timeout |
| `timeout_position` | CFG_T_DOUBLE | 0.0 | -360000.0 | 360000.0 | Position setpoint on timeout (degrees) |

### 11.2 PPM (Pulse Position Modulation) Configuration

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `ppm_control_type` | CFG_T_ENUM | 0 | 0 | 4 | PPM control type: 0=Disabled, 1=Current, 2=Speed, 3=Position, 4=Duty |
| `ppm_timeout` | CFG_T_INT | 1000 | 10 | 60000 | PPM signal timeout (ms) |
| `ppm_conf` | CFG_T_DOUBLE | 0.5 | 0.0 | 1.0 | PPM pulse config (varies by mode) |
| `ppm_min` | CFG_T_DOUBLE | 1.0 | 0.5 | 2.5 | Minimum PPM pulse length (ms) |
| `ppm_max` | CFG_T_DOUBLE | 2.0 | 0.5 | 2.5 | Maximum PPM pulse length (ms) |
| `ppm_center` | CFG_T_DOUBLE | 1.5 | 0.5 | 2.5 | Center/neutral PPM pulse length (ms) |
| `ppm_median_filter` | CFG_T_INT | 5 | 0 | 100 | PPM median filter sample count |
| `ppm_safe_start` | CFG_T_BOOL | true | - | - | Require safe start sequence (low pulse before arm) |
| `ppm_ramp_time` | CFG_T_DOUBLE | 0.5 | 0.0 | 10.0 | PPM ramp time (seconds) |
| `ppm_hyst` | CFG_T_DOUBLE | 0.02 | 0.0 | 1.0 | PPM hysteresis around center |

### 11.3 ADC Configuration

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `adc_control_type` | CFG_T_ENUM | 0 | 0 | 4 | ADC control type: 0=Disabled, 1=Current, 2=Speed, 3=Position, 4=Duty |
| `adc_timeout` | CFG_T_INT | 1000 | 10 | 60000 | ADC signal timeout (ms) |
| `adc_conf` | CFG_T_DOUBLE | 0.5 | 0.0 | 1.0 | ADC voltage config |
| `adc_min` | CFG_T_DOUBLE | 0.3 | 0.0 | 5.0 | Minimum ADC voltage (V) |
| `adc_max` | CFG_T_DOUBLE | 4.7 | 0.0 | 5.0 | Maximum ADC voltage (V) |
| `adc_center` | CFG_T_DOUBLE | 2.5 | 0.0 | 5.0 | Center ADC voltage (V) |
| `adc_median_filter` | CFG_T_INT | 5 | 0 | 100 | ADC median filter sample count |
| `adc_safe_start` | CFG_T_BOOL | true | - | - | Require safe start sequence |
| `adc_ramp_time` | CFG_T_DOUBLE | 0.5 | 0.0 | 10.0 | ADC ramp time (seconds) |
| `adc_hyst` | CFG_T_DOUBLE | 0.02 | 0.0 | 1.0 | ADC hysteresis around center (V) |

### 11.4 NRF24L01 Configuration

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `nrf_speed` | CFG_T_ENUM | 0 | 0 | 2 | NRF data rate: 0=250kbps, 1=1Mbps, 2=2Mbps |
| `nrf_power` | CFG_T_ENUM | 3 | 0 | 3 | NRF power: 0=-18dBm, 1=-12dBm, 2=-6dBm, 3=0dBm |
| `nrf_retry_delay` | CFG_T_INT | 500 | 100 | 4000 | NRF retry delay (microseconds) |
| `nrf_retries` | CFG_T_INT | 15 | 0 | 255 | NRF max retry count |
| `nrf_channel` | CFG_T_INT | 76 | 0 | 125 | NRF RF channel |
| `nrf_address` | CFG_T_INT | 0 | 0 | 0xFFFFFFFF | NRF pipe address |
| `nrf_send_crc` | CFG_T_BOOL | true | - | - | Enable CRC on NRF packets |
| `nrf_auto_status` | CFG_T_BOOL | true | - | - | Auto-send status via NRF |
| `nrf_ext_antenna` | CFG_T_BOOL | false | - | - | Use external antenna |

### 11.5 CAN Bus Configuration

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `send_can_status` | CFG_T_BOOL | true | - | - | Enable CAN status message transmission |
| `send_can_status_rate_hz` | CFG_T_INT | 50 | 1 | 1000 | CAN status message rate (Hz) |
| `can_baud_rate` | CFG_T_ENUM | 0 | 0 | 7 | CAN baud rate: 0=125k, 1=250k, 2=500k, 3=1M, etc. |
| `can_auto_retransmit` | CFG_T_BOOL | true | - | - | Enable CAN auto-retransmit |
| `can_send_config` | CFG_T_BOOL | false | - | - | Send configuration via CAN on boot |

### 11.6 UART Configuration

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `uart_baud_rate` | CFG_T_INT | 115200 | 9600 | 3000000 | UART baud rate (bps) |
| `uart_timeout` | CFG_T_INT | 1000 | 10 | 60000 | UART timeout (ms) |
| `uart_control_type` | CFG_T_ENUM | 0 | 0 | 2 | UART control: 0=Disabled, 1=VESC protocol, 2=Simple |

### 11.7 Nunchuk / Remote Configuration

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `app_chuck_type` | CFG_T_ENUM | 0 | 0 | 2 | Nunchuk type: 0=Disabled, 1=Wii, 2=Analog |
| `app_chuck_deadband` | CFG_T_DOUBLE | 0.1 | 0.0 | 0.5 | Nunchuk joystick deadband |
| `app_chuck_speed` | CFG_T_DOUBLE | 0.5 | 0.0 | 1.0 | Nunchuk max speed multiplier |
| `app_chuck_curve_acc` | CFG_T_INT | 10 | 1 | 100 | Nunchuk acceleration curve value |
| `app_chuck_curve_brake` | CFG_T_INT | 10 | 1 | 100 | Nunchuk braking curve value |
| `app_chuck_ramp_time` | CFG_T_DOUBLE | 0.3 | 0.0 | 10.0 | Nunchuk ramp time (s) |
| `app_chuck_joy_speed` | CFG_T_DOUBLE | 0.5 | 0.0 | 1.0 | Nunchuk joystick speed multiplier |
| `app_chuck_joy_acc` | CFG_T_DOUBLE | 0.5 | 0.0 | 1.0 | Nunchuk joystick acceleration multiplier |

### 11.8 Balance Mode Parameters

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `app_balance_mode` | CFG_T_BOOL | false | - | - | Enable self-balancing mode |
| `app_balance_angle_p` | CFG_T_DOUBLE | 0.5 | 0.0 | 100.0 | Balance angle proportional gain |
| `app_balance_angle_i` | CFG_T_DOUBLE | 0.1 | 0.0 | 100.0 | Balance angle integral gain |
| `app_balance_angle_d` | CFG_T_DOUBLE | 0.0 | 0.0 | 50.0 | Balance angle derivative gain |
| `app_balance_current_kp` | CFG_T_DOUBLE | 100.0 | 0.0 | 10000.0 | Balance current Kp |
| `app_balance_current_ki` | CFG_T_DOUBLE | 0.0 | 0.0 | 1000.0 | Balance current Ki |
| `app_balance_roll` | CFG_T_DOUBLE | 0.0 | -90.0 | 90.0 | Roll compensation angle (degrees) |
| `app_balance_pitch` | CFG_T_DOUBLE | 0.0 | -90.0 | 90.0 | Pitch compensation angle (degrees) |
| `app_balance_wheel_radius` | CFG_T_DOUBLE | 0.05 | 0.01 | 1.0 | Balance wheel radius (m) |
| `app_balance_pwm_frequency` | CFG_T_INT | 1000 | 100 | 10000 | Balance PWM update frequency (Hz) |

### 11.9 Application Signals and Settings

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `app_signal1` | CFG_T_INT | 0 | -32768 | 32767 | General purpose application signal 1 |
| `app_signal2` | CFG_T_INT | 0 | -32768 | 32767 | General purpose application signal 2 |
| `app_signal3` | CFG_T_INT | 0 | -32768 | 32767 | General purpose application signal 3 |
| `app_setting1` | CFG_T_DOUBLE | 0.0 | -1e6 | 1e6 | General purpose application setting 1 |
| `app_setting2` | CFG_T_DOUBLE | 0.0 | -1e6 | 1e6 | General purpose application setting 2 |
| `app_setting3` | CFG_T_DOUBLE | 0.0 | -1e6 | 1e6 | General purpose application setting 3 |
| `app_setting4` | CFG_T_DOUBLE | 0.0 | -1e6 | 1e6 | General purpose application setting 4 |
| `app_setting5` | CFG_T_DOUBLE | 0.0 | -1e6 | 1e6 | General purpose application setting 5 |
| `app_setting6` | CFG_T_DOUBLE | 0.0 | -1e6 | 1e6 | General purpose application setting 6 |

### 11.10 Power and Battery Settings

| Parameter Name | Type | Default | Min | Max | Description |
|---------------|------|---------|-----|-----|-------------|
| `battery_type` | CFG_T_ENUM | 0 | 0 | 4 | Battery type: 0=Custom, 1=LiPo, 2=LiFePO4, 3=Lead Acid, 4=NiMH |
| `battery_cells` | CFG_T_INT | 6 | 1 | 32 | Number of battery cells in series |
| `battery_capacity` | CFG_T_DOUBLE | 5000.0 | 0.0 | 100000.0 | Battery capacity (mAh) |
| `battery_current_max` | CFG_T_DOUBLE | 10.0 | 0.0 | 200.0 | Max battery discharge current (A) |
| `battery_current_min` | CFG_T_DOUBLE | -5.0 | -200.0 | 0.0 | Max battery charge current (A, negative) |
| `battery_voltage_min` | CFG_T_DOUBLE | 3.0 | 0.0 | 60.0 | Min cell voltage (V, undervoltage cutoff) |
| `battery_voltage_max` | CFG_T_DOUBLE | 4.2 | 0.0 | 60.0 | Max cell voltage (V, overvoltage cutoff) |
| `battery_voltage_start` | CFG_T_DOUBLE | 3.3 | 0.0 | 60.0 | Voltage to start charging |

---

## 12. How to Design Your Own Config System

After understanding the VESC configuration architecture in depth, you may want to design your own parameter system for a custom motor controller project. This section compares approaches and provides concrete recommendations.

### 12.1 Comparison: XML vs JSON vs Protocol Buffers

| Aspect | XML (VESC approach) | JSON | Protocol Buffers (protobuf) |
|--------|---------------------|------|-----------------------------|
| **Human Readable** | Yes (with formatting) | Yes (compact) | No (binary) |
| **Schema Definition** | DTD/XSD built-in | No native schema (JSON Schema external) | `.proto` files required |
| **Code Generation** | Custom Python (confgenerator) | Many tools (quicktype, etc.) | `protoc` compiler |
| **Binary Size** | Large (verbose text) | Medium | Very small |
| **Parsing Speed** | Slow | Fast | Very fast |
| **Metadata Support** | Rich (min, max, step, unit, etc.) | Requires custom convention | Requires custom extensions |
| **Backward Compat** | Manual versioning | Manual versioning | Built-in field evolution |
| **Tooling** | Qt QXmlStreamReader | QJsonDocument / nlohmann | libprotobuf / nanopb |
| **MCU Memory Usage** | N/A (tool-side only) | N/A (tool-side only) | Very low (nanopb) |
| **Learning Curve** | Moderate | Low | Moderate |

### 12.2 Detailed Analysis of Each Approach

#### XML (VESC's Choice)

VESC uses XML for two distinct purposes:
1. **Parameter metadata definition** (parameters_mcconf.xml) -- defines types, ranges, groups, serialization
2. **Configuration export** (saveXml/loadXml) -- user-facing backup/restore

**Strengths:**
- Self-describing XML files can be edited by hand in any text editor
- Qt has excellent XML support via `QXmlStreamReader`/`QXmlStreamWriter`
- Group hierarchy maps naturally to tree views in the GUI
- Rich metadata (min, max, step, unit, description) is natively supported

**Weaknesses:**
- Verbose syntax, large file sizes
- No built-in type safety (everything is text)
- XML parsing is slower than JSON
- Custom code generation tool (confgenerator) is needed

#### JSON

JSON is a natural alternative to XML for configuration data. It is more compact and faster to parse.

**Example JSON config schema:**

```json
{
  "configFormat": "MCCONF",
  "version": 2,
  "groups": [
    {
      "name": "foc",
      "longName": "FOC Current Controller",
      "params": [
        {
          "name": "foc_current_kp",
          "type": "double",
          "min": 0.0,
          "max": 1.0,
          "unit": "A",
          "default": 0.05
        },
        {
          "name": "foc_current_ki",
          "type": "double",
          "min": 0.0,
          "max": 1.0,
          "default": 0.1
        }
      ]
    }
  ]
}
```

**Strengths:**
- More compact than XML (30-50% less bytes)
- Faster to parse (no namespace resolution, no entity expansion)
- Native support in Qt (`QJsonDocument`) and most other frameworks
- Good for REST API integration

**Weaknesses:**
- No built-in schema validation (though JSON Schema exists)
- No native comment support in standard JSON
- Less mature tooling for code generation compared to protobuf

#### Protocol Buffers

For firmware-heavy projects where configuration needs to be transmitted efficiently over CAN or other constrained links, Protocol Buffers (specifically nanopb for MCUs) is an excellent choice.

**Example .proto definition:**

```protobuf
syntax = "proto3";

package vescconfig;

message McConfiguration {
    uint32 signature = 1;
    uint32 version = 2;

    // Motor type
    enum MotorType {
        NONE = 0;
        FOC = 1;
        BLDC = 2;
        PMSM = 3;
    }
    MotorType motor_type = 3;

    // Current limits
    double l_current_max = 4;
    double l_current_min = 5;
    double l_in_current_max = 6;
    double l_in_current_min = 7;

    // FOC gains
    double foc_current_kp = 8;
    double foc_current_ki = 9;

    // Speed PID
    double pid_speed_kp = 10;
    double pid_speed_ki = 11;
    double pid_speed_kd = 12;

    // New fields can be added without breaking old parsers
    double l_temp_mos_max = 13;
}
```

**Strengths:**
- Smallest binary size (field numbers are varint-encoded)
- Built-in forward/backward compatibility (field numbers)
- Auto-generated serialization/deserialization code
- Excellent for CAN bus where bandwidth is limited
- `nanopb` generates very compact C code for MCUs

**Weaknesses:**
- Binary format is not human-readable (requires a decoder)
- No built-in metadata (min, max, step, unit) -- must be provided separately
- .proto files add a build dependency (protoc compiler)
- GUI widgets require separate schema for editor metadata

### 12.3 Recommendations for STM32G4 Project

Based on analysis of the VESC system and the constraints of an STM32G4-based motor controller, here are concrete recommendations:

#### Recommendation 1: Hybrid XML + Protobuf Approach

Use the best of both worlds:

**For the GUI/configuration tool (PC side, Qt-based):**
- Define parameters in XML (or JSON) with rich metadata (min, max, step, unit, description)
- Use a code generator (Python) to produce:
  - C++ `ConfigParams`-like class for the Qt tool
  - C firmware struct definition
  - Protobuf `.proto` file for serialization
  - Serialization/deserialization functions

**For the firmware (STM32G4 side):**
- Use Protocol Buffers (nanopb) for configuration transmission over CAN/FDCAN
- Store raw protobuf bytes in flash (no need to parse C structs)
- The firmware keeps a `mc_configuration` C struct mirroring the protobuf message
- Validation is done on both sides: tool-side (Qt) and firmware-side (C)

#### Recommendation 2: Define a Combined Metadata Schema

```xml
<!-- Combined parameter definition XML for STM32G4 project -->
<?xml version="1.0" encoding="utf-8"?>
<configSchema name="STM32G4_MCCONF" version="1">

  <paramGroup name="current_control">
    <longName>Current Control</longName>

    <param name="iq_kp">
      <longName>Q-Axis Current Kp</longName>
      <type>FLOAT32</type>
      <min>0.0</min>
      <max>1.0</max>
      <step>0.001</step>
      <unit>A</unit>
      <default>0.05</default>
      <protobufField>1</protobufField>
    </param>

    <param name="iq_ki">
      <longName>Q-Axis Current Ki</longName>
      <type>FLOAT32</type>
      <min>0.0</min>
      <max>1.0</max>
      <step>0.001</step>
      <unit>A</unit>
      <default>0.10</default>
      <protobufField>2</protobufField>
    </param>
  </paramGroup>

  <paramGroup name="limits">
    <longName>Limits</longName>

    <param name="current_max">
      <longName>Max Motor Current</longName>
      <type>FLOAT32</type>
      <min>0.0</min>
      <max>100.0</max>
      <step>0.1</step>
      <unit>A</unit>
      <default>10.0</default>
      <protobufField>3</protobufField>
    </param>
  </paramGroup>

</configSchema>
```

#### Recommendation 3: Lightweight Configuration in Firmware

For the STM32G4 firmware side, define a minimal C struct with self-describing headers:

```c
// stm32g4_mcconf.h
#ifndef STM32G4_MCCONF_H
#define STM32G4_MCCONF_H

#include <stdint.h>
#include <stdbool.h>

#define STM32G4_MCCONF_SIGNATURE 0x47344346  // "G4CF"
#define STM32G4_MCCONF_VERSION   1

typedef enum {
    MOTOR_TYPE_FOC = 0,
    MOTOR_TYPE_BLDC = 1,
    MOTOR_TYPE_PMSM = 2,
    MOTOR_TYPE_COUNT
} motor_type_t;

typedef enum {
    CTRL_MODE_DUTY = 0,
    CTRL_MODE_CURRENT = 1,
    CTRL_MODE_SPEED = 2,
    CTRL_MODE_POSITION = 3,
    CTRL_MODE_COUNT
} control_mode_t;

typedef struct {
    // Header (always first, same format)
    uint32_t signature;
    uint32_t version;
    uint32_t struct_size;  // Total struct size for forward compat

    // Motor configuration
    motor_type_t motor_type;
    control_mode_t control_mode;
    uint32_t pole_pairs;

    // Current control
    float iq_kp;
    float iq_ki;
    float id_kp;
    float id_ki;

    // Speed control
    float speed_kp;
    float speed_ki;
    float speed_kd;

    // Position control
    float pos_kp;
    float pos_ki;
    float pos_kd;

    // Limits
    float current_max;
    float current_min;
    float speed_max_erpm;
    float temp_mos_max;
    float temp_motor_max;
    float min_vin;
    float max_vin;

    // Encoder
    uint32_t encoder_cpr;
    float encoder_offset;
    bool encoder_inverted;
} stm32g4_mcconf_t;

// Validation
bool stm32g4_mcconf_validate(const stm32g4_mcconf_t *conf);

// Defaults
void stm32g4_mcconf_set_defaults(stm32g4_mcconf_t *conf);

// Serialization (nanopb-compatible)
size_t stm32g4_mcconf_serialize(const stm32g4_mcconf_t *conf, uint8_t *buf, size_t buf_size);
bool stm32g4_mcconf_deserialize(stm32g4_mcconf_t *conf, const uint8_t *buf, size_t len);

#endif // STM32G4_MCCONF_H
```

#### Recommendation 4: Version-Aware Flash Storage

Design the flash storage layout to handle future changes gracefully:

```c
// stm32g4_nvm_config.c
#include "stm32g4_mcconf.h"
#include "flash_driver.h"

// Flash sector layout
#define MCCONF_FLASH_SECTOR   FLASH_SECTOR_11
#define MCCONF_FLASH_ADDR     0x080E0000
#define MCCONF_FLASH_SIZE     65536  // 64 KB

// Storage format: [4-byte magic][4-byte version][4-byte data_len][data...][4-byte CRC32]
#define STORAGE_MAGIC   0x4E564D43  // "NVMC"
#define STORAGE_VERSION 1

bool nvm_save_config(const stm32g4_mcconf_t *conf) {
    uint8_t buffer[MCCONF_FLASH_SIZE];
    uint32_t offset = 0;

    // Write header
    *(uint32_t*)(buffer + offset) = STORAGE_MAGIC;   offset += 4;
    *(uint32_t*)(buffer + offset) = STORAGE_VERSION;  offset += 4;

    // Serialize config
    size_t data_len = stm32g4_mcconf_serialize(conf, buffer + 12, MCCONF_FLASH_SIZE - 16);
    *(uint32_t*)(buffer + 8) = (uint32_t)data_len;
    offset += data_len;

    // Write CRC32 of the data
    uint32_t crc = crc32_calculate(buffer + 12, data_len);
    *(uint32_t*)(buffer + offset) = crc;
    offset += 4;

    // Erase and write flash sector
    flash_erase_sector(MCCONF_FLASH_SECTOR);
    return flash_write(MCCONF_FLASH_ADDR, buffer, offset);
}

bool nvm_load_config(stm32g4_mcconf_t *conf) {
    const uint8_t *flash_ptr = (const uint8_t *)MCCONF_FLASH_ADDR;

    // Validate header
    uint32_t magic = *(const uint32_t*)flash_ptr;
    if (magic != STORAGE_MAGIC) {
        stm32g4_mcconf_set_defaults(conf);
        return false;
    }

    uint32_t version = *(const uint32_t*)(flash_ptr + 4);
    if (version > STORAGE_VERSION) {
        // Written by newer firmware; load defaults
        stm32g4_mcconf_set_defaults(conf);
        return false;
    }

    uint32_t data_len = *(const uint32_t*)(flash_ptr + 8);
    uint32_t stored_crc = *(const uint32_t*)(flash_ptr + 12 + data_len);
    uint32_t calc_crc = crc32_calculate(flash_ptr + 12, data_len);

    if (stored_crc != calc_crc) {
        stm32g4_mcconf_set_defaults(conf);
        return false;
    }

    return stm32g4_mcconf_deserialize(conf, flash_ptr + 12, data_len);
}
```

#### Recommendation 5: CAN-FD Configuration Protocol

For the STM32G4 project with CANopen, design the configuration protocol using CANopen SDO (Service Data Object). Each parameter is mapped to an Object Dictionary entry:

```c
// CANopen Object Dictionary mapping for configuration
// Index 0x2000-0x2FFF reserved for Motor Configuration

#define OD_MOTOR_TYPE         0x2000  // UNSIGNED8,  Motor type enum
#define OD_CONTROL_MODE       0x2001  // UNSIGNED8,  Control mode enum
#define OD_POLE_PAIRS         0x2002  // UNSIGNED16, Number of pole pairs
#define OD_IQ_KP              0x2010  // FLOAT32,    Q-axis current Kp
#define OD_IQ_KI              0x2011  // FLOAT32,    Q-axis current Ki
#define OD_ID_KP              0x2012  // FLOAT32,    D-axis current Kp
#define OD_ID_KI              0x2013  // FLOAT32,    D-axis current Ki
#define OD_SPEED_KP           0x2020  // FLOAT32,    Speed Kp
#define OD_SPEED_KI           0x2021  // FLOAT32,    Speed Ki
#define OD_SPEED_KD           0x2022  // FLOAT32,    Speed Kd
#define OD_POS_KP             0x2030  // FLOAT32,    Position Kp
#define OD_POS_KI             0x2031  // FLOAT32,    Position Ki
#define OD_POS_KD             0x2032  // FLOAT32,    Position Kd
#define OD_CURRENT_MAX        0x2100  // FLOAT32,    Max motor current (A)
#define OD_CURRENT_MIN        0x2101  // FLOAT32,    Min motor current (A)
#define OD_SPEED_MAX          0x2102  // FLOAT32,    Max speed (ERPM)
#define OD_TEMP_MOS_MAX       0x2103  // FLOAT32,    Max MOSFET temp (degC)
#define OD_TEMP_MOTOR_MAX     0x2104  // FLOAT32,    Max motor temp (degC)
#define OD_ENCODER_CPR        0x2200  // UNSIGNED32, Encoder counts/rev
#define OD_ENCODER_OFFSET     0x2201  // FLOAT32,    Encoder offset (deg)

// Bulk configuration transfer
#define OD_CONFIG_BULK_START  0x2300  // DOMAIN,     Start bulk config transfer

Benefits of this approach:
- Individual parameters can be read/written via SDO for fine-grained control
- Bulk transfer using CANopen DOMAIN type for complete config save/load
- Standard CANopen tooling (DCF, EDS) can be used for configuration
- No custom protocol needed; CANopen handles the transport

#### Recommendation 6: Minimal but Extensible Code Generator

Following VESC's confgenerator pattern, write a Python script that takes the XML/JSON schema and produces all necessary files:

```python
#!/usr/bin/env python3
"""Config code generator for STM32G4 project."""

import xml.etree.ElementTree as ET
import sys, os

def generate_c_header(xml_file: str, output_dir: str):
    """Generate C struct definition from XML schema."""
    tree = ET.parse(xml_file)
    root = tree.getroot()

    struct_name = root.attrib.get('name', 'DefaultConfig')
    lines = []
    lines.append(f'#ifndef __{struct_name.upper()}_H__')
    lines.append(f'#define __{struct_name.upper()}_H__')
    lines.append('')
    lines.append('#include <stdint.h>')
    lines.append('#include <stdbool.h>')
    lines.append('')
    lines.append(f'// Auto-generated from {xml_file}')
    lines.append('')
    # Type mapping dictionary
    type_map = {
        'FLOAT32': 'float',
        'FLOAT64': 'double',
        'INT32':   'int32_t',
        'UINT32':  'uint32_t',
        'INT16':   'int16_t',
        'UINT16':  'uint16_t',
        'INT8':    'int8_t',
        'UINT8':   'uint8_t',
        'BOOL':    'bool',
    }

    lines.append(f'typedef struct {{')

    for param_group in root.findall('paramGroup'):
        for param in param_group.findall('param'):
            name = param.attrib['name']
            ptype = param.find('type').text
            ctype = type_map.get(ptype, 'float')
            lines.append(f'    {ctype} {name};')

    lines.append(f'}} {struct_name.lower()}_t;')
    lines.append('')
    lines.append(f'#endif // __{struct_name.upper()}_H__')
    lines.append('')

    output_path = os.path.join(output_dir, f'{struct_name.lower()}.h')
    with open(output_path, 'w') as f:
        f.write('\n'.join(lines))
    print(f'Generated {output_path}')

def generate_protobuf(xml_file: str, output_dir: str):
    """Generate .proto file from XML schema."""
    tree = ET.parse(xml_file)
    root = tree.getroot()

    message_name = root.attrib.get('name', 'DefaultConfig')
    lines = []
    lines.append('syntax = "proto3";')
    lines.append('')
    lines.append(f'message {message_name} {{')

    field_number = 1
    type_map = {
        'FLOAT32': 'float',
        'FLOAT64': 'double',
        'INT32':   'int32',
        'UINT32':  'uint32',
        'BOOL':    'bool',
    }

    for param_group in root.findall('paramGroup'):
        for param in param_group.findall('param'):
            name = param.attrib['name']
            ptype = param.find('type').text
            pbtype = type_map.get(ptype, 'float')
            lines.append(f'    {pbtype} {name} = {field_number};')
            field_number += 1

    lines.append('}')
    lines.append('')

    output_path = os.path.join(output_dir, f'{message_name.lower()}.proto')
    with open(output_path, 'w') as f:
        f.write('\n'.join(lines))
    print(f'Generated {output_path}')

if __name__ == '__main__':
    if len(sys.argv) < 3:
        print('Usage: config_gen.py <schema.xml> <output_dir>')
        sys.exit(1)

    generate_c_header(sys.argv[1], sys.argv[2])
    generate_protobuf(sys.argv[1], sys.argv[2])
```

### 12.4 Summary: Key Design Principles

Based on the VESC system analysis, the following principles should guide your configuration system design:

1. **Separate Metadata from Values.** The XML parameter definition (metadata) should be separate from the actual configuration values. Metadata changes slowly (across firmware versions); values change frequently (user tuning).

2. **Version Everything.** Every configuration struct, flash storage block, and serialized packet should carry a version number. This enables backward compatibility and migration paths.

3. **Validate at Both Ends.** The GUI tool should validate parameter ranges before sending. The firmware should validate again before applying. Never trust the input.

4. **Use Signatures for Flash Safety.** A magic signature word at the start of flash regions prevents the firmware from treating garbage data as valid configuration.

5. **Design for Version Migration.** New fields should be appended to the end of structs. Provide migration functions that step through intermediate versions to update stored configurations.

6. **Separate RAM Apply from Flash Commit.** Allow applying configuration changes to RAM for testing without wearing out the flash. Only write to flash when the user explicitly requests it.

7. **Auto-Generate Serialization Code.** Manual serialization code is error-prone. Use code generation from a schema (XML, JSON, or protobuf) to ensure that the serialization matches the struct layout.

8. **Keep the Firmware Side Simple.** The firmware should only need to parse, validate, and apply the configuration. Metadata, GUI descriptions, and advanced validation should live in the tool-side code.

9. **Support Backups.** Configuration backup files (XML or JSON) are invaluable for troubleshooting and user support. Make the backup format human-readable and self-describing.

10. **Plan for CAN/FDCAN.** If your system uses CAN or FDCAN, design the configuration protocol to support both individual parameter access (SDO-like) and bulk transfer (for firmware updates and config cloning).

By following these principles and adapting the patterns from VESC's configuration system, you can build a robust, maintainable, and user-friendly parameter configuration system for your STM32G4 motor controller project.
