# MTi Arduino SPI Interface

A minimal Arduino library for interfacing with Xsens MTi IMU sensors (MTi-3/7/8-DK) via SPI communication.

## Overview

This library provides a lightweight implementation for communicating with Xsens Motion Trackers using the MTSSP (MTi Synchronous Serial Protocol) over SPI. It's specifically optimized for resource-constrained platforms like Arduino UNO.

## Features

- ✅ SPI communication with MTi sensors
- ✅ Hardware and software reset support
- ✅ Automatic initialization state machine
- ✅ Euler angle data output (Roll, Pitch, Yaw)
- ✅ Configurable output rate (default: 10 Hz)
- ✅ Minimal memory footprint (~6-7 KB Flash, ~350-400 bytes SRAM)

## Hardware Requirements

### Supported Boards
- Arduino UNO R3
- Arduino MEGA
- Other Arduino boards with SPI support

### Supported MTi Sensors
- **MTi-3-DK** (AHRS only)
- **MTi-7-DK** (AHRS + GNSS)
- **MTi-8-DK** (AHRS + GNSS)

## Wiring

### Standard Connection (MTi-3-DK or MTi-7/8-DK without GNSS)

| Arduino UNO    | MTi-X-DK     | Description |
| -------------- | ------------ | ----------- |
| 3V3            | 3V3(P101-4)  | Power supply |
| GND            | GND(P101-6)  | Ground |
| Digital Pin 3  | DRDY(P102-4) | Data Ready interrupt |
| Digital Pin 4  | nRST(P102-5) | Active-low reset |
| Digital Pin 13 | SCK(P100-6)  | SPI Clock |
| Digital Pin 12 | MISO(P100-5) | SPI Master In Slave Out |
| Digital Pin 11 | MOSI(P100-4) | SPI Master Out Slave In |
| Digital Pin 10 | CS(P100-3)   | SPI Chip Select |

### ⚠️ IMPORTANT: Power Supply Requirements

**For MTi-7-DK and MTi-8-DK with GNSS daughter card:**

Arduino UNO/MEGA's onboard 3.3V regulator **cannot** provide sufficient current for MTi-7/8-DK when the GNSS daughter card is attached. You **must** use an external 3.3V power supply capable of delivering at least 200-300mA.

#### External Power Connection

| Power Source      | MTi-7/8-DK   | Arduino      |
| ----------------- | ------------ | ------------ |
| External 3.3V (+) | 3V3(P101-4)  | -            |
| Common GND        | GND(P101-6/7)| GND          |
| Arduino GND       | -            | GND          |

**Power Supply Options:**
- Dedicated 3.3V power supply or bench supply
- 5V → 3.3V LDO regulator (e.g., AMS1117-3.3, LD1117V33)
- USB power bank with 3.3V buck converter

**Pin Connections (with external power):**

| Arduino UNO    | MTi-7/8-DK   | Notes |
| -------------- | ------------ | ----- |
| GND            | GND(P101-6)  | Common ground with external supply |
| Digital Pin 3  | DRDY(P102-4) | Data Ready |
| Digital Pin 4  | nRST(P102-5) | Reset |
| Digital Pin 13 | SCK(P100-6)  | SPI Clock |
| Digital Pin 12 | MISO(P100-5) | SPI MISO |
| Digital Pin 11 | MOSI(P100-4) | SPI MOSI |
| Digital Pin 10 | CS(P100-3)   | Chip Select |

| External 3.3V Supply | MTi-7/8-DK   | Arduino |
| -------------------- | ------------ | ------- |
| 3.3V (+)             | 3V3(P101-4)  | -       |
| GND (-)              | GND(P101-7)  | GND     |

> **Note:** For **MTi-3-DK** (no GNSS), Arduino's onboard 3.3V is sufficient.

## Code Structure

```
MTi-Arduino-SPI/
├── Xbus.h              # Xbus protocol definitions and parsing
├── Xbus.cpp            # Xbus message handling implementation
├── MTi.h               # MTi device interface class
├── MTi.cpp             # MTi communication and state machine
├── mti_receive.ino     # Main Arduino sketch
└── README.md           # This file
```

### Class Overview

#### `Xbus` Class
Low-level Xbus protocol handler (static methods only).

**Key Functions:**
- `createMessage()` - Construct Xbus messages
- `insertChecksum()` - Calculate and insert message checksum
- `createRawSpiMessage()` - Convert Xbus to SPI format
- `readPipeStatus()` - Check notification/measurement pipe status
- `readPipe()` - Read data from device pipes
- `parseMTData2Euler()` - Extract Euler angles from MTData2 messages

**Xbus Message Format:**
```
[Preamble] [BusID] [MessageID] [Length] [Payload...] [Checksum]
   0xFA      0xFF      MID        LEN      DATA         CS
```

**SPI Format (MTSSP):**
```
[ControlPipe] [Padding] [Xbus Message without Preamble]
    0x03      00 00 00   BusID MID LEN DATA CS
```

#### `MTi` Class
High-level device interface with state machine.

**Public Methods:**
- `begin()` - Initialize SPI and GPIO
- `hardwareReset()` - Reset via GPIO pin
- `softwareReset()` - Reset via Xbus command
- `update()` - Main polling function (call in loop)
- `printData()` - Output Euler angles to Serial

**Private Methods:**
- `sendXbusMessage()` - Send command to device
- `readMessages()` - Read and dispatch incoming messages
- `handleMessage()` - Process Xbus messages
- `gotoConfig()` - Enter configuration mode
- `configureOutput()` - Set output format (Euler @ 10Hz)
- `gotoMeasurement()` - Start measurement mode

### State Machine

The library implements a linear state machine for device initialization:

```
STATE_IDLE
    ↓ hardwareReset()
STATE_WAIT_WAKEUP
    ↓ Got Wakeup → gotoConfig()
STATE_WAIT_CONFIG_ACK
    ↓ Got ConfigAck → requestProductCode()
STATE_WAIT_PRODUCT_CODE
    ↓ Got ProductCodeAck →   requestDeviceId()
STATE_WAIT_DEVICE_ID
    ↓ Got DeviceId → requestFirmwareVersion()
STATE_WAIT_FIRMWARE
    ↓ Got FirmwareRevision → configureOutput()
STATE_WAIT_OUTPUT_CONFIG
    ↓ Got OutputConfig → gotoMeasurement()
STATE_WAIT_MEASUREMENT_ACK
    ↓ Got MeasurementAck → setNoRotation(3) //3 seconds by default.
STATE_WAIT_SETNOROTATION_ACK
    ↓ Got SetNoRotationAck 
STATE_MEASURING
    ↓ Continuous data output
```


### Communication Flow

1. **Initialization:** Reset device → Wait for wakeup message
2. **Configuration:** Enter config mode → Set output format (Euler angles @ 10Hz)
3. **Measurement:** Enter measurement mode → Read data when DRDY is HIGH
4. **Data Reading:** 
   - Monitor DRDY pin (goes HIGH when data available)
   - Read pipe status to get message sizes
   - Read notification pipe (commands/acks)
   - Read measurement pipe (sensor data)
   - Parse and output Euler angles

## Installation

1. Create a new Arduino sketch folder
2. Copy all files (`Xbus.h`, `Xbus.cpp`, `MTi.h`, `MTi.cpp`, `mti_receive.ino`) into the folder
3. Open `mti_receive.ino` in Arduino IDE
4. Connect your hardware
5. Upload to Arduino

## Usage Example

```cpp
#include "MTi.h"

#define CS_PIN    10
#define DRDY_PIN  3
#define RESET_PIN 4

MTi mti(CS_PIN, DRDY_PIN, RESET_PIN);

void setup() {
    mti.begin();
    delay(100);
    mti.hardwareReset();  // Or use mti.softwareReset()
}

void loop() {
    mti.update();      // Poll for data
    mti.printData();   // Print Euler angles if available
}
```

## Serial Output

```
MTi Initialized
Software Reset
Got ResetAck
Got Wakeup
Goto Config
Got ConfigAck
Request Product Code
Product Code: MTi-8-8A7G6         
Request DeviceID
DeviceID: 0x888000C
Request Firmware
Firmware: 1.20.0
Configure Output
Output Configured
Goto Measurement
Measurement Mode
Set No Rotation: 3 seconds
Got SetNoRotationAck
Measuring Started
R:-158.78 P:66.01 Y:-159.92
R:-157.38 P:65.98 Y:-159.17
R:-157.40 P:65.98 Y:-159.18
...
```

Format: `R:roll P:pitch Y:yaw` (degrees)

## Configuration Options

### Change Output Rate

Modify in `MTi::configureOutput()`:

```cpp
payload[3] = 0x0A;  // 10 Hz (0x0A)
// Other options: 0x14 = 20Hz, 0x32 = 50Hz, 0x64 = 100Hz
```

### Change SPI Speed

Modify in `MTi::begin()`:

```cpp
SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
// 1000000 = 1 MHz (safe for breadboard)
// Can increase to 2000000 (2MHz) with good wiring
```

### Add Different Data Types

To output other data types (e.g., acceleration, angular velocity), modify `MTi::configureOutput()` and add parsing functions in `Xbus` class. Refer to the [Xsens MT Low Level Documentation](https://mtidocs.xsens.com) for data identifiers.

## Memory Usage

- **Flash Memory:** 6.6 KB
- **SRAM:** 354 bytes
- Leaves plenty of room on Arduino UNO (32KB Flash, 2KB SRAM)

## Technical Details

### nRST Pin Behavior
The reset pin is **active LOW** with internal weak pull-up:
- Normal operation: Pin should be floating (pulled HIGH internally)
- To reset: Drive LOW for >1ms, then release (let float)
- Code uses: HIGH → delay → LOW sequence to trigger reset pulse

### DRDY Pin Operation
Data Ready is an output from MTi that signals available data:
- LOW: No data available
- HIGH: Data ready in notification or measurement pipe
- Read pipe status to determine which pipe has data

### SPI Configuration
- Mode: SPI_MODE3 (CPOL=1, CPHA=1)
- Speed: 1 MHz (max 2 MHz)
- Bit order: MSB first
- CS timing: 4μs setup/hold time required

## References

- [Xsens MTi Documentation](https://mtidocs.movella.com/home)
- [MT Low Level Communication Documentation](https://mtidocs.movella.com/mt-low-level-communication-protocol-documentation)
- [Original STM32 Example Code](https://github.com/xsenssupport/Xsens_Embedded_Example)