# N.E.R.D. 2 — ESP32-P4 Main Controller

**Production release: v1.0.1**

N.E.R.D. 2 is the main control platform for a marine reverse-osmosis watermaker.

This repository contains the firmware for the **ESP32-P4 main controller**, including the graphical user interface, sensor acquisition, network communication, valve supervision, manual controls, automatic pressure regulation, automatic shutdown logic, overpressure protection, temperature monitoring, and service diagnostics.

> This is the current validated production release of the ESP32-P4 controller.

---

## Hardware

Main controller:

- Waveshare ESP32-P4-WIFI6-POE-ETH
- 4-inch MIPI-DSI capacitive touch display
- 800 × 480 landscape user interface
- Ethernet communication
- External ESP32-S3 sensor and valve nodes
- Modbus TCP communication with M31 I/O module

---

## Software environment

Validated build environment:

- **ESP-IDF:** v5.5.4
- **LVGL:** v9.2.2
- **Target:** ESP32-P4
- **Flash size:** 16 MB

The exact component versions used for this release are recorded in:

```text
dependencies.lock
```

The validated ESP-IDF configuration is stored in:

```text
sdkconfig
sdkconfig.defaults
```

---

## Main functions

Version 1.0.1 includes:

- MIPI-DSI display support
- Capacitive touch interface
- Multi-screen LVGL user interface
- Stable screen navigation without transition animations
- Main-screen scroll protection
- Ethernet initialization and network communication
- Sensor data acquisition
- TDS display
- Feed-water pressure display
- Flow-frequency display
- Five DS18B20 temperature channels
- Manual feed-pump control
- Manual high-pressure-pump control
- Manual valve opening and closing
- Three selectable manual valve speeds
- Valve position display
- Valve startup homing supervision
- Automatic pressure regulation
- Bumpless automatic-pressure activation
- Automatic shutdown sequence
- Real valve homing before shutdown
- Configurable overpressure threshold
- Overpressure threshold storage in NVS
- Automatic pump shutdown on overpressure
- High-pressure and valve-motion protections
- Pressure reporting from the P4 controller to the Valve Node
- StallGuard inhibition above 20 bar
- Controlled valve opening during high-pressure homing
- Automatic restoration of normal StallGuard operation below 20 bar
- Debug and service interface
- Communication-state monitoring
- LVGL display-lock protection
- Asynchronous valve-homing state validation
- Valve-state race-condition protection
- 60-second valve-homing safety timeout

---

## Companion devices

The ESP32-P4 controller communicates with dedicated external nodes.

Current fixed network allocation:

| Device | Address |
|---|---:|
| N.E.R.D. 2 P4 Controller | `192.168.0.80` |
| ESP32-S3 Sensor Node | `192.168.0.81` |
| ESP32-S3 Valve Node | `192.168.0.82` |
| Auxiliary / Template ESP32-S3 Nodes | `192.168.0.83`–`192.168.0.89` |
| M31 I/O Module | `192.168.0.90` |
| Gateway | `192.168.0.1` |

Subnet:

```text
255.255.255.0
```

The same allocation is also documented in:

```text
IP Addresses.txt
```

---

## Repository structure

```text
NERD_2_P4_V1_0_1/
├── components/
│   ├── bsp_extra/
│   ├── ethernet_init/
│   ├── nerd_io/
│   └── ui/
├── main/
├── .gitignore
├── CMakeLists.txt
├── dependencies.lock
├── IP Addresses.txt
├── partitions.csv
├── sdkconfig
└── sdkconfig.defaults
```

Important source areas:

```text
components/ui/
```

LVGL screens, images, fonts, navigation, UI logic, automatic control logic, overpressure settings, and service functions.

```text
components/nerd_io/
```

M31 I/O communication and machine I/O interface.

```text
main/
```

Application startup, Ethernet management, HTTP worker, sensor client, and valve client.

---

## Build

The production release was built with ESP-IDF v5.5.4.

From the project directory:

```powershell
python C:\esp\v5.5.4\esp-idf\tools\idf.py build
```

Flash the controller on COM10:

```powershell
python C:\esp\v5.5.4\esp-idf\tools\idf.py -p COM10 flash
```

Flash and open the serial monitor:

```powershell
python C:\esp\v5.5.4\esp-idf\tools\idf.py -p COM10 flash monitor
```

Exit the serial monitor:

```text
Ctrl+]
```

---

## Production validation

Version 1.0.1 was functionally tested for:

- Repeated cold boot
- Repeated software reboot
- PoE-only startup
- Display startup
- Touch operation
- Repeated screen navigation
- Long-duration UI stability
- Main-screen scroll prevention
- Ethernet startup
- Sensor-node communication
- Valve-node communication
- Valve startup homing
- Manual valve opening
- Manual valve closing
- Manual valve-speed selection
- Valve position reporting
- Automatic pressure control
- Stable pressure regulation near the configured setpoint
- Automatic stop sequence
- Valve homing during automatic shutdown
- High-pressure valve opening
- StallGuard inhibition above 20 bar
- StallGuard restoration below 20 bar
- Controlled pressure reduction during shutdown
- Homing completion at 0.50 turns
- Pump shutdown sequencing
- Overpressure threshold adjustment
- Overpressure threshold storage in NVS
- Overpressure pump protection
- Recovery from valve-state transitions
- Homing timeout handling
- High-pressure movement restrictions
- Continuous reporting from five temperature sensors

The companion ESP32-S3 Valve Node is validated separately and includes:

- Asynchronous valve movement
- TMC2209 driver control
- StallGuard open-position homing
- Pressure input from the ESP32-P4 controller
- StallGuard inhibition above 20 bar
- Controlled stepped movement during high-pressure homing
- Automatic return to normal homing below 20 bar
- Automatic 0.50-turn backoff
- Hard software closing limit at 6.50 turns

---

## Release history

### v1.0.1

Validated production update including:

- Automatic pressure-control improvements
- Safe automatic-stop sequence
- Real valve homing during shutdown
- Pressure reporting to the Valve Node
- StallGuard inhibition above 20 bar
- Controlled high-pressure homing
- Configurable overpressure protection
- NVS storage for the overpressure threshold
- Five DS18B20 temperature channels
- Valve-state synchronization improvements
- UI navigation stability improvements
- Main-screen scroll fix

### v1.0.0

Initial validated production release.

---

## Release policy

The `v1.0.1` tag identifies the current validated production release.

The `v1.0.0` tag is retained as the first production release.

Future development must start from a new Git clone or branch. Archived production folders and previous development folders are retained unchanged as reference copies.

Versioning follows semantic versioning:

```text
v1.0.1  Patch / bug fix
v1.1.0  Backward-compatible feature release
v2.0.0  Major architecture or compatibility change
```

---

## Status

**N.E.R.D. 2 ESP32-P4 Main Controller v1.0.1**

Validated production release.

---

## Copyright and license

Copyright © 2026 Cobram GmbH.

Proprietary software.  
All rights reserved.

No part of this software may be copied, distributed, modified, published, or used outside authorized Cobram GmbH projects without prior written permission.
