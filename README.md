# 🌦️ LoRa-Based Automatic Weather Station

> An STM32-based weather monitoring system integrating custom meteorological sensors, a custom STM32L476RG PCB design, SX1262 LoRa communication, and an Arduino UNO Q monitoring application.

![Firmware target](https://img.shields.io/badge/Firmware-STM32L432KC-blue)
![PCB MCU](https://img.shields.io/badge/PCB%20MCU-STM32L476RG-blue)
![Receiver](https://img.shields.io/badge/Receiver-Arduino%20UNO%20Q-00979D)
![Communication](https://img.shields.io/badge/Communication-LoRa-orange)
![PCB](https://img.shields.io/badge/PCB-KiCad-229954)
![Application](https://img.shields.io/badge/Application-Arduino%20App%20Lab-purple)
![Database](https://img.shields.io/badge/Database-SQLite-003B57)

[Project Report](documentation/project_report.pdf) · [Research Paper](documentation/research_paper.pdf) · [Sensor Tests](firmware/sensor_testing) · [Transmitter Firmware](firmware/lora_transmitter_node) · [Receiver Application](firmware/Arduino_UNO_Q_receiver) · [PCB Designs](PCB_Designs)

## 📖 Overview

This project is an automatic weather monitoring system designed to collect environmental data at a remote sensor node and transmit it wirelessly using LoRa.

The sensor-node firmware targets the STM32L432KC, and a dedicated PCB was designed around the STM32L476RGT6. The system incorporates custom-designed meteorological instruments and an SX1262 LoRa transceiver. An Arduino UNO Q receiving unit processes weather packets and provides a browser-based monitoring application developed in Arduino App Lab, with local SQLite storage for historical readings.

The project covers the complete engineering workflow: mechanical sensor development, experimental calibration, embedded firmware, PCB design, wireless communication, and application development.

## ✨ Key Features

- Temperature, relative humidity, atmospheric pressure, illuminance, rainfall, wind speed, and rainwater pH monitoring.
- Custom tipping-bucket rain gauge, anemometer, wind vane, and rainwater pH sensing assembly.
- STM32L432KC transmitter firmware, STM32L476RGT6 custom PCB design, and SX1262 LoRa communication.
- Adaptive transmission intervals with normal and fast reporting modes.
- Two-layer and four-layer custom PCB designs in KiCad.
- Arduino UNO Q monitoring application with live readings and historical plots.
- Local SQLite database, CSV/JSON export, and radio-link diagnostics.

## 🏗️ System Architecture

```text
                 REMOTE SENSOR NODE
    ┌──────────────────────────────────────────┐
    │ BME280             BH1750               │
    │ Tipping rain gauge Anemometer            │
    │ Rainwater pH sensor                     │
    └────────────────────┬─────────────────────┘
                         │ I2C / GPIO / ADC
                         ▼
    ┌──────────────────────────────────────────┐
    │        STM32 Sensor Acquisition         │
    │    STM32L432KC firmware target          │
    │    STM32L476RG custom PCB design        │
    └────────────────────┬─────────────────────┘
                         │ SPI
                         ▼
                    SX1262 LoRa
                         ⇅
               LoRa Radio Communication
                         ⇅
                    SX1262 LoRa
                         │ SPI
                         ▼
    ┌──────────────────────────────────────────┐
    │              Arduino UNO Q               │
    │       Packet Decoding & Compensation     │
    │                   │                      │
    │          Arduino Bridge → Python         │
    │                   │                      │
    │             SQLite Database              │
    │                   │                      │
    │        Web-Based Weather Dashboard       │
    └──────────────────────────────────────────┘
```

The custom wind vane is also included as a standalone sensor development and calibration project. Wind direction is not part of the documented receiver packet format.

## 🌍 Measured Parameters

| Parameter | Sensor / Measurement Method | Unit |
|---|---|---|
| Temperature | BME280 | °C |
| Relative humidity | BME280 | % RH |
| Atmospheric pressure | BME280 | hPa |
| Illuminance | BH1750 | lx |
| Rainfall | Custom tipping-bucket rain gauge and reed switch | mm |
| Wind speed | Custom anemometer and Hall-effect sensor | m/s |
| Rainwater pH | pH probe and analog measurement | pH |
| Wind direction* | AS5600 and QMC5883L magnetometer | ° |

*Wind-direction sensing has its own test and calibration firmware; it is not currently part of the documented LoRa data payload.*

## 🔧 Custom Sensor Development

### 1. Tipping-Bucket Rain Gauge (TBRG)

A funnel collects rainfall and directs it into a balanced tipping-bucket mechanism. A reed switch detects each tip; the microcontroller counts these events and converts the accumulated water volume to equivalent rainfall depth.

| CAD assembly | Internal mechanism | Built sensor |
|:---:|:---:|:---:|
| <img src="images/CAD_images/sensors/TBRG_assembly.png" width="230" alt="Tipping-bucket rain gauge CAD assembly"> | <img src="images/CAD_images/sensors/TBRG_internal.png" width="230" alt="Internal tipping-bucket mechanism"> | <img src="images/sensors/tbrg.jpeg" width="230" alt="Built tipping-bucket rain gauge"> |

**Experimental calibration**

| Parameter | Value |
|---|---:|
| Funnel diameter | 216 mm |
| Test water volume | 100 mL |
| Recorded tips | 17 |
| Average collected volume per tip | 5.88 mL |
| Calculated rainfall equivalent | 0.161 mm/tip |

```text
Rainfall depth = Collected water volume / Funnel collection area
               = 5882 mm³ / (π × 108² mm²)
               ≈ 0.161 mm per tip
```

The integrated transmitter firmware uses the rounded experimental value of **0.16 mm/tip**. The standalone rain-gauge test sketch retains an earlier 0.2 mm/tip constant.

[Sensor test code](firmware/sensor_testing/tbrg.ino) · [STEP model](STEP/TBRG.step)

### 2. Anemometer

The custom anemometer uses a rotating mechanical assembly, a magnet, and a Hall-effect sensor to generate pulse events. Rotational measurements are converted to wind speed using a calibration factor.

| CAD model | Built sensor |
|:---:|:---:|
| <img src="images/CAD_images/sensors/Anemometer.png" width="320" alt="Anemometer CAD design"> | <img src="images/sensors/anemometer.jpeg" width="320" alt="Built anemometer"> |

[Sensor test code](firmware/sensor_testing/anemometer.ino) · [STEP model](STEP/Anemometer.step)

### 3. Wind Vane

The wind-vane design uses an AS5600 magnetic angle sensor to track the vane shaft and a QMC5883L magnetometer to establish the station's heading.

The standalone calibration firmware combines the two angles with an alignment offset, applies magnetic calibration and circular filtering, and reports the meteorological wind direction. Calibration values can be stored in nonvolatile memory.

<img src="images/sensors/wind_vane.jpeg" width="360" alt="Custom wind vane">

[Standalone wind-vane firmware](firmware/sensor_testing/WindVane.ino)

### 4. Rainwater pH Sensing Assembly

The pH sensing assembly incorporates a rainwater collector, probe holder, drainage pipe and electronics enclosure. Collected rainwater is measured using a pH probe and analog signal acquisition.

| CAD assembly | Built sensor |
|:---:|:---:|
| <img src="images/CAD_images/sensors/PH%20Sensing/PH%20Sensing%20Assembly.png" width="320" alt="Rainwater pH sensing assembly CAD model"> | <img src="images/sensors/ph_sensor.jpeg" width="320" alt="Built rainwater pH sensing assembly"> |

[Sensor test code](firmware/sensor_testing/phSensor.ino) · [STEP model](STEP/PH%20Sensing.step) · [Additional CAD renders](images/CAD_images/sensors/PH%20Sensing)

### 5. Temperature, Humidity, Pressure and Illuminance

The BME280 measures temperature, relative humidity, and atmospheric pressure. The BH1750 measures illuminance through an I2C interface.

<img src="images/sensors/THP%26LI.jpeg" width="360" alt="Temperature, humidity, pressure and light intensity sensor assembly">

[Sensor testing project](firmware/sensor_testing/THP%26LI)

## 🖥️ Custom PCB Design

A dedicated PCB was designed around the STM32L476RGT6 (LQFP-64) to support the LoRa transceiver, environmental sensors, analog acquisition, and programming/debugging interfaces.

The PCB provides interfaces for the SX1262, digital and analog sensors, and programming/debugging. The uploaded CubeIDE project targets the STM32L432KC and includes SPI1, I2C1, ADC1, USART2, and GPIO connections. Its peripheral assignments must be adapted before targeting the STM32L476RGT6 PCB.

| PCB design | Contents |
|---|---|
| [Four-layer design](PCB_Designs/4_Layer) | KiCad project, schematic, board layout, custom libraries, Gerber and drill files |
| [Two-layer design](PCB_Designs/2_Layer) | Alternate KiCad project, schematic, board layout and custom libraries |

The two layouts explore the trade-off between manufacturing cost, routing flexibility and ground/power distribution.

[Four-layer layout](PCB_Designs/4_Layer/Stm32L476RG.kicad_pcb) · [Four-layer schematic](PCB_Designs/4_Layer/Stm32L476RG.kicad_sch) · [Two-layer layout](PCB_Designs/2_Layer/Stm32L476RG.kicad_pcb)

## 💻 STM32 Transmitter Firmware

The integrated firmware is available in [firmware/lora_transmitter_node](firmware/lora_transmitter_node). It includes BME280 and BH1750 acquisition, rain-tip counting with debounce, wind-pulse processing, analog pH sampling, sensor data packing, LoRa transmission, and acknowledgement reception with timeout handling.

- **Application source:** [Core/Src/main.c](firmware/lora_transmitter_node/Core/Src/main.c)
- **SX1262 hardware abstraction:** [Core/Src/sx126x_hal.c](firmware/lora_transmitter_node/Core/Src/sx126x_hal.c)
- **CubeMX configuration:** [lora_transmitter_node.ioc](firmware/lora_transmitter_node/lora_transmitter_node.ioc)

## 📡 LoRa Communication

The transmitter and receiver use the following LoRa communication settings:

| Parameter | Value |
|---|---|
| Frequency | 865 MHz |
| Spreading factor | SF9 |
| Bandwidth | 125 kHz |
| Coding rate | 4/7 |
| Preamble length | 8 symbols |
| Sync word | 0x12 |
| CRC | Enabled |

The receiver expects a fixed 58-byte packed payload containing sensor values, BME280 calibration data, packet sequence number and status flags. The receiver performs BME280 compensation and converts encoded values into their physical units.

**Adaptive reporting intervals**

| Mode | Transmission interval |
|---|---:|
| Normal | 30 seconds |
| Fast (after a significant reading change) | 10 seconds |

The firmware checks sensors every 2 seconds and remains in fast mode for 60 seconds after the last significant change. The reporting mode is identified through the packet status flags. The precise packet layout and radio settings are documented in the [receiver README](firmware/Arduino_UNO_Q_receiver/README.md).

## 📊 Arduino UNO Q Monitoring Application

The Arduino UNO Q connects to the SX1262 over SPI. Its sketch decodes packets, performs sensor compensation, and communicates with the Python application through the Arduino Bridge.

The custom web dashboard has three monitoring sections:

| Section | Function |
|---|---|
| Weather | Live sensor values and historical charts |
| LoRa Link | RSSI, SNR, packet counts, sequence number, transmission mode and radio status |
| Database | Stored readings, CSV/JSON export and read-only SQL queries |

Data is stored locally in SQLite with UTC timestamps. Historical readings are retrieved from the database for visualization.

[Receiver application source and setup](firmware/Arduino_UNO_Q_receiver) · [Dashboard source](firmware/Arduino_UNO_Q_receiver/assets)

## 📂 Repository Structure

```text
LoRa-Weather-Station-v2/
├── PCB_Designs/
│   ├── 2_Layer/                    # Two-layer KiCad project
│   └── 4_Layer/                    # Four-layer KiCad project and Gerbers
├── STEP/                           # Mechanical models
│   ├── Anemometer.step
│   ├── PH Sensing.step
│   └── TBRG.step
├── documentation/
│   ├── project_report.pdf
│   └── research_paper.pdf
├── firmware/
│   ├── Arduino_UNO_Q_receiver/     # App Lab sketch, Python and web assets
│   ├── lora_transmitter_node/      # STM32CubeIDE transmitter project
│   └── sensor_testing/             # Individual sensor test programs
├── images/
│   ├── CAD_images/sensors/         # 3D CAD renders
│   └── sensors/                    # Sensor photographs
└── README.md
```

Additional mechanical STEP files may be added as the team completes the repository documentation.

## 🚀 Getting Started

### 1. Clone the repository

```bash
git clone https://github.com/SoorajTheNair/LoRa-Weather-Station-v2.git
cd LoRa-Weather-Station-v2
```

### 2. STM32 sensor node

1. Import the [STM32CubeIDE project](firmware/lora_transmitter_node) using **File → Import → Existing Projects into Workspace**.
2. Open [lora_transmitter_node.ioc](firmware/lora_transmitter_node/lora_transmitter_node.ioc) and review the peripheral assignments.
3. Check sensor calibration constants, LoRa settings, and the matching receiver payload definition in [main.c](firmware/lora_transmitter_node/Core/Src/main.c).
4. Build and program a compatible STM32L432KC target using an appropriate debugger.

**Hardware target:** The supplied CubeIDE project is configured for STM32L432KC. To deploy its firmware on the STM32L476RGT6 custom PCB, adapt the MCU configuration, pin assignments, peripherals and linker settings to that hardware before building and flashing.

### 3. Arduino UNO Q receiver

Open the [Arduino App Lab application](firmware/Arduino_UNO_Q_receiver) and follow the [receiver-specific instructions](firmware/Arduino_UNO_Q_receiver/README.md).

| SX1262 signal | UNO Q pin |
|---|---|
| NSS | D10 |
| DIO1 | D8 |
| RESET | D4 |
| BUSY | D2 |

Connect SCK, MISO and MOSI to the corresponding hardware SPI pins. Ensure transmitter and receiver radio configurations and payload layouts match.

Run the application and access the dashboard at:

```text
http://<UNO-Q-IP-address>:7000
```

### 4. Individual sensor tests

Use the appropriate program in [firmware/sensor_testing](firmware/sensor_testing) to validate each sensor independently. Review the board-specific pin configurations and calibration constants before using the tests.

### 5. Hardware and mechanical design

Open the [PCB projects](PCB_Designs) in KiCad, and inspect the [STEP models](STEP) using compatible CAD software.

## 📚 Project Documentation

- [Project Report (PDF)](documentation/project_report.pdf)
- [Research Paper (PDF)](documentation/research_paper.pdf)
- [Receiver Setup and Packet Specification](firmware/Arduino_UNO_Q_receiver/README.md)

## 🔮 Future Improvements

- Integration of wind-direction readings into the shared LoRa payload.
- Extended outdoor validation and communication-range characterization.
- Further optimization of autonomous operation and power consumption.
- Weather forecasting and configurable environmental alerts.

## 👨‍💻 Project Team

- **Sooraj Nair**
- **Aryan Gaikwad**
- **Atharva Pardeshi**
- **Arya Kubde**

**Institution:** MIT World Peace University (MIT-WPU), Pune  
**Department:** Electronics & Electrical Engineering  
**Project Guide:** Dr. Sunil Somani

---

Developed as an academic engineering project integrating embedded systems, wireless communication, PCB design, mechanical sensor development, and application software.
