<div align="center">

# ESP32 Smart Medication System

**Smart Medication Management & Caregiver Monitoring**

![ESP32](https://img.shields.io/badge/Hardware-ESP32-E7352C?style=for-the-badge&logo=espressif&logoColor=white)
![Arduino](https://img.shields.io/badge/Firmware-Arduino-00878F?style=for-the-badge&logo=arduino&logoColor=white)
![Blynk](https://img.shields.io/badge/IoT-Blynk-18A67B?style=for-the-badge)
![Version](https://img.shields.io/badge/Version-2.5-2563EB?style=for-the-badge)
![Status](https://img.shields.io/badge/Status-Academic%20Prototype-D97706?style=for-the-badge)

An ESP32-based embedded system for configurable medication reminders, servo-operated dummy-pill dispensing, optical vital-sign estimates and remote caregiver monitoring.

[User guide (PDF)](docs/User_Guide.pdf) · [Hardware connections](docs/Hardware_Connections.md) · [Firmware](firmware/Smart_Medication_V2_5/Smart_Medication_V2_5.ino)

<img src="images/prototype.webp" alt="Actual breadboard-based ESP32 medication system prototype with LCD, sensors, servo and power module" width="600">

*Actual hardware prototype — not a finished medical dispenser.*

</div>

## Overview

The system combines local RTC-driven operation with a Blynk dashboard. A single multifunction button and 16×2 LCD allow users to view readings and change six daily dose slots without modifying firmware or requiring internet access. A separate ESP32 task handles cloud communication while the main loop handles sensing and medication logic.

> **Academic demonstration only.** Use dummy pills. This prototype is not a medical device, is not clinically validated, and must not be used to administer real medication or make healthcare decisions. An acknowledgment is not proof of ingestion.

## Key features

- Six configurable daily dose slots with persistent NVS storage; three enabled by default.
- RTC-based reminders, buzzer, servo actuation and IR object detection.
- Button acknowledgment, missed-confirmation and dispensing-failure events.
- MAX30102 finger detection and independent HR/SpO2 estimates, with a minimum 30-second initial session and invalid-reading handling.
- DS18B20 probe temperature; six LCD pages and a local schedule editor.
- Blynk dashboard, connectivity status and separate cloud task.
- Per-slot daily attempt records, duplicate time checks and current-minute edit protection.

## System architecture

```mermaid
flowchart LR
    RTC[DS3231 RTC] --> MCU[ESP32 main loop]
    MAX[MAX30102] --> MCU
    TEMP[DS18B20] --> MCU
    IR[IR object sensor] --> MCU
    BTN[Multifunction button] --> MCU
    MCU --> LCD[16x2 LCD]
    MCU --> SERVO[SG90 servo]
    MCU --> BUZ[Buzzer driver]
    MCU <--> NVS[Preferences NVS]
    MCU <-->|FreeRTOS queues| NET[Cloud task]
    NET <-->|Wi-Fi| CLOUD[Blynk Cloud]
    CLOUD <--> DASH[Caregiver dashboard]
```

## Hardware

| Component | Purpose |
|---|---|
| ESP32 DevKit V1 | Main controller, Wi-Fi and FreeRTOS tasks |
| DS3231 | Real-time clock |
| 16×2 I2C LCD | Local display and setup menu |
| MAX30102 | Experimental optical pulse and SpO2 estimates |
| DS18B20 | Probe temperature |
| SG90 servo | Demonstration dispensing mechanism |
| IR sensor | Object/pill passage detection |
| Push button | LCD navigation, scheduling and acknowledgment |
| Buzzer + suitable driver | Local reminder |
| Regulated power supplies, breadboard, jumpers, resistors | Bench assembly |

### GPIO reference

| Interface | Pin |
|---|---|
| I2C SDA / SCL | GPIO21 / GPIO22 |
| Servo | GPIO18 |
| IR input | GPIO34 |
| Buzzer driver | GPIO26 |
| Button | GPIO27 |
| DS18B20 | GPIO4 |

See [Hardware Connections](docs/Hardware_Connections.md) for supply, pull-up, level-shifting and driver requirements.

## Firmware setup

1. Install Arduino IDE and the **esp32 by Espressif Systems** board package.
2. Install the libraries below in Library Manager. WiFi, Wire, Preferences and FreeRTOS are included with the ESP32 core.
3. Open `firmware/Smart_Medication_V2_5/Smart_Medication_V2_5.ino`.
4. Copy `secrets.example.h` to `secrets.h` in the same sketch folder. Set your own Blynk template ID/name, device authentication token, Wi-Fi SSID and password. Do not commit the local header. The repository intentionally cannot compile until this file exists.
5. Select **ESP32 Dev Module**, select the correct serial port, compile and upload.
6. Open Serial Monitor at **115200 baud**. Verify RTC, LCD, storage and sensor initialization before testing. If the RTC lost power, the `t` command sets it to sketch compilation time; check the resulting clock before any schedule demonstration.

| Library | Package |
|---|---|
| Blynk | Blynk |
| RTClib | RTClib by Adafruit |
| LCD | LiquidCrystal_I2C |
| Servo | ESP32Servo |
| OneWire | OneWire |
| Temperature | DallasTemperature |
| Optical sensor | SparkFun MAX3010x Pulse and Proximity Sensor Library |

The firmware uses SparkFun's `MAX30105.h` and `spo2_algorithm.h` for the MAX30102. See the [SparkFun reference example](https://github.com/sparkfun/SparkFun_MAX3010x_Sensor_Library/tree/master/examples/Example8_SPO2).

## Local controls and scheduling

Short-press to cycle through Time/Date, Temperature, Heart Rate, SpO2, Next Medication and System Status. From **NEXT MEDICATION**, hold for 2 to less than 5 seconds and release to enter setup. In the menu, spaced short presses change values; a double press within 350 ms advances a field. Hold 2–<5 seconds to advance or explicitly save on the save screen. Hold at least 5 seconds to cancel unsaved edits. Medication activity overrides setup; a fresh press acknowledges a detected dummy pill.

| Slot | Factory time | State |
|---|---|---|
| 1 | 08:00 | Enabled |
| 2 | 13:00 | Enabled |
| 3 | 20:00 | Enabled |
| 4–6 | 00:00 | Disabled |

Times are in 24-hour format. A slot already attempted today does not automatically dispense again that day. Failed attempts are not automatically retried. See the [illustrated user guide](docs/User_Guide.pdf) for all menu screens.

## Blynk configuration

Create an ESP32 Wi-Fi template and device in Blynk, and configure the following virtual datastreams. Use your own device credentials locally.

| Pin | Datastream | Type / range |
|---|---|---|
| V0 | Heart rate | Integer, 0–220 BPM |
| V1 | SpO2 | Integer, 0–100% |
| V2 | Temperature | Double, -55–125 °C |
| V3 | Medication status | String |
| V4 | Pill detected | Integer, 0–1 |
| V5 | Acknowledgment | Integer, 0–1 |
| V6 | Test dispense | Integer, 0–1, momentary push button (dummy pills only) |
| V7 | RTC time | String |
| V8 | Vitals status | String |
| V9 | Next dose | String |

Configure event codes `medication_reminder`, `missed_medication`, `abnormal_vitals` and `dispense_failure` and enable notifications for appropriate recipients. The local dashboard snapshot updates roughly each second; online publication is roughly every two seconds. Optical zero values indicate unavailable readings, not actual zero vitals. Offline notifications are best effort and not persistent across reboot.

## Repository layout

```text
ESP32-Smart-Medication-System/
├── firmware/
│   └── Smart_Medication_V2_5/
│       ├── Smart_Medication_V2_5.ino
│       └── secrets.example.h
├── docs/
│   ├── User_Guide.pdf
│   └── Hardware_Connections.md
├── images/
│   └── prototype.webp
├── README.md
└── .gitignore
```

## Limitations and future work

This is a breadboard-based academic prototype. The optical sensor and temperature estimates are not clinically calibrated; the button records acknowledgment rather than ingestion. Dispensing reliability, power loss recovery, network alert delivery and long-term operation require additional hardware validation. Future work could include an enclosed mechanism, reliable object counting, better optical shielding, calibration and more extensive fault testing.

## Acknowledgments

Built with Arduino ESP32, SparkFun MAX3010x, Blynk, RTClib, ESP32Servo, OneWire and DallasTemperature. Third-party libraries retain their respective licenses. No project-wide license has been selected yet.
"# ESP32-Smart-Medication-System" 
