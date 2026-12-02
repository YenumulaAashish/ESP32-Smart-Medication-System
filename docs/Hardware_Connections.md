# Hardware connections

Target: ESP32 DevKit V1 (30-pin), firmware V2.5. All grounds must be common. Disconnect power before wiring. The pin assignments below follow the firmware; the power recommendations are for safe bench assembly and must be checked against your actual breakout modules.

| Component | Connection | ESP32 pin / supply |
|---|---|---|
| DS3231 RTC | SDA / SCL | GPIO21 / GPIO22 |
| 16×2 I2C LCD (0x27) | SDA / SCL | GPIO21 / GPIO22 through level shifter if LCD bus is 5 V |
| MAX30102 optical breakout | SDA / SCL | GPIO21 / GPIO22 |
| SG90 servo | Signal | GPIO18 |
| IR pill sensor | Digital output, active LOW | GPIO34 |
| Buzzer | Driver input | GPIO26 |
| Multifunction button | One terminal to GPIO, other to GND | GPIO27 (internal pull-up) |
| DS18B20 | DATA | GPIO4, 4.7 kΩ pull-up to 3.3 V |

## Power and electrical precautions

- Power the ESP32 through USB for bench testing. Use a separate regulated 5 V supply with adequate peak-current capacity for the servo; connect grounds together. Do not connect two independent 5 V sources together.
- Check DS3231, MAX30102 and IR breakout supply requirements. Use compatible 3.3 V I2C and logic levels; bare sensor ICs and different breakouts have different requirements. Do not feed 5 V logic into an ESP32 GPIO.
- A typical 5 V LCD backpack needs a bidirectional I2C level shifter if its SDA/SCL pull-ups are to 5 V. Keep ESP32-side pull-ups at 3.3 V.
- GPIO34 is input-only and has no internal pull-up. Ensure the IR module provides a defined, 3.3 V-safe output; add an external pull-up if required.
- Use a suitable transistor driver for the buzzer, with a base/gate resistor as appropriate and a flyback diode for an inductive buzzer. Verify its current and voltage ratings.
- Power DS18B20 VDD at 3.3 V, connect GND, and add a 4.7 kΩ data pull-up to 3.3 V. Verify the probe's actual wire colors before connecting.
- Use dummy pills only. The servo mechanism and pill detection are a demonstration and do not verify a prescribed dose or ingestion.

## I2C addresses

Typical addresses: LCD 0x27 (firmware setting), DS3231 0x68, MAX30102 0x57. Scan the bus if a module is not detected. Do not assume every LCD backpack has the same address.

## Bench checks

Verify the supply voltage before attaching electronics; confirm LCD and RTC, then temperature, button, IR, buzzer and servo movement with an empty mechanism. Use Serial Monitor at 115200 baud. See the [user guide](User_Guide.pdf) for operation and troubleshooting.
