# ESP32 pinout extracted from supplied prototype firmware

| Subsystem | ESP32 pin | Meaning |
|---|---|---|
| FE-URT-1 / servo UART | GPIO16 | Serial RX |
| FE-URT-1 / servo UART | GPIO17 | Serial TX |
| MPU-6050 | GPIO21 | I²C SDA |
| MPU-6050 | GPIO19 | I²C SCL (non-default; as in firmware) |
| RC receiver CH1..CH6 | 32, 33, 34, 35, 27, 14 | Six receiver inputs |
| ST7920 128×64 display | 18, 23, 25, 26 | CLK, DATA, CS, RST |

This table is a transcription of the supplied source, not an independently inspected wiring diagram. Do not wire electronics from this table alone without checking signal levels, power rails, grounds and servo variant requirements. FE-URT-1 is a communication bridge, not a per-motor current sensor.
