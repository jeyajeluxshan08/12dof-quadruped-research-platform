# ESP32 source snapshot

The sketch is a **sanitized copy of the code supplied for this project**, not a separately compiled or hardware-validated release. The original included live Wi-Fi credentials, which have been intentionally removed here.

## Setup

1. Install the Arduino/ESP32 toolchain and required libraries as determined by the `#include` statements (document exact tested versions before public release).
2. Copy `quadruped_esp32/secrets.example.h` to `quadruped_esp32/secrets.h` and edit only the local file.
3. Verify motor IDs, joint directions, pin assignments, servo limits and voltage rating. Secure the robot before initial motion.
4. Verify UART baud and FE-URT-1 wiring; then compile and test with the actuators mechanically unloaded and safe limits.

`secrets.h` is ignored by Git. Do not put actual passwords into any tracked source file or issue discussion.
