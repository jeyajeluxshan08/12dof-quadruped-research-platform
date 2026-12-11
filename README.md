
# 12-DOF Quadrupedal Robot Research Platform

**Final-Year Engineering Project | 2026**

Robotics · Mechatronics · Embedded Systems · IoT

A locally fabricated quadrupedal research prototype integrating 12 serial-bus actuators, ESP32-based motion control, modular mechanical design, and MQTT telemetry for experimental evaluation.

![12-DOF Quadrupedal Robot Prototype](quadruped-prototype.png)

### Project Highlights

| Robot | Embedded Control | Telemetry | Modelling |
|:---:|:---:|:---:|:---:|
| 12 DOF | ESP32 | MQTT | MATLAB |
| 12 STS3215 Servos | FE-URT-1 | MPU-6050 IMU | URDF (Preliminary) |

**Demonstrated:** Standing, sitting, forward/backward walking, body sway and push-up motions.

**Research status:** Prototype testing completed for selected motions; advanced navigation and ROS 2/Gazebo validation remain in progress.

[Watch Robot Demonstration](experiments/Videos/quadruped_movement_demonstration.mp4) · [View Telemetry Dashboard](dashboard/telemetry-dashboard.html)


## Existing hardware and software

- Four 3-joint legs: hip roll, hip pitch and linkage-driven knee pitch
- Twelve FEETECH STS3215 serial-bus servos; ESP32 controller; FE-URT-1 servo-bus interface
- MPU-6050 IMU and an operator-controlled gait implementation
- MQTT telemetry dashboard for per-servo position, reported current, reported load, reported voltage, temperature, and IMU
- MATLAB kinematic development; preliminary URDF / Gazebo integration **not released or fully validated here**

**Experimental scope:** standing and repeated rear push-up datasets have historical summary tables. Walking has been demonstrated qualitatively; this repository does not claim quantitative walking validation.

## Where to find things

| Folder | Purpose | Availability in this starter |
|---|---|---|
| `firmware/esp32/` | ESP32 controller and servo telemetry | Sanitized supplied prototype source, **not bench revalidated** |
| `dashboard/` | MQTT web telemetry dashboard | Supplied prototype HTML |
| `hardware/` | Bill of materials, pinout, electrical checks, future CAD/STL | Templates and notes; CAD/STL not yet included |
| `models/urdf/` | Robot description and meshes | Placeholder; pending author upload |
| `simulation/` | MATLAB trajectories, ROS 2 and Gazebo work | Placeholder; pending verification and upload |
| `experiments/` | Test descriptions, summaries, later raw logs | Two supplied summary CSV files; no raw sample-by-sample logs |
| `docs/` | Assembly, calibration, reproducibility and publication notes | Starter documentation |

## Getting started

1. Read `docs/RELEASE_CHECKLIST.md` and `hardware/POWER_SAFETY.md` before assembling or powering hardware.
2. Consult `hardware/PINOUT.md`; independently verify against your installed hardware.
3. For the Arduino sketch, copy `secrets.example.h` to `secrets.h` in the sketch folder and supply **your own** Wi-Fi details. `secrets.h` must never be committed.
4. Use `dashboard/telemetry-dashboard.html` to visualize published MQTT topics; the example currently uses a public broker for development. Do not transmit sensitive data over it.
5. Check `experiments/README.md` for limitations of the historical current, voltage and IMU results.

## Scientific and measurement limitations

- Each reported servo current is returned by the STS3215 feedback mechanism; the FE-URT-1 provides a communication interface and does not separately sense each motor's current.
- Feedback is polled sequentially (the source configures one motor query per 120 ms); sums of cached servo readings are **not calibrated or synchronous total supply-current measurements**.
- A servo-reported voltage is **not** an independent reading of battery, 9 V actuator rail, or 5 V logic rail.
- The reported position resolution and stationary IMU variation do not by themselves establish precision tracking or dynamic stability.
- Do not assume the mechanical zero settings, servo voltage rating, or joint directions match your hardware; verify before using motor commands.
- Hardware-to-robot compatibility and safe operation are the user's responsibility. Keep motion modes disabled until assembly, joint limits and power are checked.

## Reproducibility and availability

This repository is being assembled in stages. Firmware and dashboard code are supplied as unverified prototype snapshots; **CAD/STL, URDF, build-specific costs, raw logs, ROS 2 controller files, complete assembly instructions, and full validation are not yet available.** An empty folder or plan does not mean a deliverable has been published.

See `docs/RELEASE_CHECKLIST.md` for the remaining requirements. If public, link the **actual repository URL** from your paper. Include a commit hash or release tag used for experiments; do not claim complete reproduction until the essential materials have been published.

## Authors, license and citation

The author list, coauthor approval, reuse license and persistent paper DOI must be verified before adding a `LICENSE` or `CITATION.cff`. The presence of source files in a public repository is **not** a grant of open-source permission. See `docs/PUBLICATION_AND_RIGHTS.md`.
