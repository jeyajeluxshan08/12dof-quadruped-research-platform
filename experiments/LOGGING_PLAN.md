# Suggested next logging experiment

Capture: `pc_time`, `robot_ms`, motor ID, command_raw, position_raw, position_deg, load_raw, current_raw, current_a, voltage_v, temperature_c, moving; add test condition, firmware commit, battery charge and hardware setup identifiers.

Record a reference current waveform using a suitable external sensor (individual servo branch and/or all-servos supply) with known calibration, sample rate and timestamp alignment. Check the actual servo telemetry update frequency, packet loss and aliasing.

For walking add controlled distance, elapsed time, commanded speed, repeated trials, floor surface, foot-slip estimate and time-aligned IMU/video reference. Do not invent readings.
