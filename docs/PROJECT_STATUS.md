# What is implemented and what is planned?

| Item | Evidence/status |
|---|---|
| Physical 12-DOF robot | Manuscript reports assembled prototype; design files not supplied in this repository |
| ESP32 gait controller | Source included as sanitized prototype snapshot; hardware behavior not independently re-tested here |
| STS3215 actuator feedback | Code accesses position, load, voltage, current and temperature; feedback measurement accuracy not calibrated externally |
| MQTT live dashboard | HTML and browser-side CSV recording supplied; no new live-device verification here |
| Remote walking, sitting and push-up modes | Reported in paper; quantitative walking data not present |
| Static standing and push-up data | Summary CSVs included; cannot reconstruct full trace or true power peaks from summaries |
| Full URDF and Gazebo dynamic control | Release and validation pending |
| Automated zero calibration or fault classification | Proposed future work, not demonstrated by provided data |
| Full independent reproducibility | Pending CAD, wiring, BOM, exact software versions, test instructions and raw data |
