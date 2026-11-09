# Power and motor safety

- Verify the **exact STS3215 12 V variant** installed and the documented allowable input voltage, torque and stall-current rating. Do not infer limits from the generic name STS3215.
- The research manuscript describes an 11.1 V LiPo battery with separate nominal 9 V actuator and 5 V logic rails; the regulator models, current ratings, wire gauges and fuse values were not provided.
- Use properly rated conductors, connectors, fusing, regulators and an accessible emergency power cut-off; do not short LiPo cells or test intentional sustained stalls.
- To measure total servo current, use a suitably rated sensor **in series with the servo supply branch after the regulator and before the split to the twelve servos**; do not mistake the FE-URT-1 for a supply current meter.
- When observing an individual motor's supply current, instrument only that motor's positive power branch, with the right instrument and protective setup.
- A dashboard sum of internal servo current feedback is not a synchronized or independently validated battery-current measurement.
- Confirm correct common grounds, UART signal compatibility and logic-rail stability before enabling the gait controller.
