# MQTT browser dashboard

This file is the prototype dashboard originally supplied for this project, copied into `telemetry-dashboard.html`. It uses JavaScript libraries hosted on external CDNs and defaults to a publicly accessible MQTT WebSocket broker. Verify the source, browser permissions and data privacy before using it online. If the device telemetry changes format, update and document both firmware and dashboard together.

The **Total Current** card sums last-received per-motor servo feedback values. It is not a synchronized or externally calibrated total supply-current measurement. CSV recording is browser-side and must be explicitly enabled. No automatic fault classifier or joint-zero calibration is demonstrated by this dashboard alone.
