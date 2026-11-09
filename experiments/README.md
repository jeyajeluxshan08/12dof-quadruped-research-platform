# Experimental evidence and limitations

The CSVs provided are **per-motor summary tables**, not raw time-series logs. They preserve historical reported telemetry from the paper:

- `standing/standing_test_motor_summary.csv`: standing condition, nominal duration 351.1 s.
- `back_pushup/back_pushup_motor_summary.csv`: periodic rear push-up motion; reported active duration 388.4 s.

`mean_current_a`/`peak_current_a` and equivalent headings refer to **STS3215 internal feedback**. They are not calibrated direct measurements of total supply current, and servo readings were polled sequentially. Servo-reported voltage is not a separately measured battery/logic/actuator-rail voltage. Some recorded temperatures (e.g. 150 °C spikes) may reflect data-quality anomalies. Keep implausible samples flagged until a documented filtering or communication-error analysis is performed.

**Missing for independent reproduction:** raw CSV with per-sample timestamps, joint-command traces, explicit sampling-rate assessment, repeated trials, methods to identify the active segment, independent current/voltage logging, speed/foot-slip measurements for walking.

**Do not claim the summarized standing test proves ±0.09° tracking accuracy**; position changes are near a quantization step. Do not claim stationary IMU standard deviation proves dynamic stability.
