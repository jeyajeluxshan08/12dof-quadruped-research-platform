# Calibration and diagnostic protocol (proposed, not validated)

1. **With actuator power off**, inspect linkage lengths, fasteners, mechanical stops and freedom of motion. Secure the robot on a stand before calibration.
2. Identify motor IDs using `hardware/SERVO_ID_MAP.md` and independently verify each physical joint.
3. Establish mechanical neutral references for each joint. This is not automatically the servo's raw position zero; record offset and sign conventions.
4. Command small safe movements one joint at a time with low speed and mechanical load removed; check that actual position follows command.
5. Compare mirrored joints under the same commanded posture; log servo-reported current, load, voltage, position and communication freshness.
6. Level the chassis by mechanical adjustment / validated joint offsets. Use IMU roll and pitch as **supplementary body-orientation observations**, not as a direct measurement of joint zero.
7. Repeat tests under known loading; investigate high current or abnormal error as a possible alignment/binding issue, not as definitive fault identification.
8. Validate current against an independent sensor before using it to claim physical electrical consumption; document sample rate and timestamp.

**No automatic diagnostic algorithm or calibration precision has yet been established by the provided files.**
