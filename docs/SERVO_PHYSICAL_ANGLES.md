# Servo angles use physical output degrees

All arm, claw and tray APIs now use output angles directly. There is no hidden
7.9 degree arm offset or 1 degree claw offset. Enter 30 to command a 30 degree
PWM output. These are nominal servo/PWM angles, not measured encoder feedback.
The arm's obsolete 25.8 degree lower clamp is now zero.

Existing explicitly compensated arm commands and placement poses were reduced
by 7.9 degrees to preserve their previous output position. Claw command
constants were reduced by 1 degree. For example the existing placement angles
141.9/189.9/236.9 become 134/182/229; 61.8 becomes 53.9 on the tray.
These are examples from the current measured configuration, not new poses.
Home 62.8 becomes 54.9. The current compact startup angle remains 30 degrees.
Relative slot angle differences and chassis navigation headings are unchanged.

Web placement JSON already stores yaw_actual_deg and is left unchanged. Export
now writes it directly, as does RAW_DEBUG_YAW_COMMAND_DEG. Manual firmware
calibration commands no longer add 7.9. Plane/circle fits and fine-grasp samples
already use physical PWM angles, so their coordinates and fitted centre stay
unchanged. They must not be offset a second time.

Rebuild and flash STM32. Deploy the matching web code before exporting another
placement/raw-debug header; older web exporters reintroduce compensated command
angles. Existing screen route/IMU controls are unaffected. No device was flashed
or Jetson service restarted as part of this local change.
