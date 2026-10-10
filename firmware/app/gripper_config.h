#ifndef GRIPPER_CONFIG_H
#define GRIPPER_CONFIG_H
#include "servo_motion_profile.h"
/* Actual claw output angle. Legacy opening was 44 degrees. */
#define GRIP_OPEN_COMMAND_ANGLE_DEG 34.0f
/* Interpolation duration in ms; legacy value: 300. No extra dwell. */
#define GRIP_OPEN_TIME_MS 180.0f
#endif
