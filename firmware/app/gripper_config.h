#ifndef GRIPPER_CONFIG_H
#define GRIPPER_CONFIG_H
#include "servo_motion_profile.h"
/* Actual claw output angle. Legacy opening was 44 degrees. */
extern const float GRIP_OPEN_COMMAND_ANGLE_DEG;
/* Interpolation duration in ms; legacy value: 300. No extra dwell. */
extern const float GRIP_OPEN_TIME_MS;
#endif
