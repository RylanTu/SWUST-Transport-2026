#ifndef GRIPPER_CONFIG_H
#define GRIPPER_CONFIG_H
#include "servo_motion_profile.h"
/* 夹爪实际张开角；旧值为44°。 */
extern const float GRIP_OPEN_COMMAND_ANGLE_DEG;
/* 插值时间，单位ms；旧值为300ms，不另加等待。 */
extern const float GRIP_OPEN_TIME_MS;
#endif
