#ifndef START_PROJECTION_CONFIG_H
#define START_PROJECTION_CONFIG_H
#include "robot_build_config.h"
#include "navigation_ratio_test.h"
/* 1: compact power-on pose; 0: original power-on pose. */
extern const float START_PROJECTION_SERVO_ANGLE_DEG;
#define START_PROJECTION_YAW_DEG START_PROJECTION_SERVO_ANGLE_DEG
extern const float START_PROJECTION_PUSH_MM;
/* Allow drivers to settle after initialization before the first push. */
extern const int START_PROJECTION_PUSH_DELAY_MS;
extern const float ARM_LEGACY_BOOT_YAW_DEG;
extern const float TRAY_LEGACY_BOOT_ANGLE_DEG;
/* Parked calibration and chassis-only tests retain the old boot pose. */
#define START_PROJECTION_ACTIVE \
    (START_PROJECTION_POSE_ENABLED && !PLACEMENT_CALIBRATION_MODE && !BASIC_MOTION_ONLY && !IMU_CALIBRATION_MODE && \
     !VISION_MECHANICAL_CALIBRATION_MODE && !RAW_GRAB_DEBUG_MODE && \
     !NAV_POINT_CALIBRATION_MODE && !WHEEL_CALIBRATION_MODE && !NAV_DISTANCE_TEST_MODE)
#define ARM_BOOT_PWM_YAW_DEG \
    (START_PROJECTION_ACTIVE ? START_PROJECTION_SERVO_ANGLE_DEG : ARM_LEGACY_BOOT_YAW_DEG)
#define TRAY_BOOT_ANGLE_DEG \
    (START_PROJECTION_ACTIVE ? 0.0f : TRAY_LEGACY_BOOT_ANGLE_DEG)
#endif
