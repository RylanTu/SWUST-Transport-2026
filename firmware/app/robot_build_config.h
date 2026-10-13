#ifndef ROBOT_BUILD_CONFIG_H
#define ROBOT_BUILD_CONFIG_H
/* 0: normal competition; 1: parked web placement calibration. */
#define PLACEMENT_CALIBRATION_MODE 0
/* 1: wait for vision ready and start in zone 2; 0: screen route confirmation. */
#define AUTO_START_ZONE2_WHEN_VISION_READY 0
/* Full-route pulse-ratio test; screen IMU calibration remains available. */
#define NAV_RATIO_TEST_MODE 1
#define NAV_DISTANCE_TEST_MODE 0
#define BASIC_MOTION_ONLY 0
#define IMU_CALIBRATION_MODE 0
#define VISION_MECHANICAL_CALIBRATION_MODE 0
#define RAW_GRAB_DEBUG_MODE 0
#define NAV_POINT_CALIBRATION_MODE 0
#define WHEEL_CALIBRATION_MODE 0

/* 1: enable navigation with the measured geometry. */
#define NAV_FIELD_CALIBRATED 1

/* Competition behavior: 0 disables, 1 enables unless stated otherwise. */
/* Translation is fixed to wheel position targets with heading PID. */
#define NAV_TRANSLATION_CONTROL_MODE 1
/* 1=log a final-position timeout and continue */
#define NAV_POSITION_TIMEOUT_CONTINUE_ENABLED 1
/* 1=individual wheel catch-up boosts */
#define NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED 0
/* 1=reverse out of temp without a half-turn */
#define NAV_TEMP_REVERSE_DEPARTURE_ENABLED 1
/* 1=original turn PID; translation PID is separate */
#define NAV_TURN_LEGACY_PROFILE 1
/* 1=retreat once if no rings are visible */
#define NAV_STATION_NO_RING_RETREAT_ENABLED 1
/* 1=rounded road corners, 0=straight segments */
#define NAV_CURVE_ENABLED 1
/* master switch for raw arrival offsets */
#define NAV_RAW_ROUTE_COMP_ENABLED 1
/* independent raw left/right offsets */
#define NAV_RAW_LATERAL_COMP_ENABLED 1
/* 1=first visible pending color; tray assignment follows task code */
#define RAW_COLOR_FIRST_ENABLED 1
/* 1=compact boot pose before launch */
#define START_PROJECTION_POSE_ENABLED 1
/* 1=current measured tray pose is enabled */
#define PLACEMENT_TRAY_CONFIRMED 1
#endif
