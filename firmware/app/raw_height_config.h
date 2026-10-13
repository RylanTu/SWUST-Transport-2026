#ifndef RAW_HEIGHT_CONFIG_H
#define RAW_HEIGHT_CONFIG_H
#define RAW_HEIGHT_CALIBRATED 1
extern const float raw_ground_h[9];
#define RAW_FULL_FRAME_FIT 1
extern const float RH_CAMERA_X_MM;
extern const float RH_CAMERA_Y_MM;
extern const float RH_CAMERA_HEIGHT_MM;
extern const float RH_TARGET_HEIGHT_MM;
extern const float RH_PIVOT_X_MM;
extern const float RH_PIVOT_Y_MM;
extern const float RH_REACH_OFFSET_MM;
extern const float RH_REACH_PER_PUSH;
extern const float RH_YAW_CENTER_DEG;
extern const float RH_YAW_SIGN;
extern const float rh_grasp_lift_mm;
#define RH_GRASP_LIFT_MM rh_grasp_lift_mm
extern const float RH_PUSH_MIN_MM;
extern const float RH_PUSH_MAX_MM;
extern const float RH_YAW_MIN_DEG;
extern const float RH_YAW_MAX_DEG;
extern const float raw_corner_uv[8];
#define RAW_SAMPLED_HULL_POINTS 8
extern const float raw_sampled_hull_uv[16];
#endif
