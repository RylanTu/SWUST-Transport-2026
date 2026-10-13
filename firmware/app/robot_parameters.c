/* Fixed firmware values. Edit here, rebuild and flash STM32.
 * Web threshold/placement storage is intentionally independent. */
#include "navigation_config.h"
#include "placement_config.h"
#include "raw_height_config.h"
#include "raw_grab_config.h"
#include "start_projection_config.h"
#include "gripper_config.h"

/* navigation_config.h */
const float NAV_DISTANCE_TEST_DISTANCE_MM = 1000.0f;
const float NAV_PARK_FORWARD_EXTRA_MM = 20.0f;
const float NAV_PARK_LEFT_EXTRA_MM = 10.0f;
const float NAV_WORLD_X_SIGN = (-1.0f);
const float NAV_WORLD_Y_SIGN = (1.0f);
const float NAV_POSITION_PULSES_PER_REV = 3200.0f;
const int NAV_POSITION_LOOKAHEAD_MS = 150;
const int NAV_POSITION_START_TIMEOUT_MS = 150;
const int NAV_POSITION_FINISH_TIMEOUT_MS = 600;
const int NAV_POSITION_FINISH_RETRIES = 1;
const float NAV_POSITION_TOLERANCE_PULSES = 32.0f;
const int NAV_POSITION_FEEDBACK_STALE_MS = 350U;
const float NAV_POSITION_CATCHUP_MS = 300.0f;
const float NAV_POSITION_CATCHUP_MAX_RPM = 60.0f;
const int NAV_ROUTE_SPEED = 200;
const int NAV_START_SPEED = 200;
const int NAV_DOCK_SPEED = 55;
const int NAV_ROUTE_RAMP_MS = 450;
const int NAV_ROUTE_BRAKE_MS = 600;
const float NAV_HEADING_KP = 4.0f;
const float NAV_HEADING_KD = 7.5f;
const float NAV_HEADING_D_FILTER_ALPHA = 0.25f;
const float NAV_HEADING_MAX_OUTPUT = 30.0f;
const float NAV_TURN_TOLERANCE_DEG = 2.0f;
const float NAV_TURN_D_FILTER_ALPHA = 0.60f;
const float NAV_TURN_BRAKE_ZONE_DEG = 4.0f;
const float NAV_TURN_APPROACH_MIN_OUTPUT = 12.0f;
const float NAV_TURN_APPROACH_SLOW_RATE = 0.5f;
const float NAV_TURN_D_BRAKE_FRACTION = 0.70f;
#if NAV_TURN_LEGACY_PROFILE
const int NAV_TURN_ACCELERATION = 230;
const float NAV_TURN_KP = 2.0f;
const float NAV_TURN_KD = 0.8f;
const float NAV_TURN_MAX_OUTPUT = 230.0f;
const float NAV_HALF_TURN_KP = 2.0f;
const float NAV_HALF_TURN_KD = 0.8f;
const float NAV_HALF_TURN_MAX_OUTPUT = 230.0f;
const float NAV_TURN_FINAL_KP = 2.0f;
const float NAV_HALF_TURN_FINAL_KP = 2.0f;
const float NAV_TURN_FINAL_KI = 0.05f;
const float NAV_TURN_FINAL_KD = 0.4f;
const float NAV_TURN_FINAL_MAX_OUTPUT = 230.0f;
const float NAV_HALF_TURN_FINAL_MAX_OUTPUT = 230.0f;
#else
const int NAV_TURN_ACCELERATION = 150;
const float NAV_TURN_KP = 4.0f;
const float NAV_TURN_KD = 8.0f;
const float NAV_TURN_FINAL_KD = 1.0f;
const float NAV_TURN_FINAL_KI = 0.0f;
const float NAV_TURN_FINAL_MAX_OUTPUT = 170.0f;
const float NAV_HALF_TURN_FINAL_MAX_OUTPUT = 35.0f;
const float NAV_TURN_MAX_OUTPUT = 170.0f;
const float NAV_HALF_TURN_KP = 3.6f;
const float NAV_HALF_TURN_KD = 6.0f;
const float NAV_HALF_TURN_MAX_OUTPUT = 115.0f;
#endif
const float NAV_DISTANCE_SCALE_REFERENCE = 2.500f;
#if !NAV_RATIO_TEST_MODE
const float NAV_FORWARD_DISTANCE_SCALE = 2.500f;
const float NAV_LATERAL_DISTANCE_SCALE = 2.590f;
#endif
const int NAV_QR_SPEED = 130;
const float NAV_QR_SLOW_BEFORE_MM = 450.0f;
const float NAV_QR_SLOW_AFTER_MM = 450.0f;
const float NAV_STATION_NO_RING_RETREAT_MM = 25.0f;
const int NAV_COARSE_ALIGN_SPEED = 100;
const int NAV_FINE_ALIGN_SPEED = 60;
const float NAV_CURVE_RADIUS_MM = 100.0f;
const float NAV_CURVE_TRACK_OFFSET_MM = 20.0f;
const int NAV_CURVE_SPEED = 100;
const int NAV_CENTER_CURVE_BRAKE_MS = 700;
const int NAV_CENTER_CURVE_RAMP_MS = 700;
const float NAV_CENTER_TURN_APPROACH_SHORTEN_MM = 25.0f;
const int NAV_TRIM_SPEED = 25;
const float NAV_ROAD_HEADING_TOLERANCE_DEG = 1.0f;
const float NAV_STATION_HEADING_TOLERANCE_DEG = 0.5f;
const float NAV_STATION_LINE_KI = 0.08f;
const float NAV_STATION_LINE_I_MAX_DEG = 0.30f;
const float NAV_STATION_LINE_I_ACTIVE_DEG = 3.0f;
const float NAV_START1_FIRST_RAW_LATERAL_EXTRA_MM = (-80.0f);
const float NAV_FIRST_RAW_LATERAL_EXTRA_MM = (-90.0f);
const float NAV_TEMP_TO_RAW_LATERAL_EXTRA_MM = 90.0f;
const float NAV_RAW_TO_ROUGH_SHORTEN_MM = 30.0f;

const float NAV_RAW_APPROACH_EXTRA_MM = NAV_RAW_LONGITUDINAL_COMPENSATION(0.0f);
const float NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM = NAV_RAW_LONGITUDINAL_COMPENSATION(30.0f);
const float NAV_TEMP_TO_RAW_SHORTEN_MM = NAV_RAW_LONGITUDINAL_COMPENSATION(30.0f);

/* placement_config.h */
const float ARM_RETRACT_PUSH_MM = 10.0f;
const float STATION_DETECT_PUSH_MM = 1.0f;
const int ARM_PUSH_SPEED_RPM = 1600;
const int ARM_FINAL_RETRACT_SPEED_RPM = 1200;
const int ARM_LIFT_SPEED_RPM = 3000;
const float ARM_PARALLEL_PUSH_MIN_MM = 20.0f;
const int ARM_PARALLEL_LIFT_MIN_MM = 30;
const float ARM_PARALLEL_PUSH_WAYPOINT_MM = 21.0f;
const int ARM_PARALLEL_LIFT_WAYPOINT_MM = 31;
const int ARM_YAW_START_LIFT_MM = 24;
const float TRAY_INDEX_ARM_CLEAR_YAW_DEG = 120.0f;
const int ROUGH_CENTER_GRIP_SETTLE_MS = 120U;
const int ROUGH_TRANSFER_BLOCK_HEIGHT_MM = 60;
const int ROUGH_TRANSFER_CLEARANCE_MM = 20;
const int TRAY_PICKUP_CLEARANCE_MM = 8;

/* BEGIN_PLACEMENT_POSES */
const int TRAY_PICKUP_LIFT_MM = 35;
const int TRAY_DROPOFF_LIFT_MM = 25;
const int PLACEMENT_BLOCK_STACK_HEIGHT_MM = 60;
const unsigned char station_slot_order[3] = {1, 2, 3};
const PlacementPose placement_tray = {1.0f, 35, 52.9f, 1};
const PlacementPose placement_rough_flat[3] = {
    {111.5f, 128, 227.8f, 1},
    {46.2f, 128, 180.0f, 1},
    {114.0f, 128, 133.8f, 1}
};
const PlacementPose placement_rough_pickup[3] = {
    {111.5f, 128, 227.5f, 1},
    {46.5f, 128, 180.0f, 1},
    {114.0f, 128, 134.0f, 1}
};
const PlacementPose placement_temp_flat[3] = {
    {111.0f, 128, 227.8f, 1},
    {46.5f, 128, 180.0f, 1},
    {114.0f, 128, 134.0f, 1}
};
const PlacementPose placement_temp_stack[3] = {
    {111.0f, 68, 227.8f, 1},
    {46.5f, 68, 180.0f, 1},
    {114.0f, 68, 134.0f, 1}
};
/* END_PLACEMENT_POSES */

/* raw_height_config.h */
const float RH_CAMERA_X_MM = 0.0f;
const float RH_CAMERA_Y_MM = 200.0f;
const float RH_CAMERA_HEIGHT_MM = 330.0f;
const float RH_TARGET_HEIGHT_MM = 145.0f;
const float RH_PIVOT_X_MM = 0.563540413f;
const float RH_PIVOT_Y_MM = -13.58488976f;
const float RH_REACH_OFFSET_MM = 90.74828255f;
const float RH_REACH_PER_PUSH = 1.059669354f;
const float RH_YAW_CENTER_DEG = 178.1f;
const float RH_YAW_SIGN = -1.0f;
const float rh_grasp_lift_mm = 45.0f;
const float RH_PUSH_MIN_MM = 1.0f;
const float RH_PUSH_MAX_MM = 190.0f;
const float RH_YAW_MIN_DEG = 0.0f;
const float RH_YAW_MAX_DEG = 360.0f;
const float raw_ground_h[9] = {-0.7115465981f,-0.001980786428f,244.797033f,-0.007450319609f,0.7024441957f,34.89247634f,-0.00003745881771f,-0.00009694498175f,1.0f};
const float raw_corner_uv[8] = {2.0f,0.0f,637.0f,0.0f,637.0f,479.0f,2.0f,479.0f};
const float raw_sampled_hull_uv[16] = {562.0f,106.0f,554.0f,425.0f,452.0f,428.0f,344.0f,428.0f,183.0f,424.0f,126.0f,422.0f,122.0f,106.0f,343.0f,105.0f};

/* Boot, servo and parked placement settings. */
const float RAW_IMAGE_CENTER_U = 340.0f;
const float RAW_IMAGE_CENTER_V = 140.0f;
const int RAW_DEBUG_READY_PUSH_MM = 40;
const int RAW_DEBUG_GRAB_HEIGHT_MM = 45;
const int RAW_DEBUG_LIFT_MAX_MM = 135;
const int RAW_DEBUG_PUSH_LIMIT_MM = 190;
const float RAW_DEBUG_YAW_COMMAND_DEG = 180.0f;
const float RAW_DEBUG_PUSH_PULSES_PER_MM = 25.465f;
const float RAW_ALIGN_XX_MM_PER_PX = 1.5326f;
const float RAW_ALIGN_XY_MM_PER_PX = 0.0f;
const float RAW_ALIGN_YX_MM_PER_PX = 0.0f;
const float RAW_ALIGN_YY_MM_PER_PX = 1.5326f;
const float RAW_ALIGN_TOLERANCE_PX = 2.0f;
const int RAW_ALIGN_CONFIRMATIONS = 2;
const int RAW_ALIGN_MAX_ROUNDS = 20;
const float RAW_ALIGN_MAX_STEP_MM = 10.0f;
const float RAW_ALIGN_MAX_TOTAL_MM = 0.0f;
const int RAW_ALIGN_SPEED = 25;
const int RAW_ALIGN_SETTLE_MS = 500;
const int RAW_ALIGN_VISION_TIMEOUT_MS = 5000U;
const int RAW_ALIGN_PAUSE_TIMEOUT_MS = 3000U;
const float START_PROJECTION_SERVO_ANGLE_DEG = 30.0f;
const float START_PROJECTION_PUSH_MM = 160.0f;
const int START_PROJECTION_PUSH_DELAY_MS = 500;
const float ARM_LEGACY_BOOT_YAW_DEG = 52.9f;
const float TRAY_LEGACY_BOOT_ANGLE_DEG = 60.0f;
const float ARM_SERVO_RATE_DEG_S = 300.0f;
const float TRAY_SERVO_RATE_DEG_S = 1000.0f;
const float SERVO_RAMP_FRACTION = 0.15f;
const float GRIP_CLOSE_TIME_MS = 180.0f;
const float GRIP_OPEN_COMMAND_ANGLE_DEG = 34.0f;
const float GRIP_OPEN_TIME_MS = 180.0f;
