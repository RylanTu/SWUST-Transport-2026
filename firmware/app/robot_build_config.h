#ifndef ROBOT_BUILD_CONFIG_H
#define ROBOT_BUILD_CONFIG_H
/* 0正式比赛；1停车网页放置标定。 */
#define PLACEMENT_CALIBRATION_MODE 0
/* 只允许屏幕或实体发车按钮启动。 */
/* 整路线脉冲比例测试；屏幕IMU标定仍可使用。 */
#define NAV_RATIO_TEST_MODE 1
#define NAV_DISTANCE_TEST_MODE 0
#define BASIC_MOTION_ONLY 0
#define IMU_CALIBRATION_MODE 0
#define VISION_MECHANICAL_CALIBRATION_MODE 0
#define RAW_GRAB_DEBUG_MODE 0
#define NAV_POINT_CALIBRATION_MODE 0
#define WHEEL_CALIBRATION_MODE 0

/* 1启用实测地图导航。 */
#define NAV_FIELD_CALIBRATED 1

/* 比赛功能开关：未另说明时0关闭、1开启。 */
/* 平移固定为四轮位置目标加航向PID。 */
#define NAV_TRANSLATION_CONTROL_MODE 1
/* 1记录最终位置等待超时并继续任务。 */
#define NAV_POSITION_TIMEOUT_CONTINUE_ENABLED 1
/* 1启用各轮独立追赶加速。 */
#define NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED 0
/* 1暂存离站反向行驶，不先转180°。 */
#define NAV_TEMP_REVERSE_DEPARTURE_ENABLED 1
/* 1使用原始旋转PID；平移控制器独立。 */
#define NAV_TURN_LEGACY_PROFILE 1
/* 1完全无圆环时允许后退重识别。 */
#define NAV_STATION_NO_RING_RETREAT_ENABLED 1
/* 1圆角道路；0分段直线。 */
#define NAV_CURVE_ENABLED 1
/* 原料区到站偏移总开关。 */
#define NAV_RAW_ROUTE_COMP_ENABLED 1
/* 原料区左右偏移独立开关。 */
#define NAV_RAW_LATERAL_COMP_ENABLED 1
/* 1先取可见待取颜色，转盘槽位仍按任务码。 */
#define RAW_COLOR_FIRST_ENABLED 1
/* 1发车前使用紧凑上电姿态。 */
#define START_PROJECTION_POSE_ENABLED 1
/* 1启用当前已确认的车上姿态。 */
#define PLACEMENT_TRAY_CONFIRMED 1
#endif
