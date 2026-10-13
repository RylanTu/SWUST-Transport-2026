#ifndef NAVIGATION_CONFIG_H
#define NAVIGATION_CONFIG_H
#include "robot_build_config.h"
#include "../drivers/motor/car_xy_scale.h"
#include "navigation_ratio_test.h"
/* 单段距离测试：0比赛、1手动测试；每段等待屏幕发车握手。方向0全部、1前、2后、3左、4右。 */
#if NAV_RATIO_TEST_MODE
#undef NAV_DISTANCE_TEST_MODE
#define NAV_DISTANCE_TEST_MODE 0
#endif
#ifndef NAV_DISTANCE_TEST_MODE
#define NAV_DISTANCE_TEST_MODE 0
#endif
#define NAV_DISTANCE_TEST_DIRECTION 0
extern const float NAV_DISTANCE_TEST_DISTANCE_MM;
#define NAV_DISTANCE_TEST_SPEED NAV_ROUTE_SPEED
#if NAV_DISTANCE_TEST_MODE != 0 && NAV_DISTANCE_TEST_MODE != 1
#error Invalid NAV_DISTANCE_TEST_MODE
#endif
#if NAV_DISTANCE_TEST_DIRECTION < 0 || NAV_DISTANCE_TEST_DIRECTION > 4
#error Invalid NAV_DISTANCE_TEST_DIRECTION
#endif
/* 地图使用世界坐标，单位mm。节点微小偏移在离站前撤销，图连接和障碍编号不变。 */
/* 暂存区侧道路整体内移，来回方向共用同一几何位置，避免再次追加离站回退。 */
#define NAV_TEMP_ROAD_INSET_MM 30
#define NAV_GRID_X0 (275 + NAV_TEMP_ROAD_INSET_MM)
#define NAV_GRID_X1 1200
#define NAV_GRID_X2 2125
#define NAV_GRID_Y0 275
#define NAV_GRID_Y1 1200
#define NAV_GRID_Y2 2125
#define NAV_POINT_INITIALIZER { \
 {NAV_GRID_X0,NAV_GRID_Y0},{NAV_GRID_X1,NAV_GRID_Y0},{NAV_GRID_X2,NAV_GRID_Y0}, \
 {NAV_GRID_X0,NAV_GRID_Y1},{NAV_GRID_X1,NAV_GRID_Y1},{NAV_GRID_X2,NAV_GRID_Y1}, \
 {NAV_GRID_X0,NAV_GRID_Y2},{NAV_GRID_X1,NAV_GRID_Y2},{NAV_GRID_X2,NAV_GRID_Y2} }
#define NAV_TRIM_INITIALIZER {{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}}
#define NAV_STATION_YAW_INITIALIZER {0,0,90,-90,-180}
#define NAV_DOCK_INITIALIZER {0,0,0,0,0}
#define NAV_START_INITIALIZER {{2250,150},{2250,2250}}
/* 仅用于最后停车连接段，按当前车头方向：前进为正，左移转换为负横向量。 */
extern const float NAV_PARK_FORWARD_EXTRA_MM;
extern const float NAV_PARK_LEFT_EXTRA_MM;
extern const float NAV_WORLD_X_SIGN;
extern const float NAV_WORLD_Y_SIGN;
/* 平移固定使用四轮绝对位置目标并保留航向PID；原地转向保留独立旋转控制。 */
#if NAV_TRANSLATION_CONTROL_MODE != 1
#error Translation_requires_position_mode
#endif
/* 须与驱动器细分一致：16细分对应每圈3200脉冲。 */
extern const float NAV_POSITION_PULSES_PER_REV;
extern const int NAV_POSITION_LOOKAHEAD_MS;
extern const int NAV_POSITION_START_TIMEOUT_MS;
extern const int NAV_POSITION_FINISH_TIMEOUT_MS;
extern const int NAV_POSITION_FINISH_RETRIES;
/* 按当前轮距换算，约为3mm。 */
extern const float NAV_POSITION_TOLERANCE_PULSES;
/* 轮位置反馈新鲜且航向有效时，到位等待超时只记录并继续。 */
extern const int NAV_POSITION_FEEDBACK_STALE_MS;
extern const float NAV_POSITION_CATCHUP_MS;
extern const float NAV_POSITION_CATCHUP_MAX_RPM;
/* 各轮独立追赶可能与航向修正相互干扰；默认关闭，保持底盘混合器给出的速度比例。 */
#if NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED != 0 && NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED != 1
#error Invalid NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED
#endif
extern const int NAV_ROUTE_SPEED;
extern const int NAV_START_SPEED;
extern const int NAV_DOCK_SPEED;
/* 1暂存离站保持−180°反向行驶；0先转回0°。 */
#if NAV_TEMP_REVERSE_DEPARTURE_ENABLED != 0 && NAV_TEMP_REVERSE_DEPARTURE_ENABLED != 1
#error Invalid NAV_TEMP_REVERSE_DEPARTURE_ENABLED
#endif
/* 柔和加速，同时保留积分距离与峰值速度。 */
extern const int NAV_ROUTE_RAMP_MS;
/* 只对最终停车段制动，弯道连接共用连续加速曲线。 */
extern const int NAV_ROUTE_BRAKE_MS;
/* 传感器输出频率可选50或100Hz；上电配置，不写入传感器闪存。 */
#define NAV_IMU_OUTPUT_RATE_HZ 100
/* 平移周期25ms即40Hz，设50ms可恢复20Hz；原地旋转及其微分参考周期仍为50ms。 */
#ifndef NAV_HEADING_CONTROL_PERIOD_MS
#define NAV_HEADING_CONTROL_PERIOD_MS 25
#endif
#if NAV_HEADING_CONTROL_PERIOD_MS != 25 && NAV_HEADING_CONTROL_PERIOD_MS != 50
#error "NAV_HEADING_CONTROL_PERIOD_MS must be 25 or 50"
#endif
extern const float NAV_HEADING_KP;
extern const float NAV_HEADING_KD;
extern const float NAV_HEADING_D_FILTER_ALPHA;
extern const float NAV_HEADING_MAX_OUTPUT;
/* 旋转参数与平移航向PID完全独立。 */
/* 1使用原始旋转参数和离散PID；0使用保存的优化参数。平移始终使用独立控制器。 */
#if NAV_TURN_LEGACY_PROFILE != 0 && NAV_TURN_LEGACY_PROFILE != 1
#error Invalid NAV_TURN_LEGACY_PROFILE
#endif
extern const float NAV_TURN_TOLERANCE_DEG;
extern const float NAV_TURN_D_FILTER_ALPHA;
extern const float NAV_TURN_BRAKE_ZONE_DEG;
extern const float NAV_TURN_APPROACH_MIN_OUTPUT;
extern const float NAV_TURN_APPROACH_SLOW_RATE;
extern const float NAV_TURN_D_BRAKE_FRACTION;
#if NAV_TURN_LEGACY_PROFILE
/* 原始旋转后半段输出上限230，上电初始上限180；此处明确指定，不继承上一动作的值。 */
extern const int NAV_TURN_ACCELERATION;
extern const float NAV_TURN_KP;
extern const float NAV_TURN_KD;
extern const float NAV_TURN_MAX_OUTPUT;
extern const float NAV_HALF_TURN_KP;
extern const float NAV_HALF_TURN_KD;
extern const float NAV_HALF_TURN_MAX_OUTPUT;
extern const float NAV_TURN_FINAL_KP;
extern const float NAV_HALF_TURN_FINAL_KP;
extern const float NAV_TURN_FINAL_KI;
extern const float NAV_TURN_FINAL_KD;
extern const float NAV_TURN_FINAL_MAX_OUTPUT;
extern const float NAV_HALF_TURN_FINAL_MAX_OUTPUT;
#else
extern const int NAV_TURN_ACCELERATION;
extern const float NAV_TURN_KP;
extern const float NAV_TURN_KD;
/* 仅用于旋转接近目标时的制动，避免目标附近持续低速爬行。 */
extern const float NAV_TURN_FINAL_KD;
extern const float NAV_TURN_FINAL_KI;
extern const float NAV_TURN_FINAL_MAX_OUTPUT;
extern const float NAV_HALF_TURN_FINAL_MAX_OUTPUT;
#define NAV_TURN_FINAL_KP NAV_TURN_KP
#define NAV_HALF_TURN_FINAL_KP NAV_HALF_TURN_KP
extern const float NAV_TURN_MAX_OUTPUT;
extern const float NAV_HALF_TURN_KP;
extern const float NAV_HALF_TURN_KD;
extern const float NAV_HALF_TURN_MAX_OUTPUT;
#endif
/* 轴系数相对2.500基准换算：目标脉冲=基准脉冲/mm×距离×轴系数÷2.500；每轴只应用一次。 */
extern const float NAV_DISTANCE_SCALE_REFERENCE;
#if NAV_RATIO_TEST_MODE
#undef NAV_FORWARD_DISTANCE_SCALE
#undef NAV_LATERAL_DISTANCE_SCALE
/* 固定基准用于保持转速与距离单位换算；不是附加经验倍率，比例测试直接使用两轴脉冲/mm。 */
#define NAV_FORWARD_DISTANCE_SCALE NAV_DISTANCE_SCALE_REFERENCE
#define NAV_LATERAL_DISTANCE_SCALE NAV_DISTANCE_SCALE_REFERENCE
#define NAV_POSITION_FORWARD_PULSES_PER_MM CAR_Y_PULSES_PER_MM
#define NAV_POSITION_LATERAL_PULSES_PER_MM CAR_X_PULSES_PER_MM
#else
#ifndef NAV_FORWARD_DISTANCE_SCALE
extern const float NAV_FORWARD_DISTANCE_SCALE;
#endif
#ifndef NAV_LATERAL_DISTANCE_SCALE
extern const float NAV_LATERAL_DISTANCE_SCALE;
#endif
#define NAV_POSITION_FORWARD_PULSES_PER_MM \
    (CAR_Y_PULSES_PER_MM * NAV_FORWARD_DISTANCE_SCALE / NAV_DISTANCE_SCALE_REFERENCE)
#define NAV_POSITION_LATERAL_PULSES_PER_MM \
    (CAR_X_PULSES_PER_MM * NAV_LATERAL_DISTANCE_SCALE / NAV_DISTANCE_SCALE_REFERENCE)
#endif
extern const int NAV_QR_SPEED;
/* 沿路线设置扫码减速窗口；进入窗口前提前减速，扫码不停，窗口外正常巡航。 */
extern const float NAV_QR_SLOW_BEFORE_MM;
extern const float NAV_QR_SLOW_AFTER_MM;
/* 独立从扫码点出发时所用的特殊路线顶点。 */
#define NAV_QR_AT_START_VERTEX 255U
/* 连续3张新图完全无地面圆环才沿视野纵向后退；每轮25mm、共2轮。一般失败、抖动或串口错误不触发回退。 */
extern const float NAV_STATION_NO_RING_RETREAT_MM;
#if NAV_STATION_NO_RING_RETREAT_ENABLED != 0 && NAV_STATION_NO_RING_RETREAT_ENABLED != 1
#error Invalid NAV_STATION_NO_RING_RETREAT_ENABLED
#endif
extern const int NAV_COARSE_ALIGN_SPEED;
extern const int NAV_FINE_ALIGN_SPEED;
/* 100mm圆角半径为道路边界保留跟踪余量；仍需实车检查车身扫过的范围。 */
extern const float NAV_CURVE_RADIUS_MM;
/* 弧线法向偏移，单位mm：正向弯内、负向弯外；连接处平滑衰减到0，不改变直线及终点。 */
extern const float NAV_CURVE_TRACK_OFFSET_MM;
/* 只在圆角道路段限速，直线保留巡航速度。 */
extern const int NAV_CURVE_SPEED;
/* N5共用100RPM弯道限速，以柔和过渡代替停车。 */
#define NAV_CENTER_CURVE_SPEED NAV_CURVE_SPEED
extern const int NAV_CENTER_CURVE_BRAKE_MS;
extern const int NAV_CENTER_CURVE_RAMP_MS;
/* 只在N5实际直角转弯时缩短入弯前一段。 */
extern const float NAV_CENTER_TURN_APPROACH_SHORTEN_MM;
extern const int NAV_TRIM_SPEED;
/* 离站道路航向容差小于普通旋转容差；925mm路段中1°约对应16mm横向偏差。 */
extern const float NAV_ROAD_HEADING_TOLERANCE_DEG;
extern const float NAV_STATION_HEADING_TOLERANCE_DEG;
/* 三圆对齐的角度积分参数，单位为角度修正量/角度秒。 */
extern const float NAV_STATION_LINE_KI;
extern const float NAV_STATION_LINE_I_MAX_DEG;
extern const float NAV_STATION_LINE_I_ACTIVE_DEG;
/* 只修正原料区最后一段纵向到站距离；设0关闭，实测后调整，不改其他工位路线。 */
/* 原料区到站偏移总开关；道路内移、弯道缩短、停车偏移和轴比例不受影响。 */
#if NAV_RAW_ROUTE_COMP_ENABLED != 0 && NAV_RAW_ROUTE_COMP_ENABLED != 1
#error Invalid NAV_RAW_ROUTE_COMP_ENABLED
#endif
/* 原料区左右补偿独立开关，比例测试也有效；关闭仅取消两发车点及返回时的横向修正。 */
#if NAV_RAW_LATERAL_COMP_ENABLED != 0 && NAV_RAW_LATERAL_COMP_ENABLED != 1
#error Invalid NAV_RAW_LATERAL_COMP_ENABLED
#endif
extern const float NAV_RAW_APPROACH_EXTRA_MM;
/* 首次到原料区沿原料方向追加距离；优先作用于N5→N2，绕行时作用于最后一段纵向道路。 */
extern const float NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM;
/* 仅发车点2首次到原料区的左补偿，直接合入道路路径。 */
/* 仅发车点1首次到原料区的左补偿，方向按发车点2看向原料区定义；以实际参数值为准。 */
extern const float NAV_START1_FIRST_RAW_LATERAL_EXTRA_MM;
extern const float NAV_FIRST_RAW_LATERAL_EXTRA_MM;
/* 暂存返回原料区：正值缩短最后纵向段，负值延长；设0关闭，不改横向段及首次到站。 */
extern const float NAV_TEMP_TO_RAW_SHORTEN_MM;
/* 暂存→原料的右补偿，方向按发车点2看向原料区定义，合入道路X坐标。 */
extern const float NAV_TEMP_TO_RAW_LATERAL_EXTRA_MM;
/* 原料→粗加工：仅缩短最后纵向接近段30mm。 */
extern const float NAV_RAW_TO_ROUGH_SHORTEN_MM;
#endif
