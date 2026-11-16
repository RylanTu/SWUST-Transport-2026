#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H
#include <stdint.h>
/* 仅首批试抓入口。关闭时进入下方配置选择的完整流程。 */
#define NAV_RAW_PICK_TEST 0
/* 1：两批正常路线与伸出/回转准备照常，仅跳过两次原料抓取。
 * 第一批粗加工放取→暂存平放，第二批粗加工放取→暂存码垛→回库。
 * 仍扫码确定任务；测试默认各批车盘有料，不自动补料或等待人工补料。
 * 0：恢复原来的两批完整比赛流程。与网页放置标定模式独立。 */
#define NAV_PRELOADED_PLACE_TEST 0
/* 原料区原地调试：优先进入G协议，底盘不跑路线；由上位机逐次发机械臂动作。
 * 关闭后恢复原二号出发试抓入口；路线、倍率和转弯补偿不变。 */
#define STATIC_RAW_PICK_DEBUG_MODE 0
/* 动态扫码测试：按原路线到原料区停车，只扫码，不执行抓放。 */
#ifndef NAV_DYNAMIC_QR_TEST
#define NAV_DYNAMIC_QR_TEST 0
#endif
#define NAV_MOTION_QR_ENABLED 1 /* 完整纯运动路线同步扫码，不在原料区结束测试。 */
#define NAV_TASK_SCAN_ENABLED (!BASIC_MOTION_ONLY || NAV_DYNAMIC_QR_TEST || (BASIC_MOTION_ONLY && NAV_MOTION_QR_ENABLED))

/* 原始运动日志：保持完整纯运动路线；USART1仅供被动采集，1M波特率。
 * 关闭此标志恢复原串口波特率。不要与视觉/标定串口服务同时使用。 */
#ifndef MOTION_RAW_LOG_ENABLED
#define MOTION_RAW_LOG_ENABLED 1
#endif
/* 只读驱动诊断：随原始日志生效，不修改参数、不触发动作。 */
#define MOTOR_READONLY_DIAGNOSTICS 1
#define MOTION_RAW_LOG_BAUD 1000000U
/* 只在完整纯运动入口生效，标定/正式视觉等入口保留原串口协议。 */
#define MOTION_RAW_LOG_ACTIVE (MOTION_RAW_LOG_ENABLED && BASIC_MOTION_ONLY && !NAV_DYNAMIC_QR_TEST && !NAV_MOTION_QR_ENABLED && !DUAL_CAMERA_CALIBRATION_MODE && !PLACEMENT_CALIBRATION_MODE && !MOTION_CALIBRATION_MODE && !FLOW_RAW_CAPTURE_MODE && !DYNAMIC_GRASP_ENABLED && !NAV_MOTION_STATION_VISION)
/* 回转舵机实测PWM角；所有调用共享同一基准。 */
// 2026-11-10 实测：上电夹取，发车后张开；统一开合通道参数。
#define GRIP_CLOSE_COMMAND_ANGLE_DEG 15.3f
#define GRIP_BOOT_ANGLE_DEG GRIP_CLOSE_COMMAND_ANGLE_DEG
#define ARM_HOME_YAW_DEG 73.1f
#define ARM_TRAY_YAW_DEG 155.2f
#define ARM_FORWARD_YAW_DEG 283.5f
/* 正式流程和完整运动联调共用到站准备；独立标定入口不执行。 */
#ifndef NAV_ARM_PREPARATION_ENABLED
#define NAV_ARM_PREPARATION_ENABLED 1
#endif
#define NAV_ARM_PREPARATION_ACTIVE (NAV_ARM_PREPARATION_ENABLED && !NAV_DYNAMIC_QR_TEST && !MOTION_CALIBRATION_MODE && !NAV_DISTANCE_TEST_MODE && !NAV_POINT_CALIBRATION_MODE && !PLACEMENT_CALIBRATION_MODE && !DUAL_CAMERA_CALIBRATION_MODE && !IMU_CALIBRATION_MODE && !VISION_MECHANICAL_CALIBRATION_MODE && !RAW_GRAB_DEBUG_MODE && !WHEEL_CALIBRATION_MODE)
/* 中途保持当前回转角；仅最终回库恢复ARM_HOME_YAW_DEG。 */
#define ARM_TRAVEL_RATE_DEG_S 300.0f
/* 空载准备提前进行，以较低角速度减小惯性；抓放动作速度不变。 */
#define ARM_PREPARATION_RATE_DEG_S 180.0f
/* 出库后料盘准备角；上电0度配置保持独立。 */
#define NAV_TRAY_READY_ANGLE_DEG 60.0f
/* 提前窗口覆盖回转时间和道路制动；仅静止或最后直线允许回转，禁止与底盘转弯重叠。 */
#define NAV_ARM_ARRIVAL_LEAD_MS 2000U
/* 最大准备转角210.4度在400度/s、15%两端斜坡下约619ms，预留至700ms。 */
#define NAV_ARM_ARRIVAL_MOTION_BUDGET_MS 700U
#define TRAY_TRAVEL_ANGLE_DEG 0.0f /* 用户确认：空载准备及行驶保持0度；槽位映射不变。 */

/* 统一配置：功能开关、导航、抓放、映射和启动姿态。 */

/* 配置分区：功能标志位 */
#ifndef ROBOT_BUILD_CONFIG_H
#define ROBOT_BUILD_CONFIG_H
/* 0正式比赛；1停车网页放置标定。 */
#define PLACEMENT_CALIBRATION_MODE 0
/* 1启用统一视觉/舵机标定；直接用当前Keil工程编译烧录。0关闭。 */
#define DUAL_CAMERA_CALIBRATION_MODE STATIC_RAW_PICK_DEBUG_MODE
/* 临时三圆标定：上电固定车载料盘取料角155.2°；标定结束置0恢复回转调试。
 * 仅统一标定模式生效，不改变正式任务的角度、路线或补偿。 */
#define THREE_CIRCLE_FIXED_YAW 0
#define THREE_CIRCLE_FIXED_YAW_ACTIVE (DUAL_CAMERA_CALIBRATION_MODE && THREE_CIRCLE_FIXED_YAW)
#if DUAL_CAMERA_CALIBRATION_MODE
#undef PLACEMENT_CALIBRATION_MODE
#define PLACEMENT_CALIBRATION_MODE 1
#endif
/* 只允许屏幕或实体发车按钮启动。 */
/* 整路线脉冲比例测试；屏幕IMU标定仍可使用。 */
#define NAV_RATIO_TEST_MODE 0
#define NAV_DISTANCE_TEST_MODE 0
/* 日常用这个动作编号选择标定类型，不再同时配置MODE和ITEM。
 * 0返回现有运行流程；1前进；2后退；3左移；4右移；
 * 5前进右转；6前进左转；7后退右转；8后退左转；
 * 9完整八段；10仅左移+右移；11/12/13/14前/后/左/右多距离。
 * 15道路尺寸全套64项；16转弯24项；17直线40项；18短距/出入库诊断13项。
 * 19前进400/800mm各两次；20后退、左移、右移400/800mm各一次。
 * 开机不自动运动，每段仍需按发车。
 * 255仅供兼容旧测试配置使用，日常不要选。 */
#ifndef MOTION_CALIBRATION_ACTION
#define MOTION_CALIBRATION_ACTION 0
#endif
/* ACTION=16时选路线转弯项目：1到24只跑对应一项，0跑完整清单。 */
#ifndef MOTION_ROUTE_TURN_CASE
#define MOTION_ROUTE_TURN_CASE 24
#endif
#if MOTION_ROUTE_TURN_CASE < 0 || MOTION_ROUTE_TURN_CASE > 24
#error Invalid_MOTION_ROUTE_TURN_CASE_use_0_to_24
#endif
/* 以下MODE/ITEM是旧接口，正常由动作编号统一覆盖，不需要用户修改。
 * 独立底盘运动校准状态：0关闭；1直线四方向；2四种90度转弯；
 * 3直线+转弯完整八段；4多距离直线（400/800/1600mm）。
 * 每段需重新按屏幕发车，结束后保持位置等待尺量。
 * 开启时优先于原始光流四向试验、纯跑图及视觉标定；光流仅记录。
 * 生效值由上面的ACTION生成。旧接口仅供离线兼容，不作为日常选择入口。 */
#ifndef MOTION_CALIBRATION_MODE
#define MOTION_CALIBRATION_MODE 2
#endif
/* 子项目：0执行当前主模式的全部项目；非0只执行下面明确列出的项目。
 * MODE=1：1前进，2后退，3左移，4右移，5仅左移+右移（距离由DISTANCE_MM设置）。
 * MODE=2：1前进右转，2前进左转，3后退右转，4后退左转（均90度）。
 * MODE=3：1前进，2后退，3左移，4右移，5前进右转，6前进左转，
 *         7后退右转，8后退左转。选单项不会顺带执行另一种运动。
 * MODE=4：1/2/3/4分别为400mm前/后/左/右；
 *         5/6/7/8分别为800mm前/后/左/右；
 *         9/10/11/12分别为1600mm前/后/左/右；
 *         13只前进三种距离，14只后退三种距离，15只左移三种距离，16只右移三种距离。
 * 左右转始终指车头转向；后退右转时轨迹向左后方，不要据轨迹改成前进组。
 * 示例：MODE=2、ITEM=3仅测后退右转；MODE=4、ITEM=7仅测800mm左移。 */
#define MOTION_CALIBRATION_ITEM 1
/* 只运行选定方向一次，结束后等待测量；下一方向由用户指定后再切换。 */
#define MOTION_CALIBRATION_REPEATS 1
#define MOTION_CALIBRATION_DISTANCE_MM 1600.0f
/* 普通直线使用已统一缓启停的定距入口；改55可检查低速到站条件。 */
#define MOTION_CALIBRATION_SPEED NAV_ROUTE_SPEED
/* 圆角前后直线的名义长度，沿用R150几何，不加经验距离补偿。 */
/* 长距离前进右转复测：入弯/出弯直线各1400mm，其他转弯参数不变。 */
#define MOTION_CALIBRATION_CURVE_STRAIGHT_MM 1400.0f
#include "motion_calibration_selection.h"
#if MOTION_CALIBRATION_MODE < 0 || MOTION_CALIBRATION_MODE > 5
#error Invalid_MOTION_CALIBRATION_MODE
#endif
#if MOTION_CALIBRATION_ITEM < 0 || MOTION_CALIBRATION_ITEM > 16
#error Invalid_MOTION_CALIBRATION_ITEM
#endif
#if MOTION_CALIBRATION_MODE == 1 && MOTION_CALIBRATION_ITEM > 5
#error Motion_calibration_mode_1_requires_item_0_to_5
#endif
#if MOTION_CALIBRATION_MODE == 2 && MOTION_CALIBRATION_ITEM > 4
#error Motion_calibration_mode_1_or_2_requires_item_0_to_4
#endif
#if MOTION_CALIBRATION_MODE == 3 && MOTION_CALIBRATION_ITEM > 8
#error Motion_calibration_mode_3_requires_item_0_to_8
#endif
#if MOTION_CALIBRATION_MODE == 5 && MOTION_CALIBRATION_ITEM > 3
#error Motion_calibration_mode_5_requires_item_0_to_2
#endif
#if MOTION_CALIBRATION_REPEATS < 1 || MOTION_CALIBRATION_REPEATS > 10
#error Invalid_MOTION_CALIBRATION_REPEATS
#endif
/* 0正常比赛；1纯跑图（仅起点2无障碍），跳过扫码任务解析和抓放。 */
#ifndef BASIC_MOTION_ONLY
#define BASIC_MOTION_ONLY 0
#define NAV_ROUTE_STEP_TEST 0
/* Continuous-run comparison: preserve the step-mode stop points automatically. */
#define NAV_ROUTE_AUTO_SETTLE_MS 0U
#endif
#if BASIC_MOTION_ONLY != 0 && BASIC_MOTION_ONLY != 1
#error Invalid_BASIC_MOTION_ONLY
#endif
/* 调试中心横穿分段；正常比赛和纯跑图默认均连续通过N5。 */
#define NAV_CENTER_CROSS_SPLIT_TEST 0
#define NAV_CENTER_CROSS_PAUSE_MS 0
/* 临时低速调试：直线、圆角、起步及原地转向统一降速；置0恢复比赛参数。 */
#define NAV_SLOW_TUNING_MODE 0
/* 光流速度对照：仅平移/圆角速度减半，保持PID、转向和斜坡时间。 */
#define FLOW_SPEED_COMPARE_MODE 0
#if FLOW_SPEED_COMPARE_MODE && (NAV_SLOW_TUNING_MODE || !BASIC_MOTION_ONLY)
#error Flow_speed_comparison_requires_basic_route_and_normal_tuning
#endif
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
/* 光流：0关闭；1只记录，不改变导航；2用光流修正四轮位置目标。 */
#define NAV_OPTICAL_FLOW_MODE 0
#ifndef FLOW_RAW_CAPTURE_MODE
#define FLOW_RAW_CAPTURE_MODE 0
#endif
/* 主控到Jetson的原始转发波特率；与record_flow_raw.py一致。 */
#define FLOW_RAW_OUTPUT_BAUD 1000000U
/* 原始采集四向直线试验：一次发车，前/后/左/右各1600mm。 */
#define FLOW_RAW_STRAIGHT_TEST 0
#define FLOW_RAW_LEG_PAUSE_MS 2000U
#if FLOW_RAW_STRAIGHT_TEST && !FLOW_RAW_CAPTURE_MODE
#error Raw_straight_test_requires_raw_capture
#endif
#define FLOW_UART_BAUD 115200
#define FLOW_HEIGHT_MM 35.0f
/* 按实车测试要求：质量1..255接收，仅质量0拒绝。 */
#define FLOW_MIN_QUALITY 1
#if FLOW_MIN_QUALITY < 1 || FLOW_MIN_QUALITY > 255
#error Invalid_FLOW_MIN_QUALITY
#endif
/* 传感器XY转车身右/前；装好后必须通过已知距离试验标定。 */
#define FLOW_AXIS_XX 1.0f
#define FLOW_AXIS_XY 0.0f
#define FLOW_AXIS_YX 0.0f
#define FLOW_AXIS_YY (-1.0f) /* 四方向实测：前进rawY负，右移rawX正。 */
#define FLOW_YAW_SIGN 1.0f
/* 镜头相对底盘旋转中心：右为X正、前为Y正，单位mm。 */
#define FLOW_OFFSET_X_MM 0.0f
#define FLOW_OFFSET_Y_MM 85.0f /* Forward platform hole center, assembly measurement. */
#define FLOW_MAX_AGE_MS 100U
#define FLOW_POSITION_KP 2.0f
#define FLOW_CORRECTION_SPEED_MM_S 60.0f
#define FLOW_CORRECTION_ACCEL_MM_S2 200.0f
#define FLOW_POSITION_DEADBAND_MM 2.0f
#define FLOW_POSITION_TOLERANCE_MM 5.0f
#define FLOW_SETTLE_SPEED_MM_S 10.0f
/* 慢串口打印会增加段间时间，默认只在内存记录；需要日志再设1。 */
#define FLOW_SERIAL_LOG_ENABLED (BASIC_MOTION_ONLY || FLOW_TEST_MODE)
#if NAV_OPTICAL_FLOW_MODE < 0 || NAV_OPTICAL_FLOW_MODE > 2
#error Invalid_NAV_OPTICAL_FLOW_MODE
#endif
/* 1记录最终位置等待超时并继续任务。 */
/* 收尾未通过时记录诊断并继续路线，不以误差大小决定是否中断。 */
#define NAV_POSITION_TIMEOUT_CONTINUE_ENABLED 1
/* 共同编码器进度：1启用；不改变控制中断周期、路线及补偿。 */
#ifndef NAV_ENCODER_COMMON_PROGRESS
#define NAV_ENCODER_COMMON_PROGRESS 0
#endif
/* 初始试验范围，不是实车标定的最优值。2个反馈新鲜窗口确认持续落后；
 * 最多降至半速，下降用1秒、恢复用2秒，保持持续运动，不因反馈异常停车。 */
#define NAV_COMMON_MIN_RATE 0.5
#define NAV_COMMON_DECEL_PER_S 0.5
#define NAV_COMMON_RECOVERY_PER_S 0.25
#define NAV_POSITION_SETTLE_MS 150U
/* 用户要求超时不追加等待，保留零值供诊断和测试引用。 */
#define NAV_POSITION_SETTLE_GRACE_MS 0U
/* 停车验收：100mm轮约0.98mm/s，避免把1RPM慢爬误判为停稳。 */
#define NAV_POSITION_SETTLE_PULSES_PER_S 10.0f
/* 收尾阶段独立于轨迹末周期：共同进度协调四轮，不改变最终位置目标。
 * 30RPM约157mm/s；120RPM/s约628mm/s²，均为轮缘理想滚动值。 */
/* 1固定终点稳定限速收尾；0保留此前逐反馈调整限速，供对照。 */
#define NAV_POSITION_STABLE_SETTLE 0
#define NAV_POSITION_FINISH_MAX_RPM 30.0f
#define NAV_POSITION_FINISH_ACCEL_RPM_S 120.0f
/* 制动斜率覆盖最大限速/响应时间，避免误差已缩小时限速还降不下来。 */
#define NAV_POSITION_FINISH_DECEL_RPM_S 240.0f
#define NAV_POSITION_FINISH_RESPONSE_MS 150.0f
#define NAV_POSITION_FINISH_FEEDBACK_MAX_AGE_MS 100U
/* 1启用各轮独立追赶加速。 */
#define NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED 0
/* 诊断专用：1时每个运动控制周期只写内存，段结束后由前台导出。文本导出会延长段间停顿，
 * 比赛保持0；不得把诊断耗时放进控制中断。与光流纠偏开关独立。 */
#ifndef NAV_WHEEL_TRACE_ENABLED
#define NAV_WHEEL_TRACE_ENABLED 0
#endif
/* 1暂存离站反向行驶，不先转180°。 */
#define NAV_TEMP_REVERSE_DEPARTURE_ENABLED 1
/* 省赛起点2无障碍混合路线：原料到粗加工直穿中心，其余路段走外圈。 */
#define NAV_OUTER_RIGHT_ARM_ROUTE_ENABLED 1
/* 外圈圆角按路径切线同步改变车身航向，禁止用固定航向横移过弯。 */
#define NAV_OUTER_PATH_HEADING_ENABLED 1
/* 工位间带朝向时间规划：以已验证路线为基线，仅替换预计更快的可执行方案。
 * 无障碍也参与比较；0恢复基线路线。预计耗时参数仍需实车验证。 */
#define NAV_HEADING_PLANNER_ENABLED 1
#define NAV_CURVE_HEADING_BLEND_MM 0.0f
/* 车头与路径同步，不提前转向。 */
#define NAV_CURVE_TURN_LEAD_MM 0.0f
/* 对照测试：关闭前进/后退左右转的入弯、出弯距离补偿及路线附加量。
 * 保留圆角几何和两轴实测倍率；设1恢复已标定的转弯距离补偿。 */
#define NAV_CURVE_DISTANCE_COMP_ENABLED 0
/* 完整路线使用24项动作实测修正；独立标定保持无修正，避免重复标定补偿值。
 * 与旧经验补偿互斥；出库连接保持原样。 */
#define NAV_MEASURED_ACTION_COMP_ENABLED 1
/* 粗加工及暂存共用当前三圆定位；纯运动入口仅执行定位。 */
#ifndef NAV_MOTION_STATION_VISION
#define NAV_MOTION_STATION_VISION 1
#endif
#define NAV_MOTION_STATION_TOTAL_MM 240.0f
#define NAV_MOTION_STATION_TOLERANCE_PX 1.0f
/* 实测矩阵已输出毫米；三圆对位只平移，航向保持IMU目标。 */
#define NAV_MOTION_STATION_TOLERANCE_MM 2.0f
#define NAV_MOTION_STATION_TOLERANCE_DEG 0.5f
#define NAV_CURVE_YAW_FF_RPM_PER_DEG_S 0.6766067f
/* 独立三圆相机只随回转轴运动：先取首块料，在识别角持料定位，随后直接放置。
 * 启用前必须在持料准备姿态重新完成三圆与槽位标定；不影响纯运动测试。 */
#define STATION_HELD_ALIGNMENT_ENABLED NAV_MOTION_STATION_VISION
/* 动态抓取独立开关。开启后两端串口均须115200；原始光流测试仍优先。
 * 相机运动学、曝光延迟、夹爪闭合时间和安全工作域必须先实测标定。 */
#ifndef DYNAMIC_GRASP_ENABLED
#define DYNAMIC_GRASP_ENABLED (!BASIC_MOTION_ONLY)
#endif
#if NAV_RAW_PICK_TEST
#undef DYNAMIC_GRASP_ENABLED
#define DYNAMIC_GRASP_ENABLED 1
#endif
#define DYNAMIC_GRASP_BAUD 115200U
/* 原料抓取策略：1=三停位遍历、停稳夹取(V5)，0=旧连续跟随(V4)。
 * 不改变DYNAMIC_GRASP_ENABLED及当前纯运动入口。 */
#define RAW_INDEXED_STOP_PICK 1
#define DYNAMIC_GRASP_TIMEOUT_MS 40000U
#define DYNAMIC_GRASP_FEEDBACK_MS 120U
/* 图像年龄在Jetson发送结果时计算；回包往返包含计算时间，二者重叠。
 * 各自最多500ms，不能把两者相加后重复扣除计算预算。
 * 双向断流统一600ms（对应视觉COMMAND_GAP_SECONDS），按各自收到有效报文计时；
 * 同步计算结束不续期。编码器反馈仍独立限制120ms，单块总超时不变。 */
#define DYNAMIC_GRASP_IMAGE_AGE_MS 500U
#define DYNAMIC_GRASP_REPLY_RTT_MS 500U
#define DYNAMIC_GRASP_COMMAND_MS 600U
#define DYNAMIC_GRASP_ENCODER_PULSES_PER_REV 3200.0f
/* 1使用原始旋转PID；平移控制器独立。 */
#define NAV_TURN_LEGACY_PROFILE 1
/* 末段积分仅在小偏角区参与；限幅单位与转向输出一致。 */
#define NAV_TURN_I_ACTIVE_DEG 3.0f
#define NAV_TURN_I_MAX_OUTPUT 2.0f
/* 原地转向内部控制目标；最终稳定验收仍使用各工况的0.3度容差。
 * 这是纠偏死区，不是传感器绝对精度承诺，也不改变道路平移/圆角控制。 */
#define NAV_TURN_CONTROL_DEADBAND_DEG 0.1f
/* 1完全无圆环时允许后退重识别。 */
#define NAV_STATION_NO_RING_RETREAT_ENABLED 1
/* 1圆角道路；0分段直线。 */
#define NAV_CURVE_ENABLED 1
/* 原料区到站偏移总开关。 */
#define NAV_RAW_ROUTE_COMP_ENABLED 1
/* 原料区左右偏移独立开关。 */
#define NAV_RAW_LATERAL_COMP_ENABLED 1
/* 保留main抓取顺序：使用单颜色位图请求，严格按任务码抓取。 */
#define RAW_COLOR_FIRST_ENABLED 1
/* 1发车前使用紧凑上电姿态。 */
#define START_PROJECTION_POSE_ENABLED 1
/* 1启用当前已确认的车上姿态。 */
#define PLACEMENT_TRAY_CONFIRMED 1
#endif

/* 配置分区：比例测试规则 */
#ifndef NAVIGATION_RATIO_TEST_H
#define NAVIGATION_RATIO_TEST_H
/* 整路线比例测试：1直接使用两轴脉冲/mm并取消原料区前后补偿；左右、道路、停车和弯道补偿仍有效。 */
#ifndef NAV_RATIO_TEST_MODE
#define NAV_RATIO_TEST_MODE 0
#endif
#if NAV_RATIO_TEST_MODE != 0 && NAV_RATIO_TEST_MODE != 1
#error Invalid NAV_RATIO_TEST_MODE
#endif
/* 两轴距离标定在car_xy_scale.h：X左右、Y前后，比例模式不叠加经验轴倍率。 */
/* 比例测试只移除原料区前后到站补偿。 */
#define NAV_RAW_LONGITUDINAL_COMPENSATION(mm) (NAV_RATIO_TEST_MODE ? 0 : (mm))
#endif

/* 配置分区：导航配置与换算 */
#ifndef NAVIGATION_CONFIG_H
#define NAVIGATION_CONFIG_H
#include "../drivers/motor/car_xy_scale.h"
/* Planning budget from nav_turn_checked: 2000 ms phase + 50 ms check.
 * Not a measured duration: early completion and retries require later calibration. */
#define NAV_PLAN_STATIONARY_TURN_BUDGET_MS 2050.0f
#define NAV_PLAN_MIN_SAVING_MS 100.0f

/* 0 disables isolated distance tests (BASIC_MOTION_ONLY selects route debugging);
 * 1 flow calibration (record only); 2 flow correction comparison.
 * Each 500mm segment requires a fresh screen start; no camera or arm task. */
#ifndef FLOW_TEST_MODE
#define FLOW_TEST_MODE 0
#endif
/* 使用正式路径速度规划；前后标定时每段单独发车以便尺量。 */
#ifndef FLOW_AXIS_AUTO_TEST
#define FLOW_AXIS_AUTO_TEST 0
#endif
/* 1前后，2左右；均逐段发车，各1600mm。 */
#define FLOW_CALIBRATION_AXIS 2
/* 独立90度转弯：入弯/出弯直线各1400mm，渐变曲率最小半径150mm。 */
#define NAV_CURVE_DEBUG_STRAIGHT_MM 1400.0f
/* +1 right, -1 left; calibration is performed independently. */
#define NAV_CURVE_DEBUG_TURN_SIGN (-1)
/* Negative translation with the same virtual heading path. */
#define NAV_CURVE_DEBUG_DRIVE_DIRECTION (-1)
/* 提前转向/缩短直线均取消；独立测试使用渐变曲率。 */
#define NAV_CURVE_DEBUG_TURN_ADVANCE_MM 0.0f
#define NAV_CURVE_DEBUG_TOTAL_MM (2.0f*NAV_CURVE_DEBUG_STRAIGHT_MM-NAV_CURVE_DEBUG_TURN_ADVANCE_MM+1.5f*NAV_CURVE_RADIUS_MM*ROUTE_PATH_HALF_PI)
#define NAV_CURVE_VELOCITY_TEST 0
#ifndef NAV_CURVE_DEBUG_MODE
#define NAV_CURVE_DEBUG_MODE 0
#endif
#ifndef FLOW_FORWARD_BACK_CALIBRATION
#define FLOW_FORWARD_BACK_CALIBRATION 0
#endif
#if FLOW_RAW_STRAIGHT_TEST
#undef BASIC_MOTION_ONLY
#define BASIC_MOTION_ONLY 0
#undef FLOW_TEST_MODE
#define FLOW_TEST_MODE 1
#undef FLOW_AXIS_AUTO_TEST
#define FLOW_AXIS_AUTO_TEST 1
#undef FLOW_FORWARD_BACK_CALIBRATION
#define FLOW_FORWARD_BACK_CALIBRATION 0
#undef FLOW_CALIBRATION_AXIS
#define FLOW_CALIBRATION_AXIS 1
#endif
/* 新校准入口只需一个模式开关，显式覆盖其他自动运行入口。
 * 原配置值不删除；关掉本模式后恢复原选择，避免多个测试抢占发车。 */
#if MOTION_CALIBRATION_MODE
/* 保留已确认的前后/横移实测比例，仅关闭圆角经验距离补偿。
 * 平滑几何、航向闭环和停车收尾仍与正式运行一致。 */
#undef NAV_CURVE_DISTANCE_COMP_ENABLED
#define NAV_CURVE_DISTANCE_COMP_ENABLED 0
#undef BASIC_MOTION_ONLY
#define BASIC_MOTION_ONLY 0
#undef PLACEMENT_CALIBRATION_MODE
#define PLACEMENT_CALIBRATION_MODE 0
#undef DUAL_CAMERA_CALIBRATION_MODE
#define DUAL_CAMERA_CALIBRATION_MODE 0
#undef FLOW_RAW_STRAIGHT_TEST
#define FLOW_RAW_STRAIGHT_TEST 0
#undef FLOW_RAW_CAPTURE_MODE
#define FLOW_RAW_CAPTURE_MODE 1
#undef FLOW_AXIS_AUTO_TEST
#define FLOW_AXIS_AUTO_TEST 0
#undef FLOW_FORWARD_BACK_CALIBRATION
#define FLOW_FORWARD_BACK_CALIBRATION 0
#undef FLOW_TEST_MODE
#define FLOW_TEST_MODE 0
#undef NAV_CURVE_DEBUG_MODE
#define NAV_CURVE_DEBUG_MODE 0
#undef NAV_DISTANCE_TEST_MODE
#define NAV_DISTANCE_TEST_MODE 0
#undef NAV_OPTICAL_FLOW_MODE
#define NAV_OPTICAL_FLOW_MODE 1
#undef NAV_MOTION_STATION_VISION
#define NAV_MOTION_STATION_VISION 0
#undef NAV_WHEEL_TRACE_ENABLED
#define NAV_WHEEL_TRACE_ENABLED 1
#undef FLOW_SERIAL_LOG_ENABLED
#define FLOW_SERIAL_LOG_ENABLED 1
#endif
#if FLOW_AXIS_AUTO_TEST && FLOW_TEST_MODE != 1 && FLOW_TEST_MODE != 2
#error Axis_auto_test_requires_flow_test_mode
#endif
#if FLOW_TEST_MODE < 0 || FLOW_TEST_MODE > 2
#error Invalid_FLOW_TEST_MODE
#endif
#if FLOW_TEST_MODE && BASIC_MOTION_ONLY
#error Select_route_debug_OR_isolated_flow_test
#endif
#if FLOW_TEST_MODE
#undef NAV_DISTANCE_TEST_MODE
#define NAV_DISTANCE_TEST_MODE 1
#undef NAV_OPTICAL_FLOW_MODE
#define NAV_OPTICAL_FLOW_MODE FLOW_TEST_MODE
#endif

/* 单段距离测试：0比赛、1手动测试；每段等待屏幕发车握手。方向0全部、1前、2后、3左、4右。 */
#if NAV_RATIO_TEST_MODE && !FLOW_TEST_MODE
#undef NAV_DISTANCE_TEST_MODE
#define NAV_DISTANCE_TEST_MODE 0
#endif
#ifndef NAV_DISTANCE_TEST_MODE
#define NAV_DISTANCE_TEST_MODE 0
#endif
#define NAV_DISTANCE_TEST_DIRECTION 0
#if FLOW_RAW_STRAIGHT_TEST
#undef NAV_DISTANCE_TEST_DIRECTION
#define NAV_DISTANCE_TEST_DIRECTION 0
#endif
extern const float NAV_DISTANCE_TEST_DISTANCE_MM;
#define NAV_DISTANCE_TEST_SPEED NAV_ROUTE_SPEED
#if NAV_DISTANCE_TEST_MODE != 0 && NAV_DISTANCE_TEST_MODE != 1
#error Invalid NAV_DISTANCE_TEST_MODE
#endif
#if NAV_DISTANCE_TEST_DIRECTION < 0 || NAV_DISTANCE_TEST_DIRECTION > 4
#error Invalid NAV_DISTANCE_TEST_DIRECTION
#endif
/* 地图使用世界坐标，单位mm。节点微小偏移在离站前撤销，图连接和障碍编号不变。 */
/* 300x300mm固定车身。按用户要求取消工位转向让位往返，直接在节点转向。
 * 原先依靠让位得到的旋转边界结论不再适用，实际旋转净空需复核。
 * 暂存侧整列累计左移60mm（较上一版减少20mm），进出路径共用新坐标，不追加到站偏移或离站退回。 */
#define NAV_TEMP_ROAD_INSET_MM 15
/* 原料转盘最靠场内的盘沿，距场地边界的垂直距离，单位mm。
 * 实测75～85mm时只改此参数；不是盘高，也不是物块轨道半径。
 * 以旧实车摆放90mm、Keil道路行y=250为基准，盘沿改变多少，整行同步移动多少。
 * 默认80对应y=240，保持原相对抓取距离。视觉配置读取同组实测基准。 */
#define RAW_DISK_FIELD_INTRUSION_MM 90
#define RAW_REFERENCE_DISK_INTRUSION_MM 90
#define RAW_REFERENCE_NAV_Y_MM 250
/* 实测净距40mm，后来道路朝盘北移10mm，旧运行配置据此取30mm。
 * 用户确认视觉继续使用30mm间距；导航使用Keil旧值作相对平移基准。 */
#define RAW_REFERENCE_BODY_EDGE_CLEARANCE_MM 30
#define RAW_BODY_HALF_LENGTH_MM 150
#define RAW_BODY_EDGE_CLEARANCE_MM 30
#define RAW_DISK_RADIUS_MM 150
#define RAW_ARM_PIVOT_FORWARD_MM 97.3772487973f
#define NAV_RAW_ROAD_INSET_MM (RAW_REFERENCE_NAV_Y_MM + RAW_DISK_FIELD_INTRUSION_MM - RAW_REFERENCE_DISK_INTRUSION_MM + RAW_BODY_EDGE_CLEARANCE_MM - RAW_REFERENCE_BODY_EDGE_CLEARANCE_MM - 275)
#define NAV_GRID_X0 (275 + NAV_TEMP_ROAD_INSET_MM)
/* 保留原道路N2/N5/N8；决赛原料作业点单独连接。 */
#define NAV_GRID_X1 (1200 - 5)
/* 决赛原料中心距B侧外边缘1300mm；名义任务点不含实测补偿。 */
#define NAV_RAW_TASK_X (2400 - 1300)
/* 首次进站补偿：单位mm，地图X有符号位移；仅首次有效。
 * 一号未实测先为0；二号沿到达方向多走10mm，即X减10。
 * 不修改名义任务坐标，第二批不重复追加。 */
#define NAV_START1_RAW_ARRIVAL_EXTRA_X_MM 0.0f
#define NAV_START2_RAW_ARRIVAL_EXTRA_X_MM (10.0f)
/* 第二次回原料区的盘沿远近标定：按发车点独立，单位mm。
 * 正值向场内移、离转盘更远；负值靠近转盘。0保持现有运动。
 * 仅增减本次进站纵向运动，不改名义导航坐标、不在离站撤销。
 * 与首次进站X方向补偿独立；只用于暂存区返回原料区。 */
#define NAV_START1_RAW_RETURN_EXTRA_Y_MM 0.0f
#define NAV_START2_RAW_RETURN_EXTRA_Y_MM 0.0f
/* 离站回道路N2：默认+95mm；不撤销首次独立补偿。 */
#define NAV_RAW_DEPARTURE_X_MM (NAV_GRID_X1 - NAV_RAW_TASK_X)
#define NAV_RAW_TASK_LINK_SPEED (NAV_SLOW_TUNING_MODE ? 50 : (FLOW_SPEED_COMPARE_MODE ? 40 : 80))
/* 二维码板距A侧外边缘1100mm。 */
#define NAV_QR_TASK_Y (2400 - 1100)
#define NAV_GRID_X2 2125
#define NAV_GRID_Y0 (275 + NAV_RAW_ROAD_INSET_MM)
#define NAV_GRID_Y1 1200
/* 粗加工道路行向场内移动75mm，作业中心为y=2050。 */
#define NAV_ROUGH_ROAD_INSET_MM 75
#define NAV_GRID_Y2 (2125 - NAV_ROUGH_ROAD_INSET_MM)
/* 保留原料→粗加工提前停车的50mm，给到站转向让出空间。
 * 道路节点保持原值；三圆在转向后修正到同一标定基准。 */
#define NAV_PRETURN_SHORT_STOP_TEST 1
#if NAV_PRETURN_SHORT_STOP_TEST && (BASIC_MOTION_ONLY || STATION_HELD_ALIGNMENT_ENABLED) && !MOTION_CALIBRATION_MODE
#define NAV_PRETURN_SHORT_STOP_MM 50
#else
#define NAV_PRETURN_SHORT_STOP_MM 0
#endif
#define NAV_POINT_INITIALIZER { \
 {NAV_GRID_X0,NAV_GRID_Y0},{NAV_GRID_X1,NAV_GRID_Y0},{NAV_GRID_X2,NAV_GRID_Y0}, \
 {NAV_GRID_X0,NAV_GRID_Y1},{NAV_GRID_X1,NAV_GRID_Y1},{NAV_GRID_X2,NAV_QR_TASK_Y}, \
 {NAV_GRID_X0,NAV_GRID_Y2},{NAV_GRID_X1,NAV_GRID_Y2},{NAV_GRID_X2,NAV_GRID_Y2} }
#define NAV_TRIM_INITIALIZER {{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}}
/* 所有工位取消转向让位/回退，保留统一入口供配置检查。 */
#define NAV_TURN_CLEARANCE_INITIALIZER {{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}}
/* 机械臂位于车身右侧：扫码向东、原料向北、粗加工向南、暂存向西。 */
#define NAV_STATION_YAW_INITIALIZER {0,0,90,-90,-180}
#define NAV_DOCK_INITIALIZER {0,0,0,0,0}
#define NAV_START_INITIALIZER {{2250,150},{2250,2250}}
/* 保留已经实测的原出库连接点；工位网格调整不能悄悄改变出库轨迹。 */
#define NAV_START_ENTRY_INITIALIZER {{2125,355},{2125,2075}}
/* 回库到起点侧道路节点结束，不额外延长。 */
extern const float NAV_PARK_STRAIGHT_DISTANCE_MM;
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
/* N2->N5->N8纯横移单独限速，给航向闭环留出纠偏余量。 */
extern const int NAV_CENTER_CROSS_SPEED;
extern const int NAV_START_SPEED;
extern const int NAV_DOCK_SPEED;
/* 1暂存离站保持−180°反向行驶；0先转回0°。 */
#if NAV_TEMP_REVERSE_DEPARTURE_ENABLED != 0 && NAV_TEMP_REVERSE_DEPARTURE_ENABLED != 1
#error Invalid NAV_TEMP_REVERSE_DEPARTURE_ENABLED
#endif
#if NAV_OUTER_RIGHT_ARM_ROUTE_ENABLED != 0 && NAV_OUTER_RIGHT_ARM_ROUTE_ENABLED != 1
#error Invalid NAV_OUTER_RIGHT_ARM_ROUTE_ENABLED
#endif
#if NAV_OUTER_PATH_HEADING_ENABLED != 0 && NAV_OUTER_PATH_HEADING_ENABLED != 1
#error Invalid NAV_OUTER_PATH_HEADING_ENABLED
#endif
#if NAV_SLOW_TUNING_MODE != 0 && NAV_SLOW_TUNING_MODE != 1
#error Invalid NAV_SLOW_TUNING_MODE
#endif
/* 柔和加速，同时保留积分距离与峰值速度。 */
extern const int NAV_ROUTE_RAMP_MS;
/* 只对最终停车段制动，弯道连接共用连续加速曲线。 */
extern const int NAV_ROUTE_BRAKE_MS;
/* 传感器输出频率可选50或100Hz；上电配置，不写入传感器闪存。 */
#define NAV_IMU_OUTPUT_RATE_HZ 100
/* 直线、平移和圆角默认20ms（50Hz），可选25/50ms用于对照。
 * 原地旋转及微分参考周期仍为50ms；运动积分、微分滤波按实际周期换算。 */
#ifndef NAV_HEADING_CONTROL_PERIOD_MS
#define NAV_HEADING_CONTROL_PERIOD_MS 20
#endif
#if NAV_HEADING_CONTROL_PERIOD_MS != 20 && NAV_HEADING_CONTROL_PERIOD_MS != 25 && NAV_HEADING_CONTROL_PERIOD_MS != 50
#error "NAV_HEADING_CONTROL_PERIOD_MS must be 20, 25 or 50"
#endif
extern const float NAV_HEADING_KP;
/* 仅普通纯横移使用；前后、斜移及圆角仍使用原航向增益。 */
extern const float NAV_LATERAL_HEADING_KP;
/* 固定航向平移的小积分仅用于消除持续偏航；随切线圆角不使用。 */
extern const float NAV_HEADING_KI;
extern const float NAV_HEADING_I_MAX_OUTPUT;
extern const float NAV_HEADING_I_ACTIVE_DEG;
extern const float NAV_HEADING_KD;
extern const float NAV_HEADING_D_FILTER_ALPHA;
extern const float NAV_HEADING_MAX_OUTPUT;
/* 中心横穿共用普通直线参数，避免两套参数漂移。 */
#define NAV_CENTER_HEADING_KP NAV_HEADING_KP
#define NAV_CENTER_HEADING_KI NAV_HEADING_KI
#define NAV_CENTER_HEADING_I_MAX_OUTPUT NAV_HEADING_I_MAX_OUTPUT
#define NAV_CENTER_HEADING_MAX_OUTPUT NAV_HEADING_MAX_OUTPUT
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
extern const int NAV_VISION_ALIGN_SPEED;
extern const int NAV_VISION_ALIGN_RAMP_MS;
extern const int NAV_VISION_ALIGN_BRAKE_MS;
extern const uint32_t NAV_VISION_SETTLE_MS;
/* 外圈随切线转向使用较大圆角，降低麦轮横向加速度及航向变化率。 */
extern const float NAV_CURVE_RADIUS_MM;
/* 粗加工区到暂存区倒车时提前进入N7圆角，其余路线仍使用默认半径。 */
extern const float NAV_ROUGH_TO_TEMP_CURVE_RADIUS_MM;
/* 弧线法向偏移，单位mm：正向弯内、负向弯外；连接处平滑衰减到0，不改变直线及终点。 */
extern const float NAV_CURVE_TRACK_OFFSET_MM;
/* 只在圆角道路段限速，直线保留巡航速度。 */
extern const int NAV_CURVE_SPEED;
/* N5共用弯道限速，以柔和过渡代替停车。 */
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
/* 原料→粗加工：作用于最后纵向接近段；正值缩短，负值延长，设为0关闭补偿。 */
extern const float NAV_RAW_TO_ROUGH_SHORTEN_MM;
#endif

/* 配置分区：抓放姿态与运动边界 */
#ifndef PLACEMENT_CONFIG_H
#define PLACEMENT_CONFIG_H

/* 放置姿态依次为滑台绝对位置mm、升降软件位置mm、机械臂实际角度；确认位表示可用于正式流程。 */
typedef struct {
    float push_mm;
    int lift_mm;
    float yaw_command_deg;
    unsigned char confirmed;
} PlacementPose;

/* 滑台位置使用正数；10mm收回路点与车上抓放的1mm位置分开。 */
extern const float ARM_RETRACT_PUSH_MM;
/* 加工及暂存三圆检测前将空夹爪滑台收回。 */
extern const float STATION_DETECT_PUSH_MM;
/* 速度单位RPM；升降优先抬起，动作等待时间根据速度重新估算。 */
/* 当前机构的软件指令上限；不是驱动协议上限或实测带载速度。 */
#define ARM_AXIS_SPEED_LIMIT_RPM 3200U
/* 升降独立限速，不随升降提速放宽前推上限。 */
#define ARM_LIFT_SPEED_LIMIT_RPM 4000U
/* 松爪后的空载上抬独立提速，放置下降仍使用ARM_LIFT_SPEED_RPM。 */
#define ARM_EMPTY_LIFT_SPEED_RPM 4000U
/* 前推传动每毫米脉冲较少：降低径向加速度，减少伸缩冲击。 */
#define ARM_TRANSFER_AXIS_ACCEL 200U
/* 普通取放升降加速度：短行程优先提高响应，仍保留硬件加减速。 */
#define ARM_LIFT_TRANSFER_ACCEL 240U
extern const int ARM_PUSH_SPEED_RPM;
extern const int ARM_FINAL_RETRACT_SPEED_RPM;
extern const int ARM_LIFT_SPEED_RPM;
/* 滑台≤20mm且升降≤30mm的区域禁止两轴同时移动；限制的是运动路径，不是目标是否可选。 */
extern const float ARM_PARALLEL_PUSH_MIN_MM;
extern const int ARM_PARALLEL_LIFT_MIN_MM;
extern const float ARM_PARALLEL_PUSH_WAYPOINT_MM;
extern const int ARM_PARALLEL_LIFT_WAYPOINT_MM;
/* 升降小于25mm且滑台到让位路点后，才允许机械臂旋转。 */
extern const int ARM_YAW_START_LIFT_MM;
/* 从车上取料后，机械臂向外转到此实际角度才启动转盘，避免撞到下一物块。 */
extern const float TRAY_INDEX_ARM_CLEAR_YAW_DEG;

/* 车上抓取和放置高度分别设置，都是升降软件位置；抓取指从车上取走，放置指放到车上。 */
extern const int TRAY_PICKUP_LIFT_MM;
extern const int TRAY_DROPOFF_LIFT_MM;
/* 仅粗加工中间位：夹爪闭合插值完成后额外等待，确保先夹紧再上抬，最后一次取料也适用。 */
extern const int ROUGH_CENTER_GRIP_SETTLE_MS;
/* 粗加工最后放置到第一次取回之间的空夹爪过渡参数。 */
extern const int ROUGH_TRANSFER_BLOCK_HEIGHT_MM;
extern const int ROUGH_TRANSFER_CLEARANCE_MM;
/* 从车上抓取高度上抬的相对行程；升降数值向下增大，此处不是绝对高度。 */
extern const int TRAY_PICKUP_CLEARANCE_MM;
#define TRAY_PICKUP_TURN_LIFT_MM (TRAY_PICKUP_LIFT_MM > TRAY_PICKUP_CLEARANCE_MM ? \
    TRAY_PICKUP_LIFT_MM - TRAY_PICKUP_CLEARANCE_MM : 0)
extern const PlacementPose placement_tray;

/* 地面槽位1、2、3对应完整姿态，角度和推出量一起匹配；车上转盘编号和任务槽位编号独立。 */
extern const PlacementPose placement_rough_flat[3];
extern const PlacementPose placement_rough_pickup[3];
/* 放置、取回按任务码顺序查询槽位；姿态表仍按物理槽位1、2、3索引。 */
extern const PlacementPose placement_temp_flat[3];
/* 下层物块高度60mm，码垛升降软件位置比平放减少60mm；实际平放高度以姿态表为准。 */
extern const int PLACEMENT_BLOCK_STACK_HEIGHT_MM;
extern const PlacementPose placement_temp_stack[3];

#endif

/* 配置分区：原料区几何映射 */
#ifndef RAW_HEIGHT_CONFIG_H
#define RAW_HEIGHT_CONFIG_H
#define RAW_HEIGHT_CALIBRATED 0 /* New moving camera: old fixed mapping invalid. */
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

/* 配置分区：原料区抓取与识别 */
#ifndef RAW_GRAB_CONFIG_H
#define RAW_GRAB_CONFIG_H

/* 两种协议都严格按任务顺序取料：0使用j～o请求；1使用&HH单颜色位图请求。 */
#if RAW_COLOR_FIRST_ENABLED != 0 && RAW_COLOR_FIRST_ENABLED != 1
#error Invalid RAW_COLOR_FIRST_ENABLED
#endif

/* 原始3264×2464画面等比例缩为640×480，两侧留2像素；目标坐标以当前标定为准。 */
extern const float RAW_IMAGE_CENTER_U;
extern const float RAW_IMAGE_CENTER_V;
/* 原料中心高位观察：车边距盘边由RAW_BODY_EDGE_CLEARANCE_MM统一指定。
 * 独立于手动标定基准40mm；到站和每个物块抓取入口共用，避免缩回。 */
/* 40mm间距时已标定的118.8mm观察位；随间距按滑台实测比例换算。
 * 盘沿伸入量变化由导航抵消，因此不再次叠加到观察位。 */
#define RAW_PICK_OBSERVE_PUSH_MM (118.8f + (RAW_BODY_EDGE_CLEARANCE_MM - 40.0f) / RH_REACH_PER_PUSH)
#define RAW_PICK_LIFT_UP_ACCEL 240U /* 闭爪后完整上抬：提高硬件加速度，保留缓起停。 */
#define RAW_PICK_PUSH_TRAVEL_RPM ARM_AXIS_SPEED_LIMIT_RPM  /* 带料回车与放料前推限速。 */
#define RAW_PICK_PUSH_SCAN_RPM 800U    /* 空载遍历慢速，便于观察。 */
#define RAW_SCAN_YAW_RATE_DEG_S 60.0f
/* 已知目标方向的高位接近，不再使用慢速遍历参数。 */
#define RAW_TARGET_APPROACH_PUSH_RPM 2000U
#define RAW_TARGET_APPROACH_YAW_RATE_DEG_S 240.0f
#define RAW_OBSERVE_TRANSFER_YAW_RATE_DEG_S 400.0f /* 放料后空载回观察位。 */
#define RAW_OBSERVE_TRANSFER_PUSH_RPM ARM_AXIS_SPEED_LIMIT_RPM
#define RAW_RETURN_YAW_RATE_DEG_S 400.0f /* 回车连续曲线峰值，末端仍缓停。 */
/* 连续回车试验几何。盘心与上方导航净距共用同一来源；按用户要求视作静盘，
 * 不影响抓取阶段的运动跟踪。60mm包括两块25mm半径+10mm试验余量。
 * 完整支架/相机与车载物块尚需实物验路径，不能宣称任意相位保证避碰。 */
#define RAW_RETURN_DISK_CENTER_X_MM (RAW_BODY_HALF_LENGTH_MM + RAW_BODY_EDGE_CLEARANCE_MM + RAW_DISK_RADIUS_MM - RAW_ARM_PIVOT_FORWARD_MM)
#define RAW_RETURN_DISK_CENTER_Y_MM 0.0f
#define RAW_RETURN_CLEARANCE_MM 60.0f
#define RAW_RETURN_PHASE_ERROR_DEG 3.0f
#define RAW_RETURN_DISK_SPEED_BOUND_DEG_S 0.0f /* 仅回车避让使用静止假设。 */
#define RAW_RETURN_PUSH_RATE_MM_S 600.0f /* 轨迹速度，驱动RPM上限用ARM_AXIS_SPEED_LIMIT_RPM。 */
#define RAW_RETURN_PLAN_BUDGET_MS 250U
#define RAW_PICK_PUSH_TRACK_RPM 1800U   /* 直降时的前推修正，仍沿用小步限幅。 */
/* 已识别目标的高位对中使用跟踪速度，不再误用800RPM搜索速度。 */
#define RAW_PICK_PUSH_ALIGN_RPM RAW_PICK_PUSH_TRACK_RPM
/* 小于0.2mm的同向目标抖动不重复下发；累计超阈值仍立即更新。 */
#define RAW_PICK_PUSH_COMMAND_EPS_MM 0.2f
/* 码垛外绕净空：张开半环平面包络约39mm + 物块半径25mm + 10mm余量。
 * 取75mm；包含空爪回程，不仅考虑被夹物块。相机/支架实物外廓仍须复核。 */
#define STACK_TRANSFER_CLEARANCE_MM 75.0f
#define RAW_LOADED_YAW_RATE_DEG_S 120.0f
#define RAW_SIDE_MIN_PUSH_MM 120.0f
#define RAW_SIDE_CROSS_PUSH_MM 125.0f
#define RAW_SIDE_EXIT_OFFSET_DEG 35.0f
#define RAW_TRAY_BLEND_YAW_DEG 6.0f
#define RAW_TRAY_BYPASS_EXTRA_MM 0.0f /* 用户确认：车盘回转保持不小于放料前推，无额外外伸。 */
/* 工位取放外圈回转专用；保留全局400度/秒和原料抓取参数。
 * 减少伸臂带料惯性，同时用连续圆弧消除中途重复起停。需实车验证。 */
#define STATION_TRANSFER_YAW_RATE_DEG_S 300.0f
#define STATION_TRANSFER_PUSH_ACCEL 220U /* 工位径向硬件缓起停；不改变底盘。 */
#define RAW_PICK_OBSERVE_YAW_DEG 284.4f /* 30mm间距，恢复原相机中心观察角。 */
extern const int RAW_DEBUG_READY_PUSH_MM;
extern const int RAW_DEBUG_GRAB_HEIGHT_MM;
extern const int RAW_DEBUG_LIFT_MAX_MM;
extern const int RAW_DEBUG_PUSH_LIMIT_MM;
extern const float RAW_DEBUG_YAW_COMMAND_DEG;
extern const float RAW_DEBUG_PUSH_PULSES_PER_MM;

/* 旧像素微调矩阵：毫米位移=矩阵×圆心与目标的像素差；非对角项用于相机倾斜造成的轴耦合。 */
extern const float RAW_ALIGN_XX_MM_PER_PX;
extern const float RAW_ALIGN_XY_MM_PER_PX;
extern const float RAW_ALIGN_YX_MM_PER_PX;
extern const float RAW_ALIGN_YY_MM_PER_PX;
extern const float RAW_ALIGN_TOLERANCE_PX;
extern const int RAW_ALIGN_CONFIRMATIONS;
extern const int RAW_ALIGN_MAX_ROUNDS;
extern const float RAW_ALIGN_MAX_STEP_MM;
extern const float RAW_ALIGN_MAX_TOTAL_MM;
extern const int RAW_ALIGN_SPEED;
extern const int RAW_ALIGN_SETTLE_MS;
extern const int RAW_ALIGN_VISION_TIMEOUT_MS;
extern const int RAW_ALIGN_PAUSE_TIMEOUT_MS;

#endif

/* 配置分区：上电与发车姿态 */
#ifndef START_PROJECTION_CONFIG_H
#define START_PROJECTION_CONFIG_H
/* 1紧凑上电姿态，0原有上电姿态。 */
extern const float START_PROJECTION_SERVO_ANGLE_DEG;
#define START_PROJECTION_YAW_DEG START_PROJECTION_SERVO_ANGLE_DEG
extern const float START_PROJECTION_PUSH_MM;
/* 初始化后等待驱动器稳定，再执行首次推出。 */
extern const int START_PROJECTION_PUSH_DELAY_MS;
extern const float ARM_LEGACY_BOOT_YAW_DEG;
extern const float TRAY_LEGACY_BOOT_ANGLE_DEG;
/* 停车标定和底盘测试保留原有上电姿态。 */
#define START_PROJECTION_ACTIVE \
    (START_PROJECTION_POSE_ENABLED && !PLACEMENT_CALIBRATION_MODE && (!BASIC_MOTION_ONLY || NAV_ARM_PREPARATION_ACTIVE) && !IMU_CALIBRATION_MODE && \
     !VISION_MECHANICAL_CALIBRATION_MODE && !RAW_GRAB_DEBUG_MODE && \
     !NAV_POINT_CALIBRATION_MODE && !WHEEL_CALIBRATION_MODE && !NAV_DISTANCE_TEST_MODE && !MOTION_CALIBRATION_MODE)
#define ARM_BOOT_PWM_YAW_DEG \
    ((THREE_CIRCLE_FIXED_YAW_ACTIVE || (BASIC_MOTION_ONLY && NAV_MOTION_STATION_VISION && !NAV_ARM_PREPARATION_ACTIVE)) ? ARM_TRAY_YAW_DEG : \
     (START_PROJECTION_ACTIVE ? START_PROJECTION_SERVO_ANGLE_DEG : ARM_LEGACY_BOOT_YAW_DEG))
#define TRAY_BOOT_ANGLE_DEG \
    (NAV_ARM_PREPARATION_ACTIVE ? TRAY_TRAVEL_ANGLE_DEG : (START_PROJECTION_ACTIVE ? 0.0f : TRAY_LEGACY_BOOT_ANGLE_DEG))
#endif

/* 配置分区：夹爪配置 */
#ifndef GRIPPER_CONFIG_H
#define GRIPPER_CONFIG_H
/* 夹爪实际张开角；旧值为44°。 */
extern const float GRIP_OPEN_COMMAND_ANGLE_DEG;
/* 插值时间，单位ms；旧值为300ms，不另加等待。 */
extern const float GRIP_OPEN_TIME_MS;
#endif

/* 舵机速度与加减速参数声明。 */
/* 单位是指令角速度，不是轴实测速度；PWM周期保持20ms。 */
extern const float ARM_SERVO_RATE_DEG_S;
extern const float TRAY_SERVO_RATE_DEG_S;
extern const float SERVO_RAMP_FRACTION;
/* 放置回转两端各占35%；普通机械臂回收回转两端各占30%。 */
#define ARM_RETURN_RAMP_FRACTION 0.30f
#define ARM_PLACE_RAMP_FRACTION 0.30f
/* 持料放置独立限速；空载回收仍使用原400度/秒。 */
#define ARM_PLACE_RATE_DEG_S 400.0f
/* 带料放置S曲线峰值加速度试调上限；短转角自动降峰值，空爪回收不受影响。 */
#define ARM_PLACE_ACCEL_DEG_S2 2000.0f
extern const float GRIP_CLOSE_TIME_MS;

/* 参数实值：修改后重新编译；驱动通过上面的声明共享。 */
#ifdef ROBOT_CONFIG_DEFINE_PARAMETERS
/* 固件固定参数：修改后重新编译烧录；网页阈值和放置数据另行保存。 */

/* 导航参数，集中定义在本文件。 */
const float NAV_DISTANCE_TEST_DISTANCE_MM = (FLOW_RAW_STRAIGHT_TEST || FLOW_FORWARD_BACK_CALIBRATION) ? 1600.0f : (FLOW_AXIS_AUTO_TEST ? 300.0f : (FLOW_TEST_MODE ? 500.0f : 1000.0f));
const float NAV_PARK_STRAIGHT_DISTANCE_MM = 0.0f;
const float NAV_WORLD_X_SIGN = (-1.0f);
const float NAV_WORLD_Y_SIGN = (1.0f);
const float NAV_POSITION_PULSES_PER_REV = 3200.0f;
const int NAV_POSITION_LOOKAHEAD_MS = 150;
const int NAV_POSITION_START_TIMEOUT_MS = 150;
const int NAV_POSITION_FINISH_TIMEOUT_MS = 600;
/* 常规收尾只有600ms预算，超时制动后直接返回。 */
const int NAV_POSITION_FINISH_RETRIES = 0;
/* 100mm轮约0.79mm轮缘位移，略宽于驱动器默认0.8°到位窗口；不是地面定位精度。 */
const float NAV_POSITION_TOLERANCE_PULSES = 8.0f;
const int NAV_POSITION_FEEDBACK_STALE_MS = 350U;
const float NAV_POSITION_CATCHUP_MS = 300.0f;
const float NAV_POSITION_CATCHUP_MAX_RPM = 60.0f;
const int NAV_ROUTE_SPEED = NAV_SLOW_TUNING_MODE ? 100 : (FLOW_SPEED_COMPARE_MODE ? 100 : 200);
const int NAV_CENTER_CROSS_SPEED = NAV_SLOW_TUNING_MODE ? 90 : (FLOW_SPEED_COMPARE_MODE ? 80 : 160);
const int NAV_START_SPEED = NAV_SLOW_TUNING_MODE ? 80 : (FLOW_SPEED_COMPARE_MODE ? 100 : 200);
const int NAV_DOCK_SPEED = NAV_SLOW_TUNING_MODE ? 35 : (FLOW_SPEED_COMPARE_MODE ? 27 : 55);
/* 延长起停时间减小速度变化率；规划器重新分配时间，不改变目标距离。 */
const int NAV_ROUTE_RAMP_MS = 1000;
const int NAV_ROUTE_BRAKE_MS = 1000;
const float NAV_HEADING_KP = 3.0f;
const float NAV_LATERAL_HEADING_KP = 3.0f;
const float NAV_HEADING_KI = 0.0f;
const float NAV_HEADING_I_MAX_OUTPUT = 2.0f;
const float NAV_HEADING_I_ACTIVE_DEG = 3.0f;
const float NAV_HEADING_KD = 6.0f;
const float NAV_HEADING_D_FILTER_ALPHA = 0.25f;
const float NAV_HEADING_MAX_OUTPUT = NAV_SLOW_TUNING_MODE ? 20.0f : 30.0f;
const float NAV_TURN_TOLERANCE_DEG = 0.3f;
const float NAV_TURN_D_FILTER_ALPHA = 0.60f;
const float NAV_TURN_BRAKE_ZONE_DEG = 4.0f;
const float NAV_TURN_APPROACH_MIN_OUTPUT = 12.0f;
const float NAV_TURN_APPROACH_SLOW_RATE = 0.5f;
const float NAV_TURN_D_BRAKE_FRACTION = 0.70f;
#if NAV_TURN_LEGACY_PROFILE
const int NAV_TURN_ACCELERATION = NAV_SLOW_TUNING_MODE ? 120 : 230;
const float NAV_TURN_KP = 2.0f;
const float NAV_TURN_KD = 0.8f;
const float NAV_TURN_MAX_OUTPUT = NAV_SLOW_TUNING_MODE ? 120.0f : 230.0f;
const float NAV_HALF_TURN_KP = 2.0f;
const float NAV_HALF_TURN_KD = 0.8f;
const float NAV_HALF_TURN_MAX_OUTPUT = NAV_SLOW_TUNING_MODE ? 120.0f : 230.0f;
const float NAV_TURN_FINAL_KP = 2.0f;
const float NAV_HALF_TURN_FINAL_KP = 2.0f;
const float NAV_TURN_FINAL_KI = 0.06f; /* 每50 ms积分增益，仅末段精调使用。 */
const float NAV_TURN_FINAL_KD = 0.4f;
const float NAV_TURN_FINAL_MAX_OUTPUT = NAV_SLOW_TUNING_MODE ? 90.0f : 230.0f;
const float NAV_HALF_TURN_FINAL_MAX_OUTPUT = NAV_SLOW_TUNING_MODE ? 90.0f : 230.0f;
#else
const int NAV_TURN_ACCELERATION = NAV_SLOW_TUNING_MODE ? 120 : 150;
const float NAV_TURN_KP = 4.0f;
const float NAV_TURN_KD = 8.0f;
const float NAV_TURN_FINAL_KD = 1.0f;
const float NAV_TURN_FINAL_KI = 0.06f; /* 每50 ms积分增益，仅末段精调使用。 */
const float NAV_TURN_FINAL_MAX_OUTPUT = NAV_SLOW_TUNING_MODE ? 90.0f : 170.0f;
const float NAV_HALF_TURN_FINAL_MAX_OUTPUT = 35.0f;
const float NAV_TURN_MAX_OUTPUT = NAV_SLOW_TUNING_MODE ? 120.0f : 170.0f;
const float NAV_HALF_TURN_KP = 3.6f;
const float NAV_HALF_TURN_KD = 6.0f;
const float NAV_HALF_TURN_MAX_OUTPUT = NAV_SLOW_TUNING_MODE ? 90.0f : 115.0f;
#endif
const float NAV_DISTANCE_SCALE_REFERENCE = 2.500f;
#if !NAV_RATIO_TEST_MODE
const float NAV_FORWARD_DISTANCE_SCALE = 2.500f;
/* 保留合并前main在比例标定开关=1时实际生效的2.500，避免切回比赛后额外放大3.6%。 */
const float NAV_LATERAL_DISTANCE_SCALE = 2.500f;
#endif
/* 扫码随巡航速度通过；弯道仍使用正常弯道速度。 */
const int NAV_QR_SPEED = NAV_SLOW_TUNING_MODE ? 100 : (FLOW_SPEED_COMPARE_MODE ? 100 : 200);
const float NAV_QR_SLOW_BEFORE_MM = 450.0f;
const float NAV_QR_SLOW_AFTER_MM = 450.0f;
const float NAV_STATION_NO_RING_RETREAT_MM = 25.0f;
const int NAV_COARSE_ALIGN_SPEED = 100;
const int NAV_FINE_ALIGN_SPEED = 60;
/* 三圆短距修正独立调参，初值与原控制相同；不改变道路标定。 */
const int NAV_VISION_ALIGN_SPEED = 60;
const int NAV_VISION_ALIGN_RAMP_MS = 400;
const int NAV_VISION_ALIGN_BRAKE_MS = 400;
const uint32_t NAV_VISION_SETTLE_MS = 120U;
const float NAV_CURVE_RADIUS_MM = 150.0f;
const float NAV_ROUGH_TO_TEMP_CURVE_RADIUS_MM = 150.0f;
/* Nominal model wheel centers: longitudinal 190mm, lateral 215.964mm.
 * Wheel rpm per deg/s = ((190+215.964)/2)/(50*6). */
const float NAV_CURVE_TRACK_OFFSET_MM = 0.0f;
/* 正常圆角保持70档，读取实车日志评估后再决定是否提高。 */
const int NAV_CURVE_SPEED = NAV_SLOW_TUNING_MODE ? 60 : (FLOW_SPEED_COMPARE_MODE ? 35 : 70);
const int NAV_CENTER_CURVE_BRAKE_MS = NAV_SLOW_TUNING_MODE ? 900 : 1100;
const int NAV_CENTER_CURVE_RAMP_MS = NAV_SLOW_TUNING_MODE ? 900 : 1100;
const float NAV_CENTER_TURN_APPROACH_SHORTEN_MM = 0.0f;
const int NAV_TRIM_SPEED = NAV_SLOW_TUNING_MODE ? 20 : (FLOW_SPEED_COMPARE_MODE ? 12 : 25);
const float NAV_ROAD_HEADING_TOLERANCE_DEG = 0.3f;
const float NAV_STATION_HEADING_TOLERANCE_DEG = 0.3f;
const float NAV_STATION_LINE_KI = 0.0f;
const float NAV_STATION_LINE_I_MAX_DEG = 0.30f;
const float NAV_STATION_LINE_I_ACTIVE_DEG = 3.0f;
const float NAV_START1_FIRST_RAW_LATERAL_EXTRA_MM = 0.0f;
/* 所有经验到站/路段补偿归零，只按地图距离与轴比例运行。 */
const float NAV_FIRST_RAW_LATERAL_EXTRA_MM = 0.0f;
const float NAV_TEMP_TO_RAW_LATERAL_EXTRA_MM = 0.0f;
/* 不再额外延长原料到粗加工路段。 */
const float NAV_RAW_TO_ROUGH_SHORTEN_MM = NAV_PRETURN_SHORT_STOP_MM;

const float NAV_RAW_APPROACH_EXTRA_MM = NAV_RAW_LONGITUDINAL_COMPENSATION(0.0f);
/* 合并前main的这两项被比例开关屏蔽；比赛模式显式保留原来生效的0mm。 */
const float NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM = NAV_RAW_LONGITUDINAL_COMPENSATION(0.0f);
const float NAV_TEMP_TO_RAW_SHORTEN_MM = NAV_RAW_LONGITUDINAL_COMPENSATION(0.0f);

/* 2026-11-03重新安装回转舵机后的实测PWM角。
 * 放置表以中间圆为基准：新角=283.5+(旧角-180)，保持左右偏角。
 * 上电位、料盘位分别实测，不能用同一个偏移替代。 */
/* 放置参数，集中定义在本文件。 */
const float ARM_RETRACT_PUSH_MM = 10.0f;
const float STATION_DETECT_PUSH_MM = 1.0f;
/* 前推与升降传动比例不同，不共用最高转速；数值待带载实测验证。 */
const int ARM_PUSH_SPEED_RPM = ARM_AXIS_SPEED_LIMIT_RPM;
const int ARM_FINAL_RETRACT_SPEED_RPM = ARM_AXIS_SPEED_LIMIT_RPM;
const int ARM_LIFT_SPEED_RPM = ARM_AXIS_SPEED_LIMIT_RPM;
const float ARM_PARALLEL_PUSH_MIN_MM = 20.0f;
const int ARM_PARALLEL_LIFT_MIN_MM = 30;
const float ARM_PARALLEL_PUSH_WAYPOINT_MM = 21.0f;
const int ARM_PARALLEL_LIFT_WAYPOINT_MM = 31;
const int ARM_YAW_START_LIFT_MM = 24;
const float TRAY_INDEX_ARM_CLEAR_YAW_DEG = 223.5f;
const int ROUGH_CENTER_GRIP_SETTLE_MS = 120U;
const int ROUGH_TRANSFER_BLOCK_HEIGHT_MM = 60;
const int ROUGH_TRANSFER_CLEARANCE_MM = 20;
const int TRAY_PICKUP_CLEARANCE_MM = 8;

/* BEGIN_PLACEMENT_POSES */
const int TRAY_PICKUP_LIFT_MM = 32;
const int TRAY_DROPOFF_LIFT_MM = 32; /* 用户实调：放料下降30mm，取料仍下降35mm。 */
const int PLACEMENT_BLOCK_STACK_HEIGHT_MM = 60;
const PlacementPose placement_tray = {55.0f, 35, ARM_TRAY_YAW_DEG, 1}; /* 已确认取料姿态；这个里面的高度参数被弃用了。 */
/* 地面槽位沿用原标定角 +103.5°（180° → 283.5°）；滑台前移25mm后，
 * 地面槽位指令减25mm。独立实测的车载料盘姿态不套用这项换算。 */
//平推，高度，角度
const PlacementPose placement_rough_flat[3] = {
    {83.1f, 125, 332.3f, 1},
    {15.2f, 125, 281.7f, 1},
    {86.32f, 125, 231.7f, 1}
};
const PlacementPose placement_rough_pickup[3] = {
    {83.1f, 134, 332.3f, 1},
    {15.2f, 134, 281.7f, 1},
    {86.7f, 134, 231.7f, 1}
};
const PlacementPose placement_temp_flat[3] = {
    {82.5f, 125, 332.3f, 1},
    {15.2f, 125, 281.5f, 1},
    {84.8f, 125, 231.7f, 1}
};
const PlacementPose placement_temp_stack[3] = {
    {82.5f, 65, 332.3f, 1},
    {15.2f, 65, 281.5f, 1},
    {84.8f, 65, 232.7f, 1}
};
/* END_PLACEMENT_POSES */

/* 原料区几何映射参数，集中定义在本文件。 */
const float RH_CAMERA_X_MM = 0.0f;
const float RH_CAMERA_Y_MM = 200.0f;
const float RH_CAMERA_HEIGHT_MM = 330.0f;
const float RH_TARGET_HEIGHT_MM = 145.0f;
const float RH_PIVOT_X_MM = 0.563540413f;
const float RH_PIVOT_Y_MM = -13.58488976f;
/* 沿用旧前推软件零位及倍率；安装整体向外前移25mm只在此加一次。
 * 相同前推指令下夹持半径增加25mm，不另改编码器零位或升降基准。 */
const float RH_REACH_OFFSET_MM = 90.74828255f + 25.0f;
const float RH_REACH_PER_PUSH = 1.059669354f;
const float RH_YAW_CENTER_DEG = ARM_FORWARD_YAW_DEG;
const float RH_YAW_SIGN = -1.0f;
const float rh_grasp_lift_mm = 45.0f;
const float RH_PUSH_MIN_MM = 1.0f;
const float RH_PUSH_MAX_MM = 200.0f; /* 用户实测最大前推。 */
const float RH_YAW_MIN_DEG = 0.0f;
const float RH_YAW_MAX_DEG = 360.0f;
const float raw_ground_h[9] = {-0.7115465981f,-0.001980786428f,244.797033f,-0.007450319609f,0.7024441957f,34.89247634f,-0.00003745881771f,-0.00009694498175f,1.0f};
const float raw_corner_uv[8] = {2.0f,0.0f,637.0f,0.0f,637.0f,479.0f,2.0f,479.0f};
const float raw_sampled_hull_uv[16] = {562.0f,106.0f,554.0f,425.0f,452.0f,428.0f,344.0f,428.0f,183.0f,424.0f,126.0f,422.0f,122.0f,106.0f,343.0f,105.0f};

/* 上电、舵机及停车放置调试参数。 */
const float RAW_IMAGE_CENTER_U = 340.0f;
const float RAW_IMAGE_CENTER_V = 140.0f;
const int RAW_DEBUG_READY_PUSH_MM = 40;
const int RAW_DEBUG_GRAB_HEIGHT_MM = 45;
const int RAW_DEBUG_LIFT_MAX_MM = 135;
const int RAW_DEBUG_PUSH_LIMIT_MM = 200;
const float RAW_DEBUG_YAW_COMMAND_DEG = THREE_CIRCLE_FIXED_YAW_ACTIVE ? ARM_TRAY_YAW_DEG : ARM_FORWARD_YAW_DEG;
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
const float START_PROJECTION_SERVO_ANGLE_DEG = ARM_HOME_YAW_DEG;
const float START_PROJECTION_PUSH_MM = 115.0f; /* 上电前推准备位；实测最大行程200 mm。 */
const int START_PROJECTION_PUSH_DELAY_MS = 1000;
const float ARM_LEGACY_BOOT_YAW_DEG = ARM_HOME_YAW_DEG;
const float TRAY_LEGACY_BOOT_ANGLE_DEG = 60.0f;
/* 用户给定0.13秒/60度，标称约461.5度/秒；指令峰值400，两端各15%缓启停。 */
const float ARM_SERVO_RATE_DEG_S = 400.0f;
const float TRAY_SERVO_RATE_DEG_S = 1000.0f;
const float SERVO_RAMP_FRACTION = 0.15f;
const float GRIP_CLOSE_TIME_MS = 180.0f;
const float GRIP_OPEN_COMMAND_ANGLE_DEG = 60.2f;
const float GRIP_OPEN_TIME_MS = 180.0f;

#endif
#endif
