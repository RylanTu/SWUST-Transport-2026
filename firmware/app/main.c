/* 主程序：比赛流程、导航、抓放和标定集中在本文件。
 * 所有标志位和固定参数见 robot_config.h。
 * 阅读顺序：任务/路线构造 → nav_* 路段执行 → 到站视觉对位 → 抓放流程。
 * 路线规划给出节点与航向，实际连续运动由 pid.c 和 route_*_profile.h 执行。
 * 地图坐标、车身前后/横向和机械臂坐标不可混用；转换处需保留符号约定。
 * 标定参数与固定路线已经经过实车调整，重构时不能顺带改半径、补偿或停车点。 */
#include "stm32f4xx.h"
#include "usart.h"
#include "delay.h"
#include "board.h"
#include "Emm_V5.h"
#include <math.h>
#include "robot_config.h"
#include "nav_body_geometry.h"
#include "station_visual_servo.h"
#include "uart6_ckp.h"
#include "Serial.h"
#include "yyb_move.h"
#include "imu.h"
#include "PWM.h"
#include "LED.h"
#include "OLED.h"
#include "swith.h"
#include "pid.h"
/* pid.h为历史编码文件；外圈随切线转向接口在此显式声明。 */
uint8_t PID_car_move_path_facing_with_corner(const RoutePathPoint *points,unsigned count,
                                   float radius,float angle,float speed,unsigned slow_corner,
                                   int drive_direction,
                                   void (*work)(void),void (*arrival)(void));
uint8_t PID_car_move_path_facing_start_with_corner(const RoutePathPoint *points,unsigned count,
                                   float radius,float angle,float speed,unsigned slow_corner,
                                   int drive_direction,
                                   void (*work)(void),void (*arrival)(void));
void PID_set_center_cross_heading(uint8_t enabled);
static uint8_t nav_park_extended=0;
#include "usart5.h"
#include "wit_c_sdk.h"
#include "exti.h"
#include <string.h>
#include "servo_motion_profile.h"

#define YAW_HOME_ANGLE_DEG ARM_HOME_YAW_DEG
#define YAW_RAW_CENTER_ANGLE_DEG ARM_FORWARD_YAW_DEG
#define YAW_RAW_POSITION2_ANGLE_DEG (YAW_RAW_CENTER_ANGLE_DEG + 17.0f)
#define YAW_RAW_POSITION3_ANGLE_DEG (YAW_RAW_CENTER_ANGLE_DEG - 17.0f)
#define YAW_PROCESS_CENTER_ANGLE_DEG ARM_FORWARD_YAW_DEG
#define GRIP_CLOSE_COMMAND_ANGLE GRIP_CLOSE_COMMAND_ANGLE_DEG
#define PLACE_STAGE_ROUGH 0
#define PLACE_STAGE_TEMP_FLAT 1
#define PLACE_STAGE_TEMP_STACK 2
#define VISION_TIMEOUT_MS 20000U
#define QR_TIMEOUT_MS 25000U
#define NAV_NODE_COUNT 9U
#define NAV_EDGE_COUNT 12U
#define NAV_MASK_ALL 0x001FFFFFUL
#define NAV_LEG_COUNT 8U
#define NAV_INF 0xFFFFU
typedef enum
{
	ST_START = 0,
	ST_QR,
	ST_RAW,
	ST_ROUGH,
	ST_TEMP
} Station;

typedef struct
{
	char raw_code[16];
	uint8_t color_order[2][3];
	uint8_t rough_slot[2][3];
	uint8_t temp_slot[3];
	uint8_t temp_slot_by_color[7];
} TaskPlan;

typedef struct
{
	uint8_t grasp_ok;
	uint8_t rough_place_ok;
	uint8_t temp_flat_ok;
	uint8_t stack_ok;
	uint8_t current_stage;
} MatchStats;

typedef struct
{
	uint8_t start_zone;
	uint32_t obstacle_mask;
	uint8_t locked;
} RouteConfig;


typedef struct { int16_t x,y; } NavPoint;
typedef struct { uint8_t count, nodes[9]; } NavLeg;
typedef struct {
    NavLeg legs[NAV_LEG_COUNT];
    uint32_t mask, preview, total_mm;
    uint16_t sequence;
    uint8_t zone, valid, cursor;
} NavMission;

/* 比赛公共状态声明，定义见下方比赛流程。 */
extern RouteConfig route_config;
extern TaskPlan task_plan;
extern MatchStats match_stats;
extern Station current_station;
extern uint8_t vision_online;
extern uint8_t qr_request_inflight;
extern uint8_t task_plan_ready;
extern uint8_t nav_departed_early;
extern uint8_t tray_clearance_pending;
extern uint8_t raw_prefetched_batch;
extern uint8_t raw_visit_count;
extern uint8_t temp_visit_count;
extern uint8_t station_prefetched_command;
extern uint8_t station_heading_corrections;
extern uint8_t station_prefetched_corrections;
extern NavMission nav_mission;

/* 辅助函数声明；驱动接口仍由对应驱动头文件提供。 */
void robot_run(void);
void start_projection_prepare(void);
void start_projection_restore(void);
void grip_open_start(void);
void robot_init_2026(void);
void hmi_set_text(const char *component, const char *text);
void hmi_show_route_config(const RouteConfig *config);
void hmi_show_task(const TaskPlan *plan);
void hmi_show_stats(const MatchStats *stats, const char *stage);
void hmi_show_vision_state(const char *state);
uint8_t vision_position_valid(void);
void hmi_show_vision_point(const char *tag);
uint8_t wait_serial_message(uint8_t command, uint8_t expected_type, uint32_t timeout_ms);
uint8_t vision_query(uint32_t timeout_ms);
uint8_t parse_task_plan(TaskPlan *plan);
void hmi_command(const char *command);
void hmi_number(const char *name,uint32_t value);
uint8_t screen_imu_handle(const HMI_RoutePacket *packet);
uint8_t wait_route_config(RouteConfig *config, uint8_t allow_physical_start);
void nav_set_heading_reference(float heading_deg);
uint8_t nav_prepare_mission(uint8_t zone,uint32_t mask,uint16_t sequence);
void raw_request_first(uint8_t batch);
void nav_depart_after_last_piece(void);
uint8_t navigate_start_to_qr(const RouteConfig *config);
void raw_prefetch_first(uint8_t batch);
uint8_t raw_take_prefetched_first(uint8_t batch);
void navigate_qr_to_raw(const RouteConfig *config);
void navigate_raw_to_rough(const RouteConfig *config);
void navigate_rough_to_temp(const RouteConfig *config);
void navigate_temp_to_raw(const RouteConfig *config);
void navigate_temp_to_start(const RouteConfig *config);
uint8_t align_station_once(uint8_t coarse_command, uint8_t fine_command);
uint8_t align_station(uint8_t coarse_command, uint8_t fine_command);
void finish_empty_tray_clearance(void);
uint8_t collect_batch(uint8_t batch, const TaskPlan *plan, MatchStats *stats);
uint8_t process_rough(uint8_t batch, const TaskPlan *plan, MatchStats *stats);
uint8_t place_first_batch(const TaskPlan *plan, MatchStats *stats);
uint8_t stack_second_batch(const TaskPlan *plan, MatchStats *stats);
void safe_stop(const MatchStats *stats, const char *reason);
void grip_close_and_wait(void);
void grip_close_timed(unsigned close_ms);
const char *grip_pwm_readback(int selector);
void placement_calibration_run(void);
#define set_zhuashou_he() grip_close_and_wait()

/* ==================== 比赛流程与公共状态 ==================== */


RouteConfig route_config = {2, 0, 0};
TaskPlan task_plan;
MatchStats match_stats;
Station current_station = ST_START;
uint8_t vision_online = 0;
uint8_t qr_request_inflight = 0;
uint8_t task_plan_ready = 0;
uint8_t nav_departed_early = 0;
uint8_t tray_clearance_pending = 0;
uint8_t raw_prefetched_batch = 0xff;
uint8_t raw_visit_count = 0;
uint8_t temp_visit_count = 0;
uint8_t station_prefetched_command = 0;
uint8_t station_heading_corrections = 0;
uint8_t station_prefetched_corrections = 0;

#if MOTION_CALIBRATION_MODE || NAV_DISTANCE_TEST_MODE || (BASIC_MOTION_ONLY && NAV_ROUTE_STEP_TEST)

/* INLINE_BEGIN nav_distance_test.h */
#ifndef NAV_DISTANCE_TEST_H
#define NAV_DISTANCE_TEST_H
#include "../drivers/motor/car_xy_scale.h"
#include "../drivers/motor/can.h"
#include "../drivers/hmi_uart/optical_flow.h"

typedef struct {
    float requested_forward_mm, requested_lateral_mm;
    float yaw_start_deg, yaw_end_deg;
    float encoder_forward_mm, encoder_lateral_mm;
    float wheel_pulses[4];
    float flow_forward_mm,flow_lateral_mm,fix_x_mm,fix_y_mm;
    unsigned flow_degraded,flow_packets,flow_invalid,flow_crc,flow_samples;
    uint8_t flow_quality,flow_fresh;
    unsigned motion_error;
    uint8_t encoder_valid, completed;
} NavDistanceTestRecord;
#if !MOTION_CALIBRATION_MODE
static volatile NavDistanceTestRecord nav_distance_test_records[4];
#endif

/* 共用屏幕发车握手，每段产生新令牌，避免旧的冻结发车报文重复启动。 */
static void distance_test_reply(const HMI_RoutePacket *p,uint16_t nonce,unsigned state)
{
    hmi_number("ackseq",p->sequence);
    hmi_number("ackzone",p->start_zone);
    hmi_number("ackmask",p->obstacle_mask);
    hmi_number("acknonce",nonce);
    hmi_number("ackpath",0);
    hmi_number("ackstate",state);
    hmi_command("click b25,1");
}

static void distance_test_screen_start(const char *stage,const char *yaw_text,const char *encoder_text)
{
    static uint16_t nonce;
    HMI_RoutePacket current={0},packet;
    unsigned confirmed=0,waiting=0,elapsed=0,i;
    char command[24];
    if(!++nonce) ++nonce;
    HMI_UnlockRouteConfig();
    hmi_command("page 0");
    hmi_number("runlock",0);
    hmi_number("cfgok",0);
    hmi_number("cfgprobe",0);
    for(i=0;i<25;i++) {
        snprintf(command,sizeof(command),"tsw b%u,1",i);
        hmi_command(command);
    }
    hmi_command("tsw b29,1");
    /* 读取屏幕当前选择，不启动比赛路线规划。 */
    hmi_command("click b0,1");
    /* page 0 reloads text widgets: repaint the previous result immediately. */
    delay_ms1(50);
    hmi_set_text("t1",stage);
    hmi_set_text("t2",encoder_text);
    hmi_set_text("t3",yaw_text);
    for(;;) {
#if MOTION_CALIBRATION_MODE && FLOW_RAW_CAPTURE_MODE
        optical_flow_raw_poll(); /* 尺量等待期间仍记录原始数据，不参与纠偏。 */
#endif
        if(HMI_TakeRoutePacket(&packet)) {
            if(packet.kind<=1 && packet.token==0 &&
               (packet.start_zone==1 || packet.start_zone==2)) {
                current=packet; confirmed=packet.kind==1;waiting=elapsed=0;
                distance_test_reply(&current,nonce,confirmed?1:0);
                hmi_set_text("t1",stage);
                hmi_set_text("t2",encoder_text);
                hmi_set_text("t3",yaw_text);
            } else if(confirmed && packet.sequence==current.sequence &&
                      packet.start_zone==current.start_zone &&
                      packet.obstacle_mask==current.obstacle_mask) {
                /* Initial request has no nonce; only the frozen start echoes it. */
                if(packet.kind==3 && packet.token==0) {
                    if(!waiting) elapsed=0;
                    waiting=1;
                    distance_test_reply(&current,nonce,3);
                } else if(packet.kind==2 && waiting && packet.token==nonce) {
                    distance_test_reply(&current,nonce,4);
                    HMI_LockRouteConfig();
                    return;
                }
            }
        }
        delay_ms1(20);
        if(waiting) {
            elapsed+=20;
            if(elapsed>=3000) {
                distance_test_reply(&current,nonce,5);
                confirmed=waiting=elapsed=0;
                if(!++nonce) ++nonce;
                hmi_command("click b0,1");
            } else if(elapsed%500==0) distance_test_reply(&current,nonce,3);
        }
    }
}

static int distance_test_yaw(float *yaw)
{
    uint32_t before=imu_angle_sequence();
    unsigned wait;
    for(wait=0;wait<1000;wait+=20) {
        delay_ms1(20);
        imu_scan(fAcc,fGyro,fAngle);
        if(imu_angle_sequence()!=before && isfinite(fAngle[2]) && fabsf(fAngle[2])<=180.1f) {
            *yaw=fAngle[2]; return 1;
        }
    }
    return 0;
}

static int distance_test_wheels(int32_t positions[4])
{
    static const uint8_t address[4]={2,1,3,4};
    uint32_t before[4];
    unsigned i,wait;
    for(i=0;i<4;i++) {
        before[i]=chassis_position_snapshot(address[i],&positions[i]);
        Emm_V5_Read_Sys_Params(address[i],S_CPOS);
        delay_ms1(2);
    }
    for(wait=0;wait<200;wait+=10) {
        unsigned fresh=0;
        delay_ms1(10);
        for(i=0;i<4;i++)
            if(chassis_position_snapshot(address[i],&positions[i])!=before[i]) ++fresh;
        if(fresh==4) return 1;
    }
    return 0;
}

#if !MOTION_CALIBRATION_MODE
static void nav_distance_test_run(void)
{
    static const char *names[4]={FLOW_RAW_STRAIGHT_TEST ? "RAW 1/4 FORWARD":"TEST FORWARD",
        FLOW_RAW_STRAIGHT_TEST ? "RAW 2/4 BACKWARD":"TEST BACKWARD",
        FLOW_RAW_STRAIGHT_TEST ? "RAW 3/4 LEFT":(FLOW_AXIS_AUTO_TEST ? "TEST RIGHT":"TEST LEFT"),
        FLOW_RAW_STRAIGHT_TEST ? "RAW 4/4 RIGHT":(FLOW_AXIS_AUTO_TEST ? "TEST LEFT":"TEST RIGHT")};
    /* 原始采集按前、后、左、右执行；横向负号为车身左侧。 */
    static const int forward[4]={1,-1,0,0},lateral[4]={0,0,
        (FLOW_AXIS_AUTO_TEST && !FLOW_RAW_STRAIGHT_TEST) ? 1:-1,
        (FLOW_AXIS_AUTO_TEST && !FLOW_RAW_STRAIGHT_TEST) ? -1:1};
    static const int sign[4]={1,-1,1,-1};
    unsigned index,i,step;
    float axis_test_heading=0;
    char yaw_text[80]="SCREEN START",encoder_text[80]="";
    car_move(0,0,0);
    hmi_command("page 0");
#if NAV_CURVE_DEBUG_MODE
    {
        RoutePathPoint points[3]={{0,0},{0,0},{0,0}};
        float yaw,end_yaw,h;
        float leg=NAV_CURVE_DEBUG_STRAIGHT_MM+route_smooth_extent(NAV_CURVE_RADIUS_MM);
        float entry_leg=leg-NAV_CURVE_DEBUG_TURN_ADVANCE_MM;
        unsigned result;
        int32_t enc_before[4],enc_after[4];
        unsigned enc_ok;
        distance_test_screen_start(NAV_CURVE_DEBUG_DRIVE_DIRECTION<0 ?
            (NAV_CURVE_DEBUG_TURN_SIGN>0 ? "BACK YAW RIGHT90":"BACK YAW LEFT90"):
            (NAV_CURVE_DEBUG_TURN_SIGN>0 ? "CURVE RIGHT 90":"CURVE LEFT 90"),yaw_text,encoder_text);
        if(!distance_test_yaw(&yaw)) safe_stop(&match_stats,"TEST IMU MISSING");
        h=yaw*.01745329252f;
        points[1].x=entry_leg*cosf(h); points[1].y=-entry_leg*sinf(h);
        points[2].x=points[1].x+NAV_CURVE_DEBUG_TURN_SIGN*leg*sinf(h);
        points[2].y=points[1].y+NAV_CURVE_DEBUG_TURN_SIGN*leg*cosf(h);
        enc_ok=distance_test_wheels(enc_before);
        PID_set_scan_vertex(0);
        PID_test_log("~CURVETEST:SMOOTH90:%s:DRIVE%d:RMIN%.0f:TOTAL%.1f:LEG%.2f:START%.2f:VEL%u:TICK%u:EARLY%.0f\r\n",
                     NAV_CURVE_DEBUG_TURN_SIGN>0 ? "RIGHT":"LEFT",NAV_CURVE_DEBUG_DRIVE_DIRECTION,
                     (double)NAV_CURVE_RADIUS_MM,(double)(2*NAV_CURVE_DEBUG_STRAIGHT_MM+1.5f*ROUTE_PATH_HALF_PI*NAV_CURVE_RADIUS_MM),(double)leg,
                     (double)yaw,(unsigned)NAV_CURVE_VELOCITY_TEST,(unsigned)NAV_HEADING_CONTROL_PERIOD_MS,(double)NAV_CURVE_DEBUG_TURN_ADVANCE_MM);
        result=PID_car_move_path_facing_with_corner(points,3,NAV_CURVE_RADIUS_MM,
                              yaw,NAV_ROUTE_SPEED,0,NAV_CURVE_DEBUG_DRIVE_DIRECTION,0,0);
        if(!distance_test_yaw(&end_yaw)) end_yaw=NAN;
        PID_test_log("~CURVETEST:RESULT%u:ERR%u:YAW%.2f,%.2f\r\n",
                     result,PID_motion_error(),(double)yaw,(double)end_yaw);
        if(!distance_test_wheels(enc_after)) enc_ok=0;
        if(enc_ok) PID_test_log("~CURVEENC:DELTA%ld,%ld,%ld,%ld\r\n",
            (long)(enc_after[0]-enc_before[0]),(long)(enc_after[1]-enc_before[1]),
            (long)(enc_after[2]-enc_before[2]),(long)(enc_after[3]-enc_before[3]));
        optical_flow_diagnostics();
        PID_stop_trace_dump();
        if(!result || PID_motion_error()) safe_stop(&match_stats,"CURVE TEST FAILED");
        safe_stop(&match_stats,"CURVE TEST DONE");
    }
#endif
    for(step=0;step<(FLOW_FORWARD_BACK_CALIBRATION ? 2U:4U);step++) {
        index=FLOW_FORWARD_BACK_CALIBRATION && FLOW_CALIBRATION_AXIS==2 ? 3-step:step;
        int32_t before[4],after[4];
        double wheel[4];
        char text[80];
        float yaw,end_yaw;
        FlowSample flow_before,flow_after;
        NavDistanceTestRecord record={0};
        if(NAV_DISTANCE_TEST_DIRECTION && index+1!=NAV_DISTANCE_TEST_DIRECTION) continue;
        hmi_show_stats(&match_stats,names[index]);
        snprintf(text,sizeof(text),"%.0fmm @ %.0fRPM",(double)NAV_DISTANCE_TEST_DISTANCE_MM,
                 (double)NAV_DISTANCE_TEST_SPEED);
        if(!nav_distance_test_records[0].completed) hmi_set_text("t3",text);
        if(!FLOW_AXIS_AUTO_TEST || FLOW_FORWARD_BACK_CALIBRATION || step==0)
            distance_test_screen_start(names[index],yaw_text,encoder_text);
        else delay_ms1(FLOW_RAW_STRAIGHT_TEST ? FLOW_RAW_LEG_PAUSE_MS:1000);
        /* 各段已停车；原始采集暂停2秒用于分离零漂与运动数据，然后自动继续。 */
        if(!distance_test_yaw(&yaw)) safe_stop(&match_stats,"TEST IMU MISSING");
        if(FLOW_AXIS_AUTO_TEST && step==0) {
            axis_test_heading=yaw;
            PID_test_log("~FLOWAUTO:LEGS%u:MM%.0f:H%u:QMIN%u:KP%.1f:KI%.1f:KD%.1f\r\n",
                FLOW_FORWARD_BACK_CALIBRATION ? 2U:4U,(double)NAV_DISTANCE_TEST_DISTANCE_MM,
                (unsigned)FLOW_HEIGHT_MM,(unsigned)FLOW_MIN_QUALITY,
                (double)NAV_HEADING_KP,(double)NAV_HEADING_KI,(double)NAV_HEADING_KD);
        }
        record.requested_forward_mm=forward[index]*NAV_DISTANCE_TEST_DISTANCE_MM;
        record.requested_lateral_mm=lateral[index]*NAV_DISTANCE_TEST_DISTANCE_MM;
        record.yaw_start_deg=yaw;
        record.encoder_valid=distance_test_wheels(before);
        optical_flow_snapshot(&flow_before);
        if(!FLOW_RAW_STRAIGHT_TEST && (FLOW_TEST_MODE==2 || FLOW_AXIS_AUTO_TEST) && !flow_sample_fresh(&flow_before,pwm_sample_millis(),FLOW_MAX_AGE_MS))
            safe_stop(&match_stats,"FLOW NOT READY");
#if FLOW_RAW_STRAIGHT_TEST
        /* 以MCU时间标记运动区间；即使质量为0也保留采集并允许本次开环测量。 */
        PID_test_log("~RAWLEG:BEGIN:MS%lu:F%.0f:L%.0f:Y%.3f:LEG%u\n",
            (unsigned long)pwm_sample_millis(),(double)record.requested_forward_mm,
            (double)record.requested_lateral_mm,(double)yaw,index+1);
#endif
        /* 沿用比赛的运动控制、缓启停和距离换算。 */
        if(FLOW_AXIS_AUTO_TEST) {
            /* Same path feed planner as departure: full ramp/brake constraints,
             * with a triangular profile when the test segment is short. */
            RoutePathPoint points[2]={{0,0},{0,0}};
            points[1].x=record.requested_forward_mm;
            points[1].y=record.requested_lateral_mm;
            if(!PID_car_move_path_with_work(points,2,NAV_CURVE_RADIUS_MM,
                         axis_test_heading,NAV_START_SPEED,0,0))
                safe_stop(&match_stats,"TEST PATH FAILED");
        } else PID_car_move_distance(record.requested_forward_mm,record.requested_lateral_mm,
                                    yaw,NAV_DISTANCE_TEST_SPEED);
        record.motion_error=PID_motion_error();
#if FLOW_RAW_STRAIGHT_TEST
        PID_test_log("~RAWLEG:END:MS%lu:ERR%u:LEG%u\n",
            (unsigned long)pwm_sample_millis(),record.motion_error,index+1);
#endif
        delay_ms1(200);
        if(!distance_test_yaw(&end_yaw)) {
            end_yaw=NAN;
            if(!record.motion_error) record.motion_error=MOTION_IMU_STALE;
        }
        record.yaw_end_deg=end_yaw;
        if(!distance_test_wheels(after)) record.encoder_valid=0;
        if(record.encoder_valid) {
            for(i=0;i<4;i++)
                wheel[i]=((double)after[i]-before[i])*sign[i]*NAV_POSITION_PULSES_PER_REV/65536.0;
            for(i=0;i<4;i++) record.wheel_pulses[i]=(float)wheel[i];
            record.encoder_forward_mm=(wheel[0]+wheel[1]+wheel[2]+wheel[3])/(4*CAR_Y_PULSES_PER_MM);
            record.encoder_lateral_mm=(wheel[0]-wheel[1]-wheel[2]+wheel[3])/(4*CAR_X_PULSES_PER_MM);
        }
        optical_flow_snapshot(&flow_after);
        {
            float dx=flow_after.world_x_mm-flow_before.world_x_mm;
            float dy=flow_after.world_y_mm-flow_before.world_y_mm;
            float theta=yaw*FLOW_YAW_SIGN*0.01745329252f;
            record.flow_lateral_mm=dx*cosf(theta)+dy*sinf(theta);
            record.flow_forward_mm=-dx*sinf(theta)+dy*cosf(theta);
        }
        record.flow_packets=flow_after.packets-flow_before.packets;
        record.flow_invalid=flow_after.invalid_packets-flow_before.invalid_packets;
        record.flow_crc=flow_after.crc_errors-flow_before.crc_errors;
        record.flow_samples=flow_after.sequence-flow_before.sequence;
        record.flow_quality=flow_after.status;
        record.flow_fresh=flow_sample_fresh(&flow_after,pwm_sample_millis(),FLOW_MAX_AGE_MS);
        PID_flow_test_status(&record.fix_x_mm,&record.fix_y_mm,&record.flow_degraded);
        record.completed=1;
        nav_distance_test_records[index]=record;
        snprintf(text,sizeof(text),"YAW %.1f > %.1f",(double)yaw,(double)end_yaw);
        snprintf(yaw_text,sizeof(yaw_text),"%s",text);
        hmi_set_text("t3",yaw_text);
        if(record.encoder_valid) {
            snprintf(text,sizeof(text),"E F%.0f L%.0f",(double)record.encoder_forward_mm,
                     (double)record.encoder_lateral_mm);
            snprintf(encoder_text,sizeof(encoder_text),"%s",text);
        } else snprintf(encoder_text,sizeof(encoder_text),"ENC NO FEEDBACK");
        hmi_set_text("t2",encoder_text);
        if(FLOW_TEST_MODE) {
            snprintf(yaw_text,sizeof(yaw_text),"%s F%.0f L%.0f",
                record.flow_fresh?"O":"STALE",(double)record.flow_forward_mm,(double)record.flow_lateral_mm);
            hmi_set_text("t3",yaw_text);
            PID_test_log("~FLOWTEST:%u:%u:F%.1f:L%.1f:EF%.1f:EL%.1f:FF%.1f:FL%.1f:FIX%.2f,%.2f:Q%u:N%u:BAD%u:CRC%u:DEG%u\r\n",
                FLOW_TEST_MODE,index+1,(double)record.requested_forward_mm,(double)record.requested_lateral_mm,
                (double)record.encoder_forward_mm,(double)record.encoder_lateral_mm,
                (double)record.flow_forward_mm,(double)record.flow_lateral_mm,
                (double)record.fix_x_mm,(double)record.fix_y_mm,record.flow_quality,
                record.flow_samples,record.flow_invalid,record.flow_crc,record.flow_degraded);
            PID_test_log("~FLOWWHEEL:%u:VALID%u:P%.0f,%.0f,%.0f,%.0f:YAW%.2f,%.2f\r\n",
                index+1,record.encoder_valid,(double)record.wheel_pulses[0],
                (double)record.wheel_pulses[1],(double)record.wheel_pulses[2],
                (double)record.wheel_pulses[3],(double)record.yaw_start_deg,(double)record.yaw_end_deg);
            PID_test_log("~FLOWLINK:H%u:ORE%lu:UART%lu:QUALITY%lu:DT%lu:YAW%lu:US%lu:RAW%ld,%ld\r\n",
                (unsigned)FLOW_HEIGHT_MM,
                (unsigned long)(flow_after.uart_overruns-flow_before.uart_overruns),
                (unsigned long)(flow_after.uart_errors-flow_before.uart_errors),
                (unsigned long)(flow_after.quality_rejects-flow_before.quality_rejects),
                (unsigned long)(flow_after.timing_rejects-flow_before.timing_rejects),
                (unsigned long)(flow_after.yaw_rejects-flow_before.yaw_rejects),
                (unsigned long)(flow_after.integrated_us-flow_before.integrated_us),
                (long)(flow_after.integrated_raw_x-flow_before.integrated_raw_x),
                (long)(flow_after.integrated_raw_y-flow_before.integrated_raw_y));
            optical_flow_diagnostics();
#if !FLOW_RAW_CAPTURE_MODE
            PID_stop_trace_dump(); /* 原始采集时不输出大量轨迹文本，避免占满转发带宽。 */
#endif
            if(FLOW_TEST_MODE==2 && record.flow_degraded) safe_stop(&match_stats,"FLOW DEGRADED");
        }
        if(record.motion_error)
            safe_stop(&match_stats,record.motion_error==MOTION_IMU_STALE ? "TEST IMU STALE":"TEST POS TIMEOUT");
        /* 结果保留在屏幕上，直到下一次发车。 */
    }
    /* Repeat complete results after both measurements, even if capture joined late. */
    for(index=0;index<4;index++) {
        const volatile NavDistanceTestRecord *r=&nav_distance_test_records[index];
        if(r->completed) PID_test_log("~FLOWCAL:%u:F%.1f:L%.1f:EF%.1f:EL%.1f:FF%.2f:FL%.2f:N%u:BAD%u:CRC%u:ERR%u\r\n",
            index+1,(double)r->requested_forward_mm,(double)r->requested_lateral_mm,
            (double)r->encoder_forward_mm,(double)r->encoder_lateral_mm,
            (double)r->flow_forward_mm,(double)r->flow_lateral_mm,
            r->flow_samples,r->flow_invalid,r->flow_crc,r->motion_error);
    }
    safe_stop(&match_stats,"DISTANCE TEST DONE");
}
#endif
#endif

/* INLINE_END nav_distance_test.h */

#endif

#if MOTION_CALIBRATION_MODE
/* 在公共发车握手之后引入，复用屏幕令牌与新鲜IMU/轮位置查询。 */
#include "motion_calibration_runtime.h"
#endif

#if NAV_PRELOADED_PLACE_TEST != 0 && NAV_PRELOADED_PLACE_TEST != 1
#error NAV_PRELOADED_PLACE_TEST_must_be_0_or_1
#endif
#if NAV_PRELOADED_PLACE_TEST && (BASIC_MOTION_ONLY || NAV_RAW_PICK_TEST || NAV_DYNAMIC_QR_TEST || PLACEMENT_CALIBRATION_MODE || MOTION_CALIBRATION_MODE || NAV_POINT_CALIBRATION_MODE || NAV_DISTANCE_TEST_MODE)
#error Preloaded_place_test_requires_normal_route_entry
#endif

void robot_run(void)
{
    robot_init_2026();
#if STATIC_RAW_PICK_DEBUG_MODE
    /* 独立原地入口优先于发车、扫码和全部运动测试。 */
    placement_calibration_run();
    for(;;) delay_ms1(20);
#endif
#if FLOW_RAW_CAPTURE_MODE && !FLOW_RAW_STRAIGHT_TEST && !MOTION_CALIBRATION_MODE
    hmi_show_vision_state("FLOW RAW 1MBAUD");
    while(1) { optical_flow_raw_poll(); }
#endif
    memset(&task_plan, 0, sizeof(task_plan));
    memset(&match_stats, 0, sizeof(match_stats));

#if MOTION_CALIBRATION_MODE
    motion_calibration_run();
    /* 成功结束保留最终FD位置，不用safe_stop的零速命令覆盖停车保持。 */
    for(;;) { optical_flow_raw_poll();delay_ms1(20); }
#endif

#if NAV_DISTANCE_TEST_MODE && !PLACEMENT_CALIBRATION_MODE
    nav_distance_test_run(); /* 仅通过屏幕发车执行距离测试，不运行视觉和机械臂流程。 */
#endif

#if PLACEMENT_CALIBRATION_MODE
    /* 独立放置标定直接进入G协议，不等待路线、发车、扫码或原料区到站。 */
    placement_calibration_run();
#endif

    start_projection_prepare();
    if (wait_route_config(&route_config, 1) == 0)
    {
        safe_stop(&match_stats, "CONFIG ERR");
    }
#if BASIC_MOTION_ONLY
    /* Use the validated screen mission for either start zone and obstacle mask. */
    mypid.integral = 0;
#if NAV_RAW_PICK_TEST
    /* 先验收本次入口，不能扫码失败后沿用上次颜色，也不能进入后续比赛路线。 */
    if (route_config.start_zone != 2) safe_stop(&match_stats, "RAW TEST START 2");
    if (!vision_online) safe_stop(&match_stats, "VISION OFFLINE");
    if (!placement_tray.confirmed) safe_stop(&match_stats, "TRAY POSE UNSET");
#endif
#if NAV_DYNAMIC_QR_TEST
    /* 复用实际出库/连续扫码路线，BASIC_MOTION_ONLY继续屏蔽机械臂和抓放。
     * 不用wait_serial_message('1')：旧接口对扫码无限重试，会把停车后的静态扫码
     * 混入测试。这里只消费行驶请求的异步回包，到站最多等待3秒，不重发请求。
     * 现协议不带采集时间；到站后才收到的结果不能据此证明采集发生于行驶中。 */
    task_plan_ready=0;qr_request_inflight=0;
    if(!vision_online) safe_stop(&match_stats,"VISION OFFLINE");
    hmi_show_vision_state("MOVING QR TEST");
    if(!navigate_start_to_qr(&route_config)) {
        Serial_ClearRxPacket();Serial_SendByte('1');qr_request_inflight=1;
        navigate_qr_to_raw(&route_config);
    }
    {
        unsigned waited;
        for(waited=0;waited<3000;waited+=10) {
            if(Serial_GetRxMessage(SERIAL_MSG_TASK)) {
                if(!parse_task_plan(&task_plan)) safe_stop(&match_stats,"TASK INVALID");
                task_plan_ready=1;break;
            }
            if(Serial_GetRxMessage(SERIAL_MSG_ERROR)) break;
            delay_ms1(10);
        }
    }
    qr_request_inflight=0;
    if(task_plan_ready) {
        hmi_show_task(&task_plan);
        safe_stop(&match_stats,"QR TEST OK");
    }
    safe_stop(&match_stats,"QR TEST NO CODE");
#else
    hmi_show_vision_state("MOTION + VISION");
#if NAV_MOTION_QR_ENABLED
    task_plan_ready=0;qr_request_inflight=0;
#endif
    if (!navigate_start_to_qr(&route_config)) {
#if NAV_MOTION_QR_ENABLED
        Serial_ClearRxPacket();Serial_SendByte('1');qr_request_inflight=1;
#endif
        navigate_qr_to_raw(&route_config);
    }
#if NAV_MOTION_QR_ENABLED
    /* 到站只接收已经启动的扫码结果，不重新扫码、不改路线、不执行抓放。
     * 缺码只显示测试失败，继续完整运动；动态/静态采集时刻以视觉日志区分。 */
    {
        unsigned waited;
        for(waited=0;waited<3000 && !task_plan_ready;waited+=10) {
            if(Serial_GetRxMessage(SERIAL_MSG_TASK)) {
                task_plan_ready=parse_task_plan(&task_plan);break;
            }
            if(Serial_GetRxMessage(SERIAL_MSG_ERROR)) break;
            delay_ms1(10);
        }
        if(task_plan_ready) {hmi_show_task(&task_plan);hmi_show_vision_state("QR OK");}
        else hmi_show_vision_state("QR NO CODE");
        qr_request_inflight=0;
        Serial_SendByte('c'); /* 结束本轮扫码，释放采集队列；不影响三圆相机。 */
    }
#endif
#if NAV_RAW_PICK_TEST
    if (!task_plan_ready) safe_stop(&match_stats, "QR TEST NO CODE");
    hmi_show_vision_state("RAW PICK TEST");
    if (!collect_batch(0, &task_plan, &match_stats))
        safe_stop(&match_stats, "RAW B1 ERR");
    safe_stop(&match_stats, "RAW PICK DONE");
#else
    navigate_raw_to_rough(&route_config);
    navigate_rough_to_temp(&route_config);
    navigate_temp_to_raw(&route_config);
    navigate_raw_to_rough(&route_config);
    navigate_rough_to_temp(&route_config);
    navigate_temp_to_start(&route_config);
    safe_stop(&match_stats, "ROUTE TEST DONE");
#endif /* NAV_RAW_PICK_TEST: 首批结束，不进入粗加工或自动回库。 */
#endif /* NAV_DYNAMIC_QR_TEST */
#else
    if (!vision_online)
    {
        safe_stop(&match_stats, "VISION OFFLINE");
    }

    mypid.integral = 0;

    if (!navigate_start_to_qr(&route_config))
    {
        /* 反向或不符合连续过弯条件时保留扫码路点停车。 */
        Serial_ClearRxPacket();
        Serial_SendByte('1');
        qr_request_inflight = 1;
        hmi_show_stats(&match_stats, "QR SCANNING");
        navigate_qr_to_raw(&route_config);
    }
    if(!task_plan_ready) {
        hmi_show_vision_state("QR SEARCH");
        if (wait_serial_message('1', SERIAL_MSG_TASK, QR_TIMEOUT_MS) == 0)
            safe_stop(&match_stats, "QR TIMEOUT");
        if (parse_task_plan(&task_plan) == 0)
            safe_stop(&match_stats, "TASK INVALID");
        task_plan_ready=1;
    }
    hmi_show_vision_state("QR OK");
    hmi_show_task(&task_plan);
#if NAV_PRELOADED_PLACE_TEST
    /* 只跳过原料抓取，保留观察位伸出/回转及两批完整路线。 */
    Serial_SendByte('c');
    qr_request_inflight=0;
    hmi_show_stats(&match_stats,"PRELOADED PLACE");
    raw_prefetch_first(0);
#else
    raw_request_first(0); /* 保留已在路途中预取的坐标报文。 */
    raw_prefetch_first(0);
    if (collect_batch(0, &task_plan, &match_stats) == 0)
    {
        safe_stop(&match_stats, "RAW B1 ERR");
    }
#endif
#if STATION_HELD_ALIGNMENT_ENABLED
    /* 首件留在车盘，到站三圆定位后才取。 */
#endif
    navigate_raw_to_rough(&route_config);
    if (process_rough(0, &task_plan, &match_stats) == 0)
    {
        safe_stop(&match_stats, "ROUGH B1 ERR");
    }
    navigate_rough_to_temp(&route_config);
    if (place_first_batch(&task_plan, &match_stats) == 0)
    {
        safe_stop(&match_stats, "TEMP B1 ERR");
    }

    navigate_temp_to_raw(&route_config);
#if !NAV_PRELOADED_PLACE_TEST
    if (collect_batch(1, &task_plan, &match_stats) == 0)
    {
        safe_stop(&match_stats, "RAW B2 ERR");
    }
#endif
#if STATION_HELD_ALIGNMENT_ENABLED
    /* 首件留在车盘，到站三圆定位后才取。 */
#endif
    navigate_raw_to_rough(&route_config);
    if (process_rough(1, &task_plan, &match_stats) == 0)
    {
        safe_stop(&match_stats, "ROUGH B2 ERR");
    }
    navigate_rough_to_temp(&route_config);
    if (stack_second_batch(&task_plan, &match_stats) == 0)
    {
        safe_stop(&match_stats, "STACK ERR");
    }
    navigate_temp_to_start(&route_config);
    /* 三页屏幕已移除旧单页的b36隐藏按钮。先写全局统计控件，
     * 再明确打开page2，回库后保留任务码、抓取和放置计数。 */
    hmi_show_stats(&match_stats, "FINISHED");
    hmi_command("page 2");
    safe_stop(&match_stats, "FINISHED");
#endif

    return;
}
int main(void)
{
    robot_run();
    return 0;
}

/* ==================== 硬件初始化、屏幕显示与视觉通信 ==================== */


void TIM5_IRQHandler(void);

static char hmi_display_buffer[100];

void robot_init_2026(void)
{
	delay_init(168);
	board_init();
	LED_Init();
	OLED_Init();
	Timer6_Init();
	PWM_Init();
	uart5_init(FLOW_UART_BAUD);
	uart6_init(9600);
	Serial_Init();
	Swith_Init();
	imu_init();
	PIDInit();
	Key_EXTI_Init();
	hmi_set_text("t0", "  ");
	dianji_move_flag = 1;
	TIM_SetCompare1(TIM3, 0);
	HMI_UnlockRouteConfig();
	Serial_ClearRxPacket();
}

void hmi_set_text(const char *component, const char *text)
{
	char command[128];
	/* 文本可能来自公共缓冲区，发送缓冲区必须独立，避免覆盖。 */
    const char *page="page0";
    /* 三页屏幕的文本控件按全局作用域访问。 */
    if(!strcmp(component,"t35") || !strcmp(component,"t40") ||
       !strcmp(component,"t41") || !strcmp(component,"t42")) page="page2";
    else if(!strcmp(component,"t31") || !strcmp(component,"t32") ||
            !strcmp(component,"t33") || !strcmp(component,"t34")) page="page1";
	snprintf(command, sizeof(command), "%s.%s.txt=\"%s\"", page, component, text);
	HMISends(command);
	HMISendb(0xff);
}

void hmi_show_route_config(const RouteConfig *config)
{
	snprintf(hmi_display_buffer, sizeof(hmi_display_buffer), "S%u B%06X",
		(unsigned int)config->start_zone,
		(unsigned int)config->obstacle_mask);
	hmi_set_text("t3", hmi_display_buffer);
}

void hmi_show_task(const TaskPlan *plan)
{
	char group[4];
	uint8_t i;
	hmi_set_text("t0", plan->raw_code);
	hmi_set_text("t35", plan->raw_code);
	for (i = 0; i < 4; ++i)
	{
		/* 4.8寸任务页面的四组三位大字任务码。 */
		memcpy(group, plan->raw_code + i * 4, 3);
		group[3] = '\0';
		snprintf(hmi_display_buffer, sizeof(hmi_display_buffer), "t%u", (unsigned int)(31 + i));
		hmi_set_text(hmi_display_buffer, group);
	}
	hmi_command("page 1"); /* 运行中保持四组任务码持续显示。 */
}

void hmi_show_stats(const MatchStats *stats, const char *stage)
{
	unsigned int place_total = (unsigned int)stats->rough_place_ok +
		(unsigned int)stats->temp_flat_ok + (unsigned int)stats->stack_ok;
	if (stage != 0) hmi_set_text("t1", stage);
	if (stage != 0) hmi_set_text("t42", stage);
	snprintf(hmi_display_buffer, sizeof(hmi_display_buffer), "G%u R%u F%u S%u",
		(unsigned int)stats->grasp_ok,
		(unsigned int)stats->rough_place_ok,
		(unsigned int)stats->temp_flat_ok,
		(unsigned int)stats->stack_ok);
	hmi_set_text("t2", hmi_display_buffer);
	snprintf(hmi_display_buffer, sizeof(hmi_display_buffer), "%u", (unsigned int)stats->grasp_ok);
	hmi_set_text("t40", hmi_display_buffer);
	snprintf(hmi_display_buffer, sizeof(hmi_display_buffer), "%u", place_total);
	hmi_set_text("t41", hmi_display_buffer);
}

void hmi_show_vision_state(const char *state)
{
	hmi_set_text("t3", state);
}

uint8_t vision_position_valid(void)
{
	uint8_t i;
	for (i = 0; i < 8; i ++)
	{
		if ((Serial_RxPacket[i] < '0') || (Serial_RxPacket[i] > '9')) return 0;
	}
	return 1;
}

void hmi_show_vision_point(const char *tag)
{
	uint16_t x;
	uint16_t y;
	if (!vision_position_valid())
	{
		hmi_show_vision_state("VIS DATA ERR");
		return;
	}
	x = (Serial_RxPacket[0]-'0')*1000U + (Serial_RxPacket[1]-'0')*100U +
		(Serial_RxPacket[2]-'0')*10U + Serial_RxPacket[3]-'0';
	y = (Serial_RxPacket[4]-'0')*1000U + (Serial_RxPacket[5]-'0')*100U +
		(Serial_RxPacket[6]-'0')*10U + Serial_RxPacket[7]-'0';
	snprintf(hmi_display_buffer, sizeof(hmi_display_buffer), "%s %u,%u", tag, (unsigned)x, (unsigned)y);
	hmi_set_text("t3", hmi_display_buffer);
}

uint8_t wait_serial_message(uint8_t command, uint8_t expected_type, uint32_t timeout_ms)
{
	uint32_t waited = 0;
	/* 原料颜色请求持续重试，等待物块转入视野；工位对齐和健康检查仍有时间上限。 */
	uint8_t keep_waiting = (command == '1' || command == 'K' || command == 'B' ||
		command == 'G' || command == 'D' || command == 'T' || command == 'C' || command == 'O' ||
		command == '2' || command == 'a' || command == '3' || command == '4' ||
		command == '5' || command == '6' || command == 'b' || command == 'c' ||
		(command >= 'j' && command <= 'o'));
	if (command == '1' && qr_request_inflight)
        qr_request_inflight = 0; /* 保留扫码到原料区路途中已收到的任务报文。 */
    else if (command == station_prefetched_command)
		station_prefetched_command = 0;
	else
	{
		Serial_ClearRxPacket();
		Serial_SendByte(command);
	}
	while (keep_waiting || waited < timeout_ms)
	{
		if (Serial_GetRxMessage(expected_type) != 0)
		{
			return 1;
		}
		if (Serial_GetRxMessage(SERIAL_MSG_ERROR))
		{
			if(command=='7') Serial_Printf("~STVIS:POSITION:ERROR:%.15s\n",(const char *)Serial_RxPacket);
			hmi_show_vision_state("VIS ERROR");
			return 0;
		}
		delay_ms1(10);
		if (!keep_waiting) waited += 10;
	}
	hmi_show_vision_state("VIS TIMEOUT");
	if(command=='7') Serial_Printf("~STVIS:POSITION:TIMEOUT\n");
	return 0;
}

uint8_t vision_query(uint32_t timeout_ms)
{
	hmi_set_text("t2", "CAM CHECK");
	if (wait_serial_message('h', SERIAL_MSG_STATUS, timeout_ms) &&
		(Serial_RxPacket[0] == 'r') && (Serial_RxPacket[1] == 'e') &&
		(Serial_RxPacket[2] == 'a') && (Serial_RxPacket[3] == 'd') &&
		(Serial_RxPacket[4] == 'y'))
	{
		vision_online = 1;
		hmi_set_text("t2", "CAM READY");
		hmi_show_vision_state("JETSON OK");
		return 1;
	}
	vision_online = 0;
	hmi_set_text("t2", "CAM OFFLINE");
	return 0;
}

uint8_t parse_task_plan(TaskPlan *plan)
{
	uint8_t i;
	uint8_t batch;
	uint8_t color;
	uint8_t slot;
	uint8_t color_seen[7];
	uint8_t slot_seen[4];
	const uint8_t color_index[2][3] = {{0, 1, 2}, {8, 9, 10}};
	const uint8_t slot_index[2][3] = {{4, 5, 6}, {12, 13, 14}};

	if ((Serial_RxPacket[3] != '+') ||
		(Serial_RxPacket[7] != '+') ||
		(Serial_RxPacket[11] != '+'))
	{
		return 0;
	}

	memset(plan, 0, sizeof(*plan));
	for (i = 0; i < 15; i ++)
	{
		plan->raw_code[i] = (char)Serial_RxPacket[i];
	}
	plan->raw_code[15] = '\0';

	for (batch = 0; batch < 2; batch ++)
	{
		memset(color_seen, 0, sizeof(color_seen));
		memset(slot_seen, 0, sizeof(slot_seen));
		for (i = 0; i < 3; i ++)
		{
			color = Serial_RxPacket[color_index[batch][i]] - '0';
			slot = Serial_RxPacket[slot_index[batch][i]] - '0';
			if ((color < 1) || (color > 6) || (slot < 1) || (slot > 3))
			{
				return 0;
			}
			if ((color_seen[color] != 0) || (slot_seen[slot] != 0))
			{
				return 0;
			}
			color_seen[color] = 1;
			slot_seen[slot] = 1;
			plan->color_order[batch][i] = color;
			plan->rough_slot[batch][i] = slot;
			if (batch == 0)
			{
				plan->temp_slot[i] = slot;
				plan->temp_slot_by_color[color] = slot;
			}
		}
	}

	for (i = 0; i < 3; i ++)
	{
		if (plan->temp_slot_by_color[plan->color_order[1][i]] == 0)
		{
			return 0;
		}
	}
	return 1;
}

void TIM5_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM5, TIM_IT_Update) == SET)
	{
		imu_scan(fAcc, fGyro, fAngle);
		TIM_ClearITPendingBit(TIM5, TIM_IT_Update);
		OLED_ShowSignedNum(1,1,fAngle[2],3);
		OLED_ShowChar(1,5,'.');
		OLED_ShowNum(1,6,ABS((fAngle[2]-(int)fAngle[2])*1000),3);
		OLED_ShowSignedNum(2,1,fAngle[2],3);
		OLED_ShowChar(2,5,'.');
		OLED_ShowNum(2,6,ABS((fAngle[2]-(int)fAngle[2])*1000),3);

	}
}

/* ==================== 路线确认、发车与陀螺仪标定 ==================== */


/* INLINE_BEGIN start_heading_prepare.h */
#ifndef START_HEADING_PREPARE_H
#define START_HEADING_PREPARE_H
/* 路线计算后、接受发车前建立道路航向零位；先等按屏幕造成的扰动消失，不重新校准零偏或写闪存。 */
static const char *start_heading_failure="IMU ZERO FAILED";
static uint8_t start_heading_prepare(void)
{
    uint32_t begin=pwm_sample_millis(),seq=0,previous=0,stamp=0,stable_since=begin;
    float yaw=0,last=0;
    car_move(0,0,0);
    hmi_show_stats(&match_stats,"IMU SETTLING");
    while(pwm_sample_millis()-begin<4000U) {
        imu_yaw_sample(&yaw,&seq,&stamp);
        if(seq && seq!=previous && pwm_sample_millis()-stamp<100U && isfinite(yaw)) {
            float delta=yaw-last;
            if(delta>180) delta-=360;
            if(delta< -180) delta+=360;
            if(!previous || fabsf(delta)>0.10f) {
                stable_since=pwm_sample_millis();last=yaw;
            }
            previous=seq;
            if(pwm_sample_millis()-stable_since>=400U) break;
        } else if(pwm_sample_millis()-stamp>=100U) stable_since=pwm_sample_millis();
        delay_ms1(10);
    }
    if(pwm_sample_millis()-begin>=4000U) {
        start_heading_failure=(!seq || pwm_sample_millis()-stamp>=100U) ?
            "IMU DATA STALE":"IMU NOT STILL";
        return 0;
    }
    if(WHT101_ANGLEZCali()!=WIT_HAL_OK) {
        start_heading_failure="IMU ZERO CMD ERR";
        return 0;
    }
    begin=stable_since=pwm_sample_millis();previous=seq;
    hmi_show_stats(&match_stats,"IMU ZERO CHECK");
    while(pwm_sample_millis()-begin<2000U) {
        imu_yaw_sample(&yaw,&seq,&stamp);
        if(seq!=previous && pwm_sample_millis()-stamp<100U && isfinite(yaw)) {
            previous=seq;
            if(fabsf(yaw)>0.5f) stable_since=pwm_sample_millis();
            else if(pwm_sample_millis()-stable_since>=300U) return 1;
        } else if(pwm_sample_millis()-stamp>=100U) stable_since=pwm_sample_millis();
        delay_ms1(10);
    }
    start_heading_failure=(pwm_sample_millis()-stamp>=100U) ?
        "IMU DATA STALE":"IMU ZERO CHECK ERR";
    return 0;
}
#endif

/* INLINE_END start_heading_prepare.h */

void start_projection_prepare(void);
void start_projection_restore(void);

typedef struct
{
    HMI_RoutePacket current;
    uint8_t valid,confirmed,waiting,started,button_up,low_ticks,reply;
    uint16_t nonce,elapsed;
} PrestartState;
typedef struct {
    HMI_RoutePacket request;
    uint16_t ticks;
    uint8_t active,pending,state,error,quality,coverage,result;
} CalibrationBridge;
static char hmi_start_buffer[100];
static uint8_t start_projection_pending;

static uint8_t prestart_receive(PrestartState *s,const HMI_RoutePacket *p);
static uint8_t prestart_tick(PrestartState *s,uint8_t pressed);
static void hmi_prestart_reply(const PrestartState *s);
static uint8_t cal_request(CalibrationBridge *s,const HMI_RoutePacket *p);
static int cal_hex(uint8_t c);
static uint8_t cal_receive(CalibrationBridge *s,const uint8_t *p);
static uint8_t cal_tick(CalibrationBridge *s);
static void hmi_calibration_reply(const CalibrationBridge *s);

static uint8_t prestart_receive(PrestartState *s,const HMI_RoutePacket *p)
{
    if(s->started) return 255;
    if(p->kind==4) return 255; /* 仅停车标定桥处理。 */
    if(p->kind<=1)
    {
        if(p->token!=0) return 255;
        s->current=*p; s->waiting=0; s->elapsed=0;
        nav_mission.valid=0;
        s->valid=(p->start_zone==1 || p->start_zone==2) && !(p->obstacle_mask & ~NAV_MASK_ALL);
        if(p->kind==1 && s->valid)
            s->valid=nav_prepare_mission(p->start_zone,p->obstacle_mask,p->sequence);
        s->confirmed=(p->kind==1 && s->valid);
        s->reply=!s->valid?2:(s->confirmed?1:0);
        return s->reply;
    }
    /* 屏幕发车先验证已确认路线，再请求冻结重发；重复请求不会重复发车。 */
    if(p->kind==3 && s->confirmed && s->valid && nav_mission.valid &&
       nav_mission.sequence==p->sequence && nav_mission.zone==p->start_zone &&
       nav_mission.mask==p->obstacle_mask &&
       p->sequence==s->current.sequence && p->start_zone==s->current.start_zone &&
       p->obstacle_mask==s->current.obstacle_mask && p->token==s->nonce)
    {
        s->waiting=1;s->reply=3;return 3;
    }
    if(p->kind==2 && s->waiting && s->confirmed && s->valid && nav_mission.valid &&
       nav_mission.sequence==p->sequence && nav_mission.zone==p->start_zone &&
       nav_mission.mask==p->obstacle_mask &&
       p->sequence==s->current.sequence && p->start_zone==s->current.start_zone &&
       p->obstacle_mask==s->current.obstacle_mask && p->token==s->nonce)
    {
        s->started=1;s->waiting=0;s->reply=4;return 4;
    }
    return 255;
}
static uint8_t prestart_tick(PrestartState *s,uint8_t pressed)
{
    if(s->started) return 255;
    if(s->waiting && ++s->elapsed>=150)
    {
        s->waiting=0;s->confirmed=0;nav_mission.valid=0;s->reply=5;return 5;
    }
    if(!pressed) {s->button_up=1;s->low_ticks=0;return 255;}
    if(s->low_ticks<3) ++s->low_ticks;
    if(s->low_ticks!=3 || !s->button_up) return 255;
    s->button_up=0;
    if(s->waiting) return 255;
    if(!s->confirmed || !s->valid) {s->reply=s->valid?6:2;return s->reply;}
    /* PC9实体按钮与屏幕按钮共用路线快照及令牌校验。 */
    {
        HMI_RoutePacket request=s->current;
        request.kind=3;
        request.token=s->nonce;
        return prestart_receive(s,&request);
    }
}
/* PRESTART_TEST_END */

void hmi_command(const char *command)
{
    HMISends((char *)command);HMISendb(0xff);
}
void hmi_number(const char *name,uint32_t value)
{
    char command[48];snprintf(command,sizeof(command),"%s=%u",name,(unsigned)value);
    hmi_command(command);
}
static uint8_t hmi_route_reply_valid;
static uint32_t hmi_route_reply_snapshot[6];
static void hmi_prestart_reply(const PrestartState *s)
{
    uint32_t snapshot[6];
    uint8_t i, changed=!hmi_route_reply_valid;
    snapshot[0]=s->current.sequence;
    snapshot[1]=s->current.start_zone;
    snapshot[2]=s->current.obstacle_mask;
    snapshot[3]=s->nonce;
    snapshot[4]=nav_mission.valid?nav_mission.preview:0;
    snapshot[5]=s->reply;
    for(i=0;i<6;i++) if(snapshot[i]!=hmi_route_reply_snapshot[i]) changed=1;
    /* 状态3重复回复发车握手，防止回复丢失后无法继续。 */
    if(!changed && s->reply!=3) return;
    for(i=0;i<6;i++) hmi_route_reply_snapshot[i]=snapshot[i];
    hmi_route_reply_valid=1;
    /* 在当前页回复，不强制重载地图页，避免闪屏。 */
    /* 同时比较序号和完整选择，旧回复不能覆盖新编辑。 */
    hmi_number("ackseq",s->current.sequence);
    hmi_number("ackzone",s->current.start_zone);
    hmi_number("ackmask",s->current.obstacle_mask);
    hmi_number("acknonce",s->nonce);
    hmi_number("ackpath",nav_mission.valid?nav_mission.preview:0);
    hmi_number("ackstate",s->reply);
    hmi_command("click b25,1");
}
/* CAL_BRIDGE_TEST_BEGIN：纯状态机，无摄像头、屏幕、串口或电机I/O。 */

static uint8_t cal_request(CalibrationBridge *s,const HMI_RoutePacket *p)
{
    if(p->kind!=4 || p->token<1 || p->token>9 || p->start_zone<1 ||
       p->start_zone>2 || p->obstacle_mask>6 || s->pending) return 0;
    if(s->request.kind==4 && s->state && p->sequence==s->request.sequence &&
       p->token==s->request.token && p->start_zone==s->request.start_zone &&
       p->obstacle_mask==s->request.obstacle_mask) return 3; /* 重复请求返回已完成结果。 */
    s->request=*p;s->ticks=0;s->error=s->quality=s->coverage=s->result=0;
    if(!s->active && p->token!=1 && p->token!=5)
    {s->state=10;s->error=3;return 2;}
    s->active=1;s->pending=1;return 1;
}
static int cal_hex(uint8_t c)
{
    if(c>='0' && c<='9') return c-'0';
    if(c>='A' && c<='F') return c-'A'+10;
    return -1;
}
static uint8_t cal_receive(CalibrationBridge *s,const uint8_t *p)
{
    const char events[]=" APTWXD789";
    uint16_t sequence=0,quality,coverage;
    uint8_t i,event;
    int digit;
    if(!s->pending || p[14]!=0) return 0;
    for(i=0;i<4;++i) {digit=cal_hex(p[i]);if(digit<0) return 0;sequence=(sequence<<4)|(uint16_t)digit;}
    if(sequence!=s->request.sequence || p[5]!='0'+s->request.start_zone ||
       p[6]!='0'+s->request.obstacle_mask) return 0;
    for(i=7;i<14;++i) if(p[i]<'0' || p[i]>'9') return 0;
    quality=(p[7]-'0')*100+(p[8]-'0')*10+p[9]-'0';
    coverage=(p[10]-'0')*100+(p[11]-'0')*10+p[12]-'0';
    if(quality>100 || coverage>100) return 0;
    event=p[4];
    if(event!='E' && event!=events[s->request.token] && !(s->request.token==1 && event=='L')) return 0;
    if(event!='E' && p[13]>'6') return 0;
    s->pending=0;s->quality=(uint8_t)quality;s->coverage=(uint8_t)coverage;s->result=p[13]-'0';
    s->state=event=='E'?10:(event=='L'?11:(uint8_t)s->request.token);
    s->error=event=='E'?s->result:0;
    if(event=='W' || event=='X') s->active=0;
    return 1;
}
static uint8_t cal_tick(CalibrationBridge *s)
{
    if(s->pending && ++s->ticks>=400)
    {s->pending=0;s->state=10;s->error=10;return 1;}
    return 0;
}
/* CAL_BRIDGE_TEST_END */

static void hmi_calibration_reply(const CalibrationBridge *s)
{
    hmi_number("calack",s->request.sequence);
    hmi_number("calstate",s->state);
    hmi_number("calerror",s->error);
    hmi_number("calquality",s->quality);
    hmi_number("calcover",s->coverage);
    hmi_number("calresult",s->result);
    snprintf(hmi_start_buffer,sizeof(hmi_start_buffer),"Q%u%% C%u%% COLOR%u",
        (unsigned)s->quality,(unsigned)s->coverage,(unsigned)(s->state==10?0:s->result));
    hmi_set_text("t16",hmi_start_buffer);
    hmi_command("click b47,1");
}

/* SCREEN_IMU_IMPL_BEGIN */
static uint8_t screen_imu_hold;
static uint16_t screen_imu_sequence;
static uint8_t screen_imu_seen;

uint8_t screen_imu_handle(const HMI_RoutePacket *packet)
{
    if (packet->kind != 6) return 0;
    if (packet->token == 2) {
        screen_imu_hold = 0;
        hmi_set_text("t1", "IMU EXIT");
        return 1;
    }
    if (packet->token == 3) {
        screen_imu_hold = 1;
        car_move(0, 0, 0);
        hmi_set_text("t1", "IMU READY / CONFIRM");
        return 1;
    }
    if (packet->token != 1) return 1;
    if (screen_imu_seen && packet->sequence == screen_imu_sequence) return 1;
    screen_imu_seen = 1;
    screen_imu_sequence = packet->sequence;
    screen_imu_hold = 1;
    car_move(0, 0, 0);
    hmi_set_text("t1", "IMU KEEP STILL 3S");
    Serial_SendString("~D0 IMU KEEP STILL\n");
    delay_ms1(3000);
    if (WitStartAccCali() != WIT_HAL_OK) {
        hmi_set_text("t1", "IMU START ERR");
        Serial_SendString("~D0 IMU START ERR\n");
        return 1;
    }
    hmi_set_text("t1", "IMU CAL 8S");
    delay_ms1(8000);
    if (WitStopAccCali() != WIT_HAL_OK) {
        hmi_set_text("t1", "IMU SAVE ERR");
        Serial_SendString("~D0 IMU SAVE ERR\n");
        return 1;
    }
    delay_ms1(1000);
    hmi_set_text("t1", "IMU SAVED / EXIT");
    Serial_SendString("~D0 IMU SAVED\n");
    return 1;
}

/* SCREEN_IMU_IMPL_END */

uint8_t wait_route_config(RouteConfig *config, uint8_t allow_physical_start)
{
    PrestartState state;
    HMI_RoutePacket packet;
    uint8_t reply;
    uint16_t heartbeat=0;
    CalibrationBridge calibration;
    uint8_t payload[SERIAL_PAYLOAD_SIZE];
    char calibration_command[16];
    uint16_t reboot_sequence=0;
    uint8_t reboot_requested=0;
#if NAV_TASK_SCAN_ENABLED
	uint16_t vision_heartbeat=0;
#endif
    memset(&state,0,sizeof(state));
    memset(&calibration,0,sizeof(calibration));
    state.current.start_zone=NAV_RAW_PICK_TEST ? 2 : 1;state.valid=1;
#if NAV_TASK_SCAN_ENABLED
	Serial_ClearRxPacket();
	Serial_SendByte('h');
#endif
    while(!state.started)
    {
        if(Serial_GetRxMessage(SERIAL_MSG_CALIBRATION))
        {
            uint8_t i;
            for(i=0;i<SERIAL_PAYLOAD_SIZE;++i) payload[i]=Serial_RxPacket[i];
            if(cal_receive(&calibration,payload)) hmi_calibration_reply(&calibration);
        }
        if(cal_tick(&calibration)) hmi_calibration_reply(&calibration);
#if NAV_TASK_SCAN_ENABLED
		if (Serial_GetRxMessage(SERIAL_MSG_STATUS))
		{
            if(Serial_RxPacket[0]=='r' && Serial_RxPacket[1]=='e' &&
               Serial_RxPacket[2]=='a' && Serial_RxPacket[3]=='d' && Serial_RxPacket[4]=='y')
            {
                vision_online = 1;
                if(!calibration.active) hmi_set_text("t2", "CAM READY");
                hmi_command("tsw b38,1");
                hmi_command("b38.txt=\"重启\"");
                vision_heartbeat = 0;
            }
		}
		else if (Serial_GetRxMessage(SERIAL_MSG_ERROR))
		{
			vision_online = 0;
			hmi_set_text("t2", "CAM ERROR");
		}
#endif
        if(HMI_TakeRoutePacket(&packet))
        {
            /* 屏幕重启后可能重新发送请求，仍需正常确认。 */
            hmi_route_reply_valid=0;
            if (screen_imu_handle(&packet)) continue;

            if(packet.kind==5 && packet.token==1 && !calibration.pending)
            {
                if(!reboot_requested || reboot_sequence!=packet.sequence)
                {
                    reboot_requested=1;reboot_sequence=packet.sequence;
                    memset(&calibration,0,sizeof(calibration));
                    state.confirmed=state.waiting=0;state.low_ticks=state.button_up=0;
                    nav_mission.valid=0;vision_online=0;
                    hmi_command("click b50,1");
                    hmi_set_text("t2", "JETSON REBOOT");
                    hmi_set_text("t3", "RECONFIRM ROUTE");
                    Serial_ClearRxPacket();Serial_SendByte('!');
                }
            }
            else if(packet.kind==4)
            {
                reply=cal_request(&calibration,&packet);
                if(reply==1)
                {
                    state.confirmed=state.waiting=0;state.low_ticks=state.button_up=0;
                    nav_mission.valid=0;
                    snprintf(calibration_command,sizeof(calibration_command),"~%04X%u%u%u\n",
                        (unsigned)packet.sequence,(unsigned)packet.token,
                        (unsigned)packet.start_zone,(unsigned)packet.obstacle_mask);
                    Serial_ClearRxPacket();Serial_SendString(calibration_command);
                }
                else if(reply==2 || reply==3) hmi_calibration_reply(&calibration);
            }
            else if(!calibration.active && !screen_imu_hold)
            {
                calibration.request.kind=0; /* 编辑路线表示退出标定模式。 */
                if((packet.kind==2 || packet.kind==3) && NAV_TASK_SCAN_ENABLED && !vision_online) {
                    hmi_set_text("t2","CAM WAIT");
                    continue;
                }
                reply=prestart_receive(&state,&packet);
                if(reply!=255) {
                    /* 路线计算完成后先等待停稳并清航向零位，再发布就绪状态。 */
                    uint8_t imu_failed=0;
                    if(packet.kind==1 && state.confirmed && !start_heading_prepare()) {
                        state.confirmed=state.valid=nav_mission.valid=0;
                        state.reply=2;
                        imu_failed=1;
                    }
                    hmi_prestart_reply(&state);
                    if(imu_failed) hmi_set_text("t1",start_heading_failure);
                }
            }
            heartbeat=0;
        }
        if(state.started) break;
        reply=(calibration.active || screen_imu_hold)?255:prestart_tick(&state,allow_physical_start && (!NAV_TASK_SCAN_ENABLED || vision_online) && !screen_imu_hold && swith_out()==0);
        if(reply!=255) {hmi_prestart_reply(&state);heartbeat=0;}
        if(++heartbeat>=50)
        {
            if(calibration.request.kind==4 && !calibration.pending) hmi_calibration_reply(&calibration);
            else if(!calibration.active && !screen_imu_hold) hmi_prestart_reply(&state);
            heartbeat=0;
        }
#if NAV_TASK_SCAN_ENABLED
        if (!calibration.active && ++vision_heartbeat >= 250)
		{
			Serial_ClearRxPacket();
			Serial_SendByte('h');
			vision_heartbeat = 0;
		}
#endif
        LED_Toggle2();delay_ms1(20);
    }
    HMI_LockRouteConfig();
    config->start_zone=state.current.start_zone;
    config->obstacle_mask=state.current.obstacle_mask;
    config->locked=1;
    hmi_show_route_config(config);
    hmi_show_stats(&match_stats,"STARTING");
    return 1;
}



/* 前台异步序列：收回完成后才转臂，不阻塞底盘运动。 */
static float nav_arm_pending_yaw;
static uint8_t nav_arm_yaw_pending;
static uint8_t nav_arm_departure_overlap;
static uint8_t nav_arm_home_push_pending;
static uint8_t nav_arm_raw_push_pending,nav_arm_raw_push_road_allowed;
static int nav_arm_poll_retracted(void)
{
    if(!nav_arm_yaw_pending) {
        if(nav_arm_raw_push_pending) {
            /* 只在最后直线且后面无需再改变车身航向时前推；
             * 回转完成、旧轴动作结束后一次下发完整观察位，不阻塞底盘。 */
            if(!nav_arm_raw_push_road_allowed || !PID_arrival_push_ready() ||
               !yuantai_motion_done() || !arm_axes_motion_done()) return 0;
            move_all1(DYNAMIC_GRASP_ENABLED ? RAW_PICK_OBSERVE_PUSH_MM:(float)RAW_DEBUG_READY_PUSH_MM,
                      ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,
                      DYNAMIC_GRASP_ENABLED ? RAW_PICK_OBSERVE_YAW_DEG:ARM_FORWARD_YAW_DEG,13);
            nav_arm_raw_push_pending=0;
            return 1;
        }
        if(!nav_arm_home_push_pending) return 1;
        /* 回库转臂完成后，在底盘前台继续发起前推，不等待滑台到位。 */
        if(!yuantai_motion_done()) return 0;
        move_all1(START_PROJECTION_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,
                  ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,ARM_HOME_YAW_DEG,13);
        nav_arm_home_push_pending=0;
        return 1;
    }
    if(!nav_arm_departure_overlap && !PID_arrival_straight_ready()) return 0;
    if(!arm_axes_motion_done() || arm_push_command_position()>ARM_RETRACT_PUSH_MM+0.1f ||
       arm_lift_command_position()>0.1f) return 0;
    set_yuantai_rate(nav_arm_pending_yaw,ARM_PREPARATION_RATE_DEG_S);
    nav_arm_yaw_pending=0;
    nav_arm_departure_overlap=0;
    return (nav_arm_home_push_pending || nav_arm_raw_push_pending) ? 0:1;
}
static void nav_arm_queue_retracted_yaw(float yaw, uint8_t departure_overlap)
{
    nav_arm_pending_yaw=yaw;nav_arm_yaw_pending=1;
    /* 出库直接并行，其他道路仍检查直线窗口；先收滑台再转臂的顺序保留。 */
    nav_arm_departure_overlap=departure_overlap;
    PID_set_prepare_poll(nav_arm_poll_retracted);
    nav_arm_poll_retracted();
}

void start_projection_prepare(void)
{
#if START_PROJECTION_ACTIVE
    hmi_show_stats(&match_stats, "START POSE");
    delay_ms1(START_PROJECTION_PUSH_DELAY_MS);
    move_all(START_PROJECTION_PUSH_MM, ARM_PUSH_SPEED_RPM, 200,
             0, ARM_LIFT_SPEED_RPM, ARM_LIFT_TRANSFER_ACCEL, START_PROJECTION_YAW_DEG, 13);
    start_projection_pending = 1;
#endif
}

void start_projection_restore(void)
{
    if (!start_projection_pending) return;
    /* 底盘启动后异步张开，不在上电等待期间提前开爪。 */
    grip_open_start();
#if NAV_ARM_PREPARATION_ACTIVE
    /* 此回调由底盘启动后调用：收回和行驶并行，收完再旋转。 */
    move_all1(ARM_RETRACT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,
              ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,arm_yaw_estimated_deg(),13);
    set_wukuaipingtai_Angle(NAV_TRAY_READY_ANGLE_DEG,500);
    nav_arm_queue_retracted_yaw(ARM_TRAY_YAW_DEG,1);
    start_projection_pending = 0;
    return;
#endif
    /* 保持收拢角先收滑台，再转回原位；升降始终为0，不重新定义轴零点。 */
    move_all(0, ARM_PUSH_SPEED_RPM, 200, 0, ARM_LIFT_SPEED_RPM, ARM_LIFT_TRANSFER_ACCEL,
             START_PROJECTION_YAW_DEG, 13);
    /* 滑台已收回，转盘与机械臂同时恢复原位。 */
    /* 当前空载准备模式恢复后仍为0度，不能退回旧的60度。 */
    set_wukuaipingtai_Angle(NAV_ARM_PREPARATION_ACTIVE ? TRAY_TRAVEL_ANGLE_DEG :
                          TRAY_LEGACY_BOOT_ANGLE_DEG, 300);
    move_all(0, ARM_PUSH_SPEED_RPM, 200, 0, ARM_LIFT_SPEED_RPM, ARM_LIFT_TRANSFER_ACCEL,
             ARM_LEGACY_BOOT_YAW_DEG, 13);
    while (!wukuaipingtai_motion_done()) delay_ms1(2);
    start_projection_pending = 0;
}

/* ==================== 道路导航与工位对正 ==================== */


/* INLINE_BEGIN raw_color_first.h */
#ifndef RAW_COLOR_FIRST_H
#define RAW_COLOR_FIRST_H
#include <stdint.h>

/* 颜色c使用第c−1位；车上槽位跟随任务码，不跟随夹取先后。 */
typedef struct {
    uint8_t wanted[3];
    uint8_t loaded[3];
    uint8_t remaining;
} RawTrayInventory;

static uint8_t raw_colour_bit(uint8_t colour)
{ return colour >= 1 && colour <= 6 ? (uint8_t)(1U << (colour-1)) : 0; }

static uint8_t raw_colour_mask(const uint8_t colours[3])
{ return raw_colour_bit(colours[0]) | raw_colour_bit(colours[1]) | raw_colour_bit(colours[2]); }

static void raw_tray_begin(RawTrayInventory *tray,const uint8_t colours[3])
{
    uint8_t i;
    for(i=0;i<3;++i) {tray->wanted[i]=colours[i];tray->loaded[i]=0;}
    tray->remaining=raw_colour_mask(colours);
}

static uint8_t raw_tray_destination(const RawTrayInventory *tray,uint8_t colour)
{
    uint8_t i;
    if(!(tray->remaining & raw_colour_bit(colour))) return 0;
    for(i=0;i<3;++i) if(tray->wanted[i]==colour && !tray->loaded[i]) return i+1;
    return 0;
}

/* 物块已松开放到车上后才提交槽位记录。 */
static uint8_t raw_tray_commit(RawTrayInventory *tray,uint8_t colour)
{
    uint8_t slot=raw_tray_destination(tray,colour);
    if(!slot) return 0;
    tray->loaded[slot-1]=colour;
    tray->remaining &= (uint8_t)~raw_colour_bit(colour);
    return 1;
}

/* 无状态请求：&HH换行携带全部待取颜色位图；Jetson重启后无需恢复先前取料记录。 */
static void raw_pending_request(uint8_t mask)
{
    static const char hex[]="0123456789ABCDEF";
    Serial_SendByte('&');
    Serial_SendByte((uint8_t)hex[(mask>>4)&15]);
    Serial_SendByte((uint8_t)hex[mask&15]);
    Serial_SendByte('\n');
}
#endif

/* INLINE_END raw_color_first.h */

static float nav_road_direction(void);
static uint8_t station_acquire_position(uint8_t coarse_command,uint8_t *position_ready);

static char hmi_navigation_buffer[100];

/* 将当前粗定位或精定位报文解码为局部偏移。 */
static void station_decode_offset(uint8_t fine, float *x, float *y)
{
    int u=(Serial_RxPacket[0]-'0')*1000+(Serial_RxPacket[1]-'0')*100+(Serial_RxPacket[2]-'0')*10+Serial_RxPacket[3]-'0';
    int v=(Serial_RxPacket[4]-'0')*1000+(Serial_RxPacket[5]-'0')*100+(Serial_RxPacket[6]-'0')*10+Serial_RxPacket[7]-'0';
    /* D握手后的2B报文直接传0.1mm，避免虚拟像素量化触发多余修正。 */
    if(Serial_RxPacket[8]=='2' && Serial_RxPacket[9]=='B') {
        *x=(u-5000)*0.1f; *y=(v-5000)*0.1f; return;
    }
    if(fine) { *x=u-955;
    *y=v-519;
    return; }
    *x=(u-316)*1.1805555;
    *y=(v-238)*1.1805555;
    if(Serial_RxPacket[8]=='1') *x+=150;
    if(Serial_RxPacket[8]=='3') *x-=150;
}
#define STATION_HEADING_TOLERANCE_DEG NAV_STATION_HEADING_TOLERANCE_DEG
#define STATION_COARSE_TOLERANCE_MM 5.0f
#define STATION_FINE_TOLERANCE_MM 3.0f
#define STATION_COARSE_STEP_MM 80.0f
#define STATION_FINE_STEP_MM 60.0f
#define STATION_FINE_RETRY_STEP_MM 20.0f
#define STATION_FINE_RETRY_TOTAL_MM 80.0f
#define STATION_FINE_RETRY_MAX 6
#define STATION_PAIR_SEARCH_MAX 3
#define STATION_PAIR_SEARCH_STEP_MM 80.0f

/* INLINE_BEGIN station_fine_geometry.h */
#ifndef STATION_FINE_GEOMETRY_H
#define STATION_FINE_GEOMETRY_H

/* 精定位1920×1080是原始3264×2464裁剪图；通过共用的640×480全幅视图换算像素位移，再使用粗定位毫米比例。 */
#define STATION_COARSE_MM_PER_PIXEL 1.1805555f
#define STATION_FINE_X_MM_PER_PIXEL (STATION_COARSE_MM_PER_PIXEL * 636.0f / 3264.0f)
#define STATION_FINE_Y_MM_PER_PIXEL (STATION_COARSE_MM_PER_PIXEL * 480.0f / 2464.0f)

static float station_fine_x_mm(float pixel_error)
{
    return pixel_error * STATION_FINE_X_MM_PER_PIXEL;
}

static float station_fine_y_mm(float pixel_error)
{
    return pixel_error * STATION_FINE_Y_MM_PER_PIXEL;
}

#endif

/* INLINE_END station_fine_geometry.h */


/* INLINE_BEGIN station_one_pass.h */
#ifndef STATION_ONE_PASS_H
#define STATION_ONE_PASS_H

#include <math.h>

/* 首次粗移使用保守增益；精移根据本轮粗移前后图像估计实际位移倍率。 */
#define STATION_INITIAL_MOTION_GAIN 1.7f

static float station_one_pass_limit(float value, float maximum)
{
    if (value > maximum) return maximum;
    if (value < -maximum) return -maximum;
    return value;
}

static float station_one_pass_command(float error_mm, float gain,
                                      float tolerance_mm, float limit_mm)
{
    if (fabsf(error_mm) <= tolerance_mm) return 0.0f;
    return station_one_pass_limit(error_mm / gain, limit_mm);
}

/* 小于10mm的试探不更新增益；较大且合理的读数只向实测倍率更新一半，异常读数触发重试。 */
static float station_one_pass_gain(float before_mm, float after_mm,
                                   float command_mm)
{
    float gain;
    if (fabsf(command_mm) < 10.0f) return STATION_INITIAL_MOTION_GAIN;
    gain = (before_mm - after_mm) / command_mm;
    if (gain < 0.35f || gain > 3.0f || gain != gain) return 0.0f;
    return 0.5f * STATION_INITIAL_MOTION_GAIN + 0.5f * gain;
}

#endif

/* INLINE_END station_one_pass.h */


static uint8_t nav_edge_index(uint8_t a,uint8_t b);
static uint8_t nav_edge_open(uint32_t mask,uint8_t a,uint8_t b);
static void nav_floyd(uint32_t mask);
static uint8_t nav_extract(uint8_t from,uint8_t to,NavLeg *leg);
static const NavLeg *nav_cached_leg(uint8_t zone,uint32_t mask,uint8_t from,uint8_t to);
static uint8_t nav_raw_longitudinal_leg(const NavLeg *leg,Station from,Station to);
static float nav_raw_longitudinal_extra(Station from,Station to);
static void nav_road_delta(const NavLeg *leg,uint8_t index,uint8_t shorten,
                           float extra,float *dx,float *dy);
static void nav_require_motion(void);
static void nav_world_translate(float x,float y,int speed);
static void nav_path_axes(float x,float y,uint8_t keep_station_heading,
                          float *forward,float *lateral);
static void nav_start_diagonal(float x,float y);
static void nav_compensate_raw_arrival(Station target,float *dx,float *dy);
static uint8_t nav_outer_leg_reversed(const RouteConfig *config,Station from,Station to);
static float nav_leg_heading(const NavLeg *leg,uint8_t finish);
static void nav_undo_node_trim(void);
static void nav_apply_node_trim(uint8_t node);
static uint8_t nav_turn_checked(float yaw);
static void nav_turn(float yaw);
static float station_heading_error(float measured);
static uint8_t station_heading_ready_limit(float tolerance);
static uint8_t station_heading_ready(void);
static float station_step(float error, float limit);
static uint8_t nav_camera_adjust(float x, float y, int speed);
static void nav_leave_station(void);
static float nav_raw_lateral_extra(uint8_t zone,Station from,Station target,uint8_t visits)
{
    if(!NAV_RAW_ROUTE_COMP_ENABLED || !NAV_RAW_LATERAL_COMP_ENABLED || target!=ST_RAW) return 0;
    if(from==ST_TEMP) return NAV_TEMP_TO_RAW_LATERAL_EXTRA_MM;
    if(visits!=0) return 0;
    if(zone==1) return NAV_START1_FIRST_RAW_LATERAL_EXTRA_MM;
    return zone==2 ? NAV_FIRST_RAW_LATERAL_EXTRA_MM:0;
}

static void nav_prepare_arrival(void);
static void nav_step_checkpoint(const char *stage,unsigned node);




static void nav_go_path(const RouteConfig *config, Station target,
                        uint8_t target_node, const NavLeg *joined,
                        uint8_t consumed_legs,uint8_t start_connector);
static void nav_go(const RouteConfig *config, Station target, uint8_t target_node);
static uint8_t nav_join_qr_route(const RouteConfig *config, NavLeg *joined);

/* 九节点地图及最短路规划；规划临时数据由本模块保存。 */

static const NavPoint nav_points[9] = NAV_POINT_INITIALIZER;
/* 障碍位0～8为路口，9～20为道路中点。 */
static const uint8_t nav_edges[12][2] = {
    {0,1},{1,2},{3,4},{4,5},{6,7},{7,8},
    {0,3},{1,4},{2,5},{3,6},{4,7},{5,8}
};

NavMission nav_mission;
/* 临时数组使用静态内存，避免占用嵌入式小栈。 */
static uint16_t nav_dist[9][9];
static uint8_t nav_next[9][9];

#include "outer_right_arm_route.h"

static uint16_t nav_leg_distance(const NavLeg *leg)
{
    uint8_t i;
    uint32_t total=0;
    for(i=1;i<leg->count;++i) {
        int dx=nav_points[leg->nodes[i]].x-nav_points[leg->nodes[i-1]].x;
        int dy=nav_points[leg->nodes[i]].y-nav_points[leg->nodes[i-1]].y;
        total+=(uint32_t)(dx<0?-dx:dx)+(uint32_t)(dy<0?-dy:dy);
    }
    return total>NAV_INF ? NAV_INF:(uint16_t)total;
}

static uint8_t nav_edge_index(uint8_t a,uint8_t b)
{
    uint8_t i;
    for(i=0;i<NAV_EDGE_COUNT;++i)
        if((nav_edges[i][0]==a && nav_edges[i][1]==b) ||
           (nav_edges[i][0]==b && nav_edges[i][1]==a)) return i;
    return 0xFF;
}
static uint8_t nav_edge_open(uint32_t mask,uint8_t a,uint8_t b)
{
    uint8_t edge=nav_edge_index(a,b);
    if(a>=9 || b>=9 || edge>=12) return 0;
    return !(mask & ((1UL<<a)|(1UL<<b)|(1UL<<(9+edge))));
}
static void nav_floyd(uint32_t mask)
{
    uint8_t i,j,k;
    for(i=0;i<9;++i) for(j=0;j<9;++j)
    {
        nav_dist[i][j]=NAV_INF;nav_next[i][j]=0xFF;
        if(mask & ((1UL<<i)|(1UL<<j))) continue;
        if(i==j) {nav_dist[i][j]=0;nav_next[i][j]=j;}
        else if(nav_edge_open(mask,i,j))
        {
            int dx=nav_points[i].x-nav_points[j].x;
            int dy=nav_points[i].y-nav_points[j].y;
            nav_dist[i][j]=(uint16_t)((dx<0?-dx:dx)+(dy<0?-dy:dy));
            nav_next[i][j]=j;
        }
    }
    for(k=0;k<9;++k) for(i=0;i<9;++i) for(j=0;j<9;++j)
        if(nav_dist[i][k]!=NAV_INF && nav_dist[k][j]!=NAV_INF &&
           (uint32_t)nav_dist[i][k]+nav_dist[k][j]<nav_dist[i][j])
        {
            nav_dist[i][j]=nav_dist[i][k]+nav_dist[k][j];
            nav_next[i][j]=nav_next[i][k];
        }
}
static uint8_t nav_extract(uint8_t from,uint8_t to,NavLeg *leg)
{
    uint8_t next;
    if(!leg || from>=9 || to>=9 || nav_dist[from][to]==NAV_INF) return 0;
    leg->count=0;leg->nodes[leg->count++]=from;
    while(from!=to)
    {
        if(leg->count>=9) return 0;
        next=nav_next[from][to];if(next>=9 || next==from) return 0;
        leg->nodes[leg->count++]=next;from=next;
    }
    return 1;
}
#include "nav_heading_planner.h"

uint8_t nav_prepare_mission(uint8_t zone,uint32_t mask,uint16_t sequence)
{
    const uint8_t stops[7]={5,1,7,3,1,7,3};
    uint8_t i,j,from,to,edge;
    nav_mission.valid=0;nav_mission.cursor=0;
    nav_mission.preview=0;nav_mission.total_mm=0;
    if((zone!=1 && zone!=2) || (mask & ~NAV_MASK_ALL) ||
       (NAV_ROUTE_STEP_TEST && BASIC_MOTION_ONLY && mask!=0)) return 0;
    nav_floyd(mask);
    from=zone==1?2:8;
    for(i=0;i<NAV_LEG_COUNT;++i)
    {
        to=i<7?stops[i]:(zone==1?2:8);
        if(nav_outer_right_arm_active(zone,mask)) {
            NavLeg *leg=&nav_mission.legs[i];
            leg->count=nav_outer_zone2_count[i];
            for(j=0;j<leg->count;++j) leg->nodes[j]=nav_outer_zone2_nodes[i][j];
            if(zone==1 && i==0) leg->nodes[0]=2;
            if(zone==1 && i==7) {
                leg->nodes[0]=3;leg->nodes[1]=0;leg->nodes[2]=1;leg->nodes[3]=2;
            }
            for(j=0;j<leg->count;j++) {
                if(mask & (1UL<<leg->nodes[j])) return 0;
                if(j && !nav_edge_open(mask,leg->nodes[j-1],leg->nodes[j]))return 0;
            }
            if(leg->nodes[0]!=from || leg->nodes[leg->count-1]!=to) return 0;
        } else if(!nav_extract(from,to,&nav_mission.legs[i])) return 0;
        /* 已验证路线作为基线，无障碍时也搜索更快的可执行候选。
         * 没有更优解就沿用原路线和方向；采用新解时不能覆盖其分段方向。 */
        nav_plan_optimize(zone,mask,i,&nav_mission.legs[i]);
        if(nav_outer_right_arm_active(zone,mask) && !nav_heading_choice[i].facing) {
            nav_heading_choice[i].facing=0;
            nav_heading_choice[i].reverse=(i==3 || i==4 || i==6 || (zone==1 && (i==0 || i==7)));
        }
        nav_mission.total_mm+=nav_leg_distance(&nav_mission.legs[i]);
        for(j=0;j<nav_mission.legs[i].count;++j)
        {
            uint8_t node=nav_mission.legs[i].nodes[j];
            nav_mission.preview |= 1UL<<node;
            if(j)
            {
                edge=nav_edge_index(nav_mission.legs[i].nodes[j-1],node);
                nav_mission.preview |= 1UL<<(9+edge);
            }
        }
        from=to;
    }
    nav_mission.mask=mask;nav_mission.zone=zone;
    nav_mission.sequence=sequence;nav_mission.valid=1;
    return 1;
}
static const NavLeg *nav_cached_leg(uint8_t zone,uint32_t mask,uint8_t from,uint8_t to)
{
    const NavLeg *leg;
    if(!nav_mission.valid || nav_mission.zone!=zone || nav_mission.mask!=mask ||
       nav_mission.cursor>=NAV_LEG_COUNT) return 0;
    leg=&nav_mission.legs[nav_mission.cursor];
    if(!leg->count || leg->nodes[0]!=from || leg->nodes[leg->count-1]!=to) return 0;
    return leg;
}
/* ROUTE_GRAPH_TEST_END */

/* PRESTART_TEST_BEGIN：纯发车状态机，无运动或屏幕I/O；回报码0已编辑、1就绪、2无路线、3冻结请求、4发车确认、5超时、6需确认、255无回复。 */

/* 底盘导航、旋转和工位到站；规划临时数据由本模块保存。 */
/* 实车标定开关：地图路径可算出不代表实车已验证；需确认方向、航向、起点偏移、对位及车身扫过范围。 */
/* 地图标定开关在robot_config.h设置。 */
static const NavPoint nav_node_trims[9] = NAV_TRIM_INITIALIZER;
static const NavPoint nav_start_points[2] = NAV_START_INITIALIZER;
static const NavPoint nav_start_entries[2] = NAV_START_ENTRY_INITIALIZER;
static const float nav_station_yaw[5] = NAV_STATION_YAW_INITIALIZER;
static const float nav_dock_mm[5] = NAV_DOCK_INITIALIZER;
static uint8_t nav_current_node = 2;
static float nav_camera_x = 0, nav_camera_y = 0;
/* 原料作业点独立于道路N2；避免作业点变化牵动已标定道路。 */
static uint8_t nav_raw_task_offset_active = 0;
static float nav_raw_arrival_extra_x(const RouteConfig *config)
{
    /* 仅修正运动指令，不返回或改写名义定位点。负X为本次进站方向。 */
    if(current_station!=ST_START && current_station!=ST_QR) return 0.0f;
    return config->start_zone==1 ? NAV_START1_RAW_ARRIVAL_EXTRA_X_MM
                                : NAV_START2_RAW_ARRIVAL_EXTRA_X_MM;
}
/* 第二批从暂存回原料区，按发车点选盘沿远近修正。
 * 返回地图Y位移；到站状态更新前取值，后续不修改名义节点。 */
static float nav_raw_return_extra_y(const RouteConfig *config,Station from,Station to)
{
    if(NAV_POINT_CALIBRATION_MODE || MOTION_CALIBRATION_MODE ||
       from!=ST_TEMP || to!=ST_RAW) return 0.0f;
    return config->start_zone==1 ? NAV_START1_RAW_RETURN_EXTRA_Y_MM
                                : NAV_START2_RAW_RETURN_EXTRA_Y_MM;
}
static float nav_heading_target = 0; /* 平移时保持最近一次nav_turn的目标角度。 */
/* 道路向量始终用地图坐标，只在底盘输出时反向。 */
static uint8_t nav_road_reversed = 0;
/* 地图X/Y只在输出边界转换一次；暂存反向离站仍沿相同道路。 */

static float nav_trim_x = 0, nav_trim_y = 0;

void nav_set_heading_reference(float heading_deg)
{
    nav_heading_target = heading_deg;
}

static float station_heading_error(float measured);
static uint8_t station_heading_ready(void);
static uint8_t station_heading_ready_limit(float tolerance);

/* NAV_TEMP_RAW_DISTANCE_BEGIN */
static uint8_t nav_raw_longitudinal_leg(const NavLeg *leg,Station from,Station to)
{
    uint8_t index;
    if(NAV_POINT_CALIBRATION_MODE) return 0;
    if(from==ST_RAW && to==ST_ROUGH) {
        /* 缩短只作用于进入粗加工的最后纵向道路段。 */
        for(index=leg->count-1;index>0;--index)
            if(nav_points[leg->nodes[index]].y!=nav_points[leg->nodes[index-1]].y)
                return index;
        return 0;
    }
    if(to!=ST_RAW) return 0;
    /* N5→N2段始终应用首次到原料区补偿，不依赖之前走哪条路线。 */
    for(index=1;index<leg->count;++index)
        if(leg->nodes[index-1]==4 && leg->nodes[index]==1) return index;
    /* 绕障时也只修正一段纵向距离。 */
    for(index=leg->count-1;index>0;--index)
        if(nav_points[leg->nodes[index]].y!=nav_points[leg->nodes[index-1]].y)
            return index;
    return 0;
}

static float nav_raw_longitudinal_extra(Station from,Station to)
{
    if(NAV_POINT_CALIBRATION_MODE) return 0.0f;
    if(from==ST_RAW && to==ST_ROUGH) return NAV_RAW_TO_ROUGH_SHORTEN_MM;
    if(!NAV_RAW_ROUTE_COMP_ENABLED) return 0.0f;
    if(to!=ST_RAW) return 0.0f;
    if(from==ST_TEMP) return -NAV_TEMP_TO_RAW_SHORTEN_MM;
    return NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM;
}

static void nav_road_delta(const NavLeg *leg,uint8_t index,uint8_t shorten,
                           float extra,float *dx,float *dy)
{
    *dx=nav_points[leg->nodes[index]].x-nav_points[leg->nodes[index-1]].x;
    *dy=nav_points[leg->nodes[index]].y-nav_points[leg->nodes[index-1]].y;
    if(index==shorten && *dy!=0.0f) {
        /* 正补偿固定指向从路口到原料区，不跟随绕行道路的任意方向。 */
        float toward_raw=nav_points[1].y-nav_points[4].y;
        float corrected=*dy+(toward_raw<0.0f ? -extra:extra);
        if(corrected * *dy<=0.0f) safe_stop(&match_stats,"NAV DIST ERR");
        *dy=corrected;
    }
}
/* NAV_TEMP_RAW_DISTANCE_END */

static void nav_require_motion(void)
{
    unsigned error=PID_motion_error();
    if(error!=MOTION_OK)
        safe_stop(&match_stats,
            error==MOTION_IMU_STALE ? "NAV IMU STALE":
            error==MOTION_POSITION_FEEDBACK ? "NAV POS NO FB":"NAV POS TIMEOUT");
}

/* 将世界坐标位移转换为当前车身的前进/右移量；支持外圈转弯后的任意90°航向。 */
static void nav_road_axes(float x,float y,float *forward,float *lateral)
{
    nav_world_to_body(x,y,nav_heading_target,NAV_WORLD_X_SIGN,NAV_WORLD_Y_SIGN,
                      forward,lateral);
}

static void nav_world_translate(float x,float y,int speed)
{
    float forward,lateral;
    if(x!=0) {
        nav_road_axes(x,0,&forward,&lateral);
        PID_car_move_distance(forward,lateral,nav_heading_target,speed);
        nav_require_motion();
    }
    if(y!=0) {
        nav_road_axes(0,y,&forward,&lateral);
        PID_car_move_distance(forward,lateral,nav_heading_target,speed);
        nav_require_motion();
    }
}

/* Convert a map vector into path forward/lateral coordinates.  Ordinary and
 * tangent-facing routes use the historical heading-0 map frame; the center
 * crossing keeps the raw-station heading so N2->N5->N8 is a pure strafe. */
static void nav_path_axes(float x,float y,uint8_t keep_station_heading,
                          float *forward,float *lateral)
{
    float direction=nav_road_direction();
    if(keep_station_heading) {
        nav_world_to_body(direction*x,direction*y,nav_heading_target,
                          NAV_WORLD_X_SIGN,NAV_WORLD_Y_SIGN,forward,lateral);
    } else {
        *forward=-direction*NAV_WORLD_Y_SIGN*y;
        *lateral=-direction*NAV_WORLD_X_SIGN*x;
    }
}

static void nav_start_diagonal(float x,float y)
{
    float forward,lateral;
    /* 发车中心与道路节点间用一次双轴同步移动；航向PID持续工作，缓启停通过积分保留行程。 */
    nav_road_axes(x,y,&forward,&lateral);
    if(x!=0 || y!=0)
        PID_car_move_distance(forward,lateral,nav_heading_target,NAV_START_SPEED);
    nav_require_motion();
}

static void nav_compensate_raw_arrival(Station target,float *dx,float *dy)
{
    float length=sqrtf(*dx * *dx + *dy * *dy);
    if(NAV_POINT_CALIBRATION_MODE || !NAV_RAW_ROUTE_COMP_ENABLED || target!=ST_RAW || length<0.01f) return;
    /* 障碍改变路线也保留最后接近方向；这是距离补偿，不新增停车或车身转向。 */
    *dx+=NAV_RAW_APPROACH_EXTRA_MM * *dx / length;
    *dy+=NAV_RAW_APPROACH_EXTRA_MM * *dy / length;
}

static void nav_undo_node_trim(void)
{
    nav_world_translate(-nav_trim_x,-nav_trim_y,NAV_TRIM_SPEED);
    nav_trim_x=nav_trim_y=0;
}

static void nav_apply_node_trim(uint8_t node)
{
    nav_trim_x=nav_node_trims[node].x;nav_trim_y=nav_node_trims[node].y;
    nav_world_translate(nav_trim_x,nav_trim_y,NAV_TRIM_SPEED);
}

static uint8_t nav_turn_checked(float yaw)
{
    float turn_delta = yaw - nav_heading_target;
    float error;
    float tolerance = fabsf(yaw)<0.5f ? NAV_ROAD_HEADING_TOLERANCE_DEG :
                                      STATION_HEADING_TOLERANCE_DEG;
    uint8_t long_turn;
    char diagnostic[32];
    if (turn_delta > 180.0f) turn_delta -= 360.0f;
    else if (turn_delta < -180.0f) turn_delta += 360.0f;
    nav_heading_target = yaw;
    /* 目标角重复不代表实测航向仍正确；跳过离站修正前须检查IMU。 */
    imu_scan(fAcc, fGyro, fAngle);
    if (fAngle[2] != fAngle[2] || fabsf(fAngle[2])>360.0f)
    { Serial_SendString("~WARN:TURN IMU INVALID:SKIP CONTINUE\n"); return 1; }
    error=station_heading_error(fAngle[2]);
    if (turn_delta > -0.5f && turn_delta < 0.5f) {
        if(fabsf(error)<=fminf(tolerance,NAV_TURN_CONTROL_DEADBAND_DEG)) return 1;
        turn_delta=error;
    }
    /* 168°～180°的近半圈转向统一使用半圈控制参数，两次到站均适用。 */
    /* 带帧诊断仅供Jetson日志记录，不当作动作指令。 */
    snprintf(diagnostic,sizeof(diagnostic),"~TURN:%d:%d\n",
             (int)yaw,(int)fAngle[2]);
    Serial_SendString(diagnostic);
    long_turn = fabsf(turn_delta) >= 150.0f;
    mypid.integral = 0;
    if (long_turn)
    {
        /* 首个IMU采样前指定半圈旋转方向，避免±180°跨界符号不确定。 */
        mypid.error = turn_delta >= 0.0f ?
            (turn_delta < 170.0f ? 170.0f : turn_delta) :
            (turn_delta > -170.0f ? -170.0f : turn_delta);
        mypid.lastError = mypid.error;
        PID_move(0, 0, 0, 2000, yaw, 5);
    }
    else
    {
        /* 旋转开始前用新航向误差初始化微分，避免继承平移误差造成输出突跳。 */
        mypid.error = error;
        mypid.lastError = error;
        PID_move(0, 0, 0, 2000, yaw, 0);
    }
    if(PID_motion_feedback_degraded()) return 1; /* Warning already logged; no stale-yaw retry. */
    /* 内部向0.1度收敛；精调有原定时间上限，最终仍按工位容差稳定验收。 */
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    delay_ms1(50);
    imu_scan(fAcc, fGyro, fAngle);
    error = station_heading_error(fAngle[2]);
    if (fabsf(error) > fminf(tolerance,NAV_TURN_CONTROL_DEADBAND_DEG))
        PID_move(0, 0, 0, 2000, yaw, long_turn ? 6 : 3);
    if(PID_motion_feedback_degraded()) return 1;
    return station_heading_ready_limit(tolerance);
}

static void nav_turn(float yaw)
{
    /* 转向入口只转向，禁止先平移让位或转后补回。
     * 无视觉测试只缩短前一平移段；后续仍按原道路距离执行，不补回。 */
    if(!nav_turn_checked(yaw)) safe_stop(&match_stats,"TURN NOT READY");
}

/* 回停车区保持道路航向及车身坐标符号，最后斜线连接也使用同一坐标系。 */
static void nav_face_arrival(Station target)
{
    if(target==ST_START) return;
    nav_turn(nav_station_yaw[target]);
    nav_road_reversed=0;
}

static float station_heading_error(float measured)
{
    float error = nav_heading_target - measured;
    while (error > 180.0f) error -= 360.0f;
    while (error < -180.0f) error += 360.0f;
    return error;
}

static uint8_t station_heading_ready_limit(float tolerance)
{
    uint8_t attempt, sample, stable;
    for (attempt = 0; attempt < 3; ++attempt)
    {
        stable = 0;
        for (sample = 0; sample < 5; ++sample)
        {
            float error;
            imu_scan(fAcc, fGyro, fAngle);
            if (fAngle[2] != fAngle[2] || fabsf(fAngle[2]) > 360.0f)
            { hmi_show_vision_state("IMU INVALID"); return 0; }
            error = station_heading_error(fAngle[2]);
            if (fabsf(error) > 15.0f)
            { hmi_show_vision_state("YAW TOO FAR"); return 0; }
            if (fabsf(error) <= tolerance)
            {
                if (++stable >= 3) return 1;
            }
            else stable = 0;
            delay_ms1(50);
        }
        if (attempt < 2)
        {
            ++station_heading_corrections;
            PID_move(0, 0, 0, 650, nav_heading_target, 7);
            USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
            delay_ms1(50);
        }
    }
    hmi_show_vision_state("YAW NOT READY");
    return 0;
}

static uint8_t station_heading_ready(void)
{
    return station_heading_ready_limit(STATION_HEADING_TOLERANCE_DEG);
}

static float station_step(float error, float limit)
{
    if (error > limit) return limit;
    if (error < -limit) return -limit;
    return error;
}



static uint8_t station_search_distance(float *distance,uint8_t *vertical)
{
    uint8_t i;
    unsigned tenths=0;
    if(!vision_position_valid() || Serial_RxPacket[8]!='3' ||
       (Serial_RxPacket[9]!='S' && Serial_RxPacket[9]!='V') ||
       (Serial_RxPacket[10]!='+' && Serial_RxPacket[10]!='-')) return 0;
    for(i=11;i<15;i++) {
        if(Serial_RxPacket[i]<'0' || Serial_RxPacket[i]>'9') return 0;
        tenths=tenths*10+(Serial_RxPacket[i]-'0');
    }
    *vertical=Serial_RxPacket[9]=='V';
    *distance=(Serial_RxPacket[10]=='-' ? -1.0f:1.0f)*tenths/10.0f;
    return fabsf(*distance)>0;
}


void raw_request_first(uint8_t batch)
{
#if NAV_PRELOADED_PLACE_TEST
    (void)batch;
    return; /* 保留任务报文，交给主流程解析；不预取原料目标。 */
#else
    if(raw_prefetched_batch==batch) return;
    if(!task_plan_ready) {
        if(!Serial_GetRxMessage(SERIAL_MSG_TASK)) return;
        if(!parse_task_plan(&task_plan)) safe_stop(&match_stats,"TASK INVALID");
        task_plan_ready=1;
        qr_request_inflight=0;
    }
    Serial_ClearRxPacket();
#if DYNAMIC_GRASP_ENABLED
    /* 连续抓取在停稳后建立会话，禁止旧的一次性识别占用串口和相机。 */
#elif RAW_COLOR_FIRST_ENABLED
    raw_pending_request(raw_colour_bit(task_plan.color_order[batch][0]));
#else
    Serial_SendByte((uint8_t)('j'+3U*batch));
#endif
    raw_prefetched_batch=batch;
    hmi_show_vision_state("RAW LOCATING");
#endif
}

static Station nav_arrival_target;
static uint8_t nav_arm_prepared;
static uint8_t nav_tray_center_stowed;
/* 底盘最近一次到站/视觉修正结束时刻；与PWM回转最后动作时刻分别计龄。 */
static uint32_t nav_station_motion_ms;

static void nav_wait_station_stable(void)
{
    uint32_t now=pwm_millis();
    uint32_t body_age=now-nav_station_motion_ms;
    uint32_t yaw_age=now-arm_yaw_last_motion_ms();
    uint32_t age=body_age<yaw_age ? body_age:yaw_age;
    if(age<NAV_VISION_SETTLE_MS) delay_ms1((int)(NAV_VISION_SETTLE_MS-age));
}

static float nav_arm_ready_yaw(int target)
{ return target==ST_START ? ARM_HOME_YAW_DEG:
         (target==ST_RAW ? (DYNAMIC_GRASP_ENABLED ? RAW_PICK_OBSERVE_YAW_DEG:ARM_FORWARD_YAW_DEG):ARM_TRAY_YAW_DEG); }

/* 回调只发起回转，不等待、不伸滑台；末段直线不足时由到站入口补做。 */
static void nav_arm_begin_arrival(int target)
{
#if NAV_ARM_PREPARATION_ACTIVE
    if(target!=ST_START && target!=ST_RAW && target!=ST_ROUGH && target!=ST_TEMP) return;
    if(!nav_arm_prepared && target!=ST_START) {
        Serial_SendByte(target==ST_RAW ? 'p':'w');
        nav_arm_prepared=1;
    }
    /* 空载联调保持前推当前位置，回转不以滑台收到底为先决条件。
     * 本函数只在前台末直线窗口或到站调用，不等待轴运动。 */
    nav_arm_home_push_pending=(target==ST_START);
    nav_arm_raw_push_pending=(target==ST_RAW);
    if(target==ST_START || nav_arm_yaw_pending || !yuantai_motion_done() ||
       fabsf(arm_yaw_estimated_deg()-nav_arm_ready_yaw(target))>.01f)
        nav_arm_queue_retracted_yaw(nav_arm_ready_yaw(target),0);
    if(nav_arm_raw_push_pending) {
        PID_set_prepare_poll(nav_arm_poll_retracted);
        nav_arm_poll_retracted();
    }
#else
    (void)target;
#endif
}

/* 等待异步回转完成；已经在155.2°的持料姿态可直接通过。 */
static void nav_arm_wait_yaw(void)
{
#if NAV_ARM_PREPARATION_ACTIVE
    unsigned waited=0;
    while((nav_arm_yaw_pending || !yuantai_motion_done()) && waited<4000) {nav_arm_poll_retracted();delay_ms1(10);waited+=10;}
    if(nav_arm_yaw_pending || !yuantai_motion_done()) safe_stop(&match_stats,"ARM YAW TIMEOUT");
#endif
}

static void nav_arm_travel_prepare(void)
{
#if NAV_ARM_PREPARATION_ACTIVE
    /* 离站异步收回，与底盘行驶重叠。 */
    if(!tray_clearance_pending)
        move_all1(ARM_RETRACT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,
                  ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,arm_yaw_estimated_deg(),13);
    /* 末件松爪后的收回由道路回调执行，不能在这里和回调各发一次。 */
    /* 中途保持当前角；最终回库也在合适的末直线窗口再回73.1度，
     * 避免回转加速度与底盘起步叠加。 */
    /* 完整流程的载料盘保留当前槽位，由工位取放和中心横移负责换位。 */
#if BASIC_MOTION_ONLY
    set_wukuaipingtai_Angle(NAV_TRAY_READY_ANGLE_DEG,500);
#endif
    /* 预热与收回/行驶并行，坐标仍只接受到站后的正式请求。 */
    if(!nav_arm_prepared && nav_arrival_target!=ST_START) {
        Serial_SendByte(nav_arrival_target==ST_RAW ? 'p':'w');
        nav_arm_prepared=1;
    }
#endif
}

static void nav_arm_station_prepare(int target)
{
#if NAV_ARM_PREPARATION_ACTIVE
    float yaw,push;
    if(target==ST_START) {
        /* 行驶中已发起则不重发、不等待前推；短路线仅补尚未完成的步骤。 */
        if(arm_push_command_position()>=START_PROJECTION_PUSH_MM-0.1f &&
           !nav_arm_yaw_pending && !nav_arm_home_push_pending) return;
        if(!nav_arm_yaw_pending && !nav_arm_home_push_pending) {
            arm_wait_push();
            arm_wait_lift();
            nav_arm_begin_arrival(target);
        }
        nav_arm_wait_yaw();
        nav_arm_poll_retracted();
        return;
    }
    if(target!=ST_RAW && target!=ST_ROUGH && target!=ST_TEMP) return;
    /* 已走完中心横移、到站转向和靠站后，才恢复料盘取料准备角。 */
    if(nav_tray_center_stowed) {
        set_wukuaipingtai_Angle(NAV_TRAY_READY_ANGLE_DEG,500);
        nav_tray_center_stowed=0;
    }
    yaw=nav_arm_ready_yaw(target);
    push=target==ST_RAW ? (DYNAMIC_GRASP_ENABLED ? RAW_PICK_OBSERVE_PUSH_MM:(float)RAW_DEBUG_READY_PUSH_MM):STATION_DETECT_PUSH_MM;
    /* 预热不返回坐标；此时的图像不能参与到站定位。 */
    nav_arm_begin_arrival(target);
    nav_arm_wait_yaw();
    if(target==ST_RAW) {
        /* 短末直线来不及预伸时到站补做；相同目标只等剩余行程。
         * 正式取图在这里之后，因此不消费移动中相机的坐标。 */
        nav_arm_raw_push_road_allowed=1;
        nav_arm_poll_retracted();
        move_all(push,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
        nav_arm_raw_push_pending=0;
    } else {
        /* 三圆相机只随回转：保持料盘持料准备姿态，不为识别改变前推。 */
        push=arm_push_command_position();
    }
    Serial_Printf("~ARM:READY:%u:Y%.1f:P%.1f:L0\n",(unsigned)target,yaw,push);
#else
    (void)target;
#endif
}

static void nav_prepare_arrival(void)
{
#if NAV_ARM_PREPARATION_ACTIVE
    /* PID前台在到站前窗口调用；保持前推位置，提前预热并开始转臂。 */
    nav_arm_begin_arrival(nav_arrival_target);
#elif !BASIC_MOTION_ONLY && !NAV_POINT_CALIBRATION_MODE
    float yaw;
    if(nav_arm_prepared || tray_clearance_pending ||
       (nav_arrival_target!=ST_RAW && nav_arrival_target!=ST_ROUGH &&
        nav_arrival_target!=ST_TEMP)) return;
    yaw=nav_arrival_target==ST_RAW ? YAW_RAW_CENTER_ANGLE_DEG :
                                   YAW_PROCESS_CENTER_ANGLE_DEG;
#if STATION_HELD_ALIGNMENT_ENABLED
    if(nav_arrival_target!=ST_RAW) yaw=placement_tray.yaw_command_deg;
#endif
    set_yuantai_Angle(yaw,900.0f);
    if(nav_arrival_target==ST_RAW) {
        /* 准备动作无需等待颜色或任务回复；升降保持0，摄像头转向原料时滑台同步伸出。 */
        move_all1(40.0f,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
    }
    if(nav_arrival_target==ST_ROUGH || nav_arrival_target==ST_TEMP)
        move_all1(STATION_DETECT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,
                  ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
    if(nav_arrival_target==ST_RAW || nav_arrival_target==ST_TEMP)
        Serial_SendByte('p');
    nav_arm_prepared=1;
#endif
}

/* 工位动作已松爪并脱离物块；中途不额外回73.1度、不等待回转。
 * 车载末块由nav_go_path登记收回回调；其余工位沿用离站道路动作。 */
void nav_depart_after_last_piece(void)
{
    if (tray_clearance_pending) return; /* 底盘离站动作由nav_go_path开始。 */
    nav_leave_station();
    nav_departed_early = 1;
}

/* 最后取料先抬离物块再转向车上；禁止机械臂完全伸出时提前旋转。 */

/* 该回调在首段道路定时器启动后执行；离站前机械臂已收回，仍保持最终转盘槽位。 */

/* NAV_LATERAL_ROUTE_BEGIN */
/* 将左右补偿合入最后横向道路段，保证之后纵向接近仍为直线；无横向段时合入最后双轴动作。 */
static uint8_t nav_raw_lateral_leg(const NavLeg *leg,float extra)
{
    uint8_t index;
    if(extra==0 || leg->count<2) return 0;
    for(index=leg->count-1;index>0;--index)
        if(nav_points[leg->nodes[index]].x!=nav_points[leg->nodes[index-1]].x)
            return index;
    return leg->count-1;
}
static void nav_travel_delta(const NavLeg *leg,uint8_t index,uint8_t longitudinal_leg,
                            float longitudinal_extra,uint8_t lateral_leg,float lateral_extra,
                            float *dx,float *dy)
{
    nav_road_delta(leg,index,longitudinal_leg,longitudinal_extra,dx,dy);
    if(index==lateral_leg) *dx+=lateral_extra;
    /* 只有实际在N5直角转弯才缩短前一段；后一段向量不变，也不补回缩短距离。 */
    if(index+1<leg->count && leg->nodes[index]==4) {
        float ax=nav_points[leg->nodes[index]].x-nav_points[leg->nodes[index-1]].x;
        float ay=nav_points[leg->nodes[index]].y-nav_points[leg->nodes[index-1]].y;
        float bx=nav_points[leg->nodes[index+1]].x-nav_points[leg->nodes[index]].x;
        float by=nav_points[leg->nodes[index+1]].y-nav_points[leg->nodes[index]].y;
        if((ax!=0 && ay==0 && bx==0 && by!=0) ||
           (ay!=0 && ax==0 && by==0 && bx!=0)) {
            float length=sqrtf(*dx * *dx + *dy * *dy);
            if(length<=NAV_CENTER_TURN_APPROACH_SHORTEN_MM)
                safe_stop(&match_stats,"NAV DIST ERR");
            *dx*=1.0f-NAV_CENTER_TURN_APPROACH_SHORTEN_MM/length;
            *dy*=1.0f-NAV_CENTER_TURN_APPROACH_SHORTEN_MM/length;
        }
    }
}

/* NAV_LATERAL_ROUTE_END */

static uint8_t nav_outer_leg_reversed(const RouteConfig *config,Station from,Station to)
{
    if(nav_mission.cursor<NAV_LEG_COUNT && nav_heading_choice[nav_mission.cursor].facing)
        return nav_heading_choice[nav_mission.cursor].reverse;
    if(nav_outer_right_arm_active(config->start_zone,config->obstacle_mask))
        /* 一号上侧回库倒车离站，保持暂存区-180度；二号下侧仍前进。 */
        return (config->start_zone==1 && ((from==ST_START && to==ST_QR) ||
               (from==ST_TEMP && to==ST_START))) || (from==ST_ROUGH && to==ST_TEMP) ||
               (from==ST_TEMP && to==ST_RAW);
    return NAV_TEMP_REVERSE_DEPARTURE_ENABLED && from==ST_TEMP;
}

/* 路径点已按正向/倒车映射到道路基准坐标；切线角就是车头应保持的航向。 */
static float nav_leg_heading(const NavLeg *leg,uint8_t finish)
{
    uint8_t a,b;
    float dx,dy,forward,lateral,heading;
    if(!leg || leg->count<2) return nav_heading_target;
    if(finish) { a=leg->count-2;b=leg->count-1; }
    else { a=0;b=1; }
    dx=nav_points[leg->nodes[b]].x-nav_points[leg->nodes[a]].x;
    dy=nav_points[leg->nodes[b]].y-nav_points[leg->nodes[a]].y;
    forward=-nav_road_direction()*NAV_WORLD_Y_SIGN*dy;
    lateral=-nav_road_direction()*NAV_WORLD_X_SIGN*dx;
    heading=-atan2f(lateral,forward)*57.2957795f;
    if(heading>179.999f) heading=-180.0f;
    return heading;
}

static void nav_step_checkpoint(const char *stage,unsigned node)
{
#if BASIC_MOTION_ONLY
    /* 连续运行只记录检查点，不额外驻留；上层可能超时继续，不能假定验收成功。
     * 此处不再发送电机命令；单步模式仍保留下方人工确认。 */
    imu_scan(fAcc,fGyro,fAngle);
    PID_test_log("~SETTLE:%s:N%u:MS%u:Y%.3f:T%.3f\n",stage,node+1,
                 (unsigned)NAV_ROUTE_AUTO_SETTLE_MS,(double)fAngle[2],(double)nav_heading_target);
#endif
#if BASIC_MOTION_ONLY && NAV_ROUTE_STEP_TEST
    static unsigned checkpoint;
    int32_t wheels[4];float yaw=NAN;unsigned valid;
    char title[64],angle[80],encoder[100];
    distance_test_yaw(&yaw);valid=distance_test_wheels(wheels);
    snprintf(title,sizeof(title),"STEP %u %s N%u",++checkpoint,stage,node+1);
    snprintf(angle,sizeof(angle),"YAW %.2f TARGET %.2f",(double)yaw,(double)nav_heading_target);
    if(valid) snprintf(encoder,sizeof(encoder),"ENC %ld %ld %ld %ld",(long)wheels[0],(long)wheels[1],(long)wheels[2],(long)wheels[3]);
    else snprintf(encoder,sizeof(encoder),"ENC MISSING");
    PID_test_log("~STEP:%u:%s:N%u:Y%.3f:T%.3f:VALID%u:%s\n",checkpoint,stage,node+1,(double)yaw,(double)nav_heading_target,valid,encoder);
    optical_flow_diagnostics();
    distance_test_screen_start(title,angle,encoder);
#endif
}

/* Human-confirmed chassis nose: these two legs physically drive forward,
 * although the historical motor coordinate mapping uses a negative sign. */
static int nav_physical_calibration_direction(Station from,Station to,int motor_direction)
{
    if((from==ST_ROUGH && to==ST_TEMP) || (from==ST_TEMP && to==ST_RAW)) return 1;
    return motor_direction;
}

#if NAV_MOTION_STATION_VISION
/* 正式抓放与纯运动共用155.2°标定。M握手使用人工接受的矩阵，
 * D请求毫米偏差；矩阵不可用时不使用旧相机的像素目标。 */
/* 三圆只校正平移；精定角仍使用原IMU目标，不把视觉角差写进航向。
 * 返回-1表示未通过，0表示无需运动，1表示已执行细转向，调用方须复核位置。 */
static int nav_station_fine_heading(void)
{
    float error;
    imu_scan(fAcc,fGyro,fAngle);
    if(!isfinite(fAngle[2]) || fabsf(fAngle[2])>360.0f) return -1;
    error=station_heading_error(fAngle[2]);
    Serial_Printf("~STYAW:BEFORE:T%.3f:Y%.3f:E%.3f\n",nav_heading_target,fAngle[2],error);
    if(fabsf(error)>15.0f) return -1;
    if(fabsf(error)<=NAV_TURN_CONTROL_DEADBAND_DEG) return 0;
    /* 直接用小角精调模式，不再重复执行两秒粗转；清除平移阶段的PID历史。 */
    mypid.integral=0;
    mypid.error=mypid.lastError=error;
    PID_move(0,0,0,650,nav_heading_target,7);
    nav_station_motion_ms=pwm_millis();
    if(PID_motion_feedback_degraded()) return -1;
    if(!station_heading_ready()) return -1;
    imu_scan(fAcc,fGyro,fAngle);
    Serial_Printf("~STYAW:AFTER:T%.3f:Y%.3f:E%.3f\n",nav_heading_target,fAngle[2],station_heading_error(fAngle[2]));
    nav_station_motion_ms=pwm_millis();
    return 1;
}

static int nav_station_visual_align(void)
{
    uint32_t token=pwm_millis();
    uint16_t waited=0;
    unsigned iteration,stable=0;
    float total=0,previous=-1;
    char reply[16];
    if(!yuantai_motion_done() || fabsf(arm_yaw_estimated_deg()-ARM_TRAY_YAW_DEG)>.3f)
    {
        Serial_Printf("~STVIS:ARM:DEG%.2f:DONE%d\n",arm_yaw_estimated_deg(),yuantai_motion_done());
        return 0;
    }
    station_prefetched_command=0;
    Serial_ClearRxPacket();
    sprintf(reply,"H%08lX",(unsigned long)token);
    /* 路段游标已在到站时推进：最后一次暂存后只剩回库。
     * 模式随握手固定，后续移动复核不重新计次。E同心边缘，P额外极坐标。 */
    Serial_Printf("#H,%08lX,%.2f,M,%c,D\n",(unsigned long)token,ARM_TRAY_YAW_DEG,
                  'P' /* 所有工位统一极坐标细化；电脑与本地回退继承同一模式。 */);
    while(waited<2000) {
        if(Serial_GetRxMessage(SERIAL_MSG_STATUS) &&
           !memcmp((const void *)Serial_RxPacket,reply,9)) break;
        if(Serial_GetRxMessage(SERIAL_MSG_ERROR)) {Serial_Printf("~STVIS:HANDSHAKE:ERROR\n");return 0;}
        delay_ms1(10);waited+=10;
    }
    if(waited>=2000) {Serial_Printf("~STVIS:HANDSHAKE:TIMEOUT\n");return 0;}
    hmi_show_vision_state("STATION MANUAL CAL");
    for(iteration=0;iteration<10;++iteration) {
        float forward,lateral,distance;
        unsigned int digit;
        /* 握手/转臂期间已经经过的稳定时间不重复等待；静止复核不重置时刻。 */
        nav_wait_station_stable();
        if(!wait_serial_message('7',SERIAL_MSG_POSITION,VISION_TIMEOUT_MS)) return 0;
        /* 只接受完整三圆中心；不执行旧相机的两圆搜索。 */
        if(Serial_RxPacket[8]!='2' || Serial_RxPacket[9]!='B') {Serial_Printf("~STVIS:POSITION:FORMAT\n");return 0;}
        for(digit=0;digit<8;++digit) {
            if(Serial_RxPacket[digit]<'0' || Serial_RxPacket[digit]>'9') {
                Serial_Printf("~STVIS:POSITION:FORMAT\n");return 0;
            }
        }
        station_decode_offset(0,&forward,&lateral);
        if(fabsf(forward)<=NAV_MOTION_STATION_TOLERANCE_MM &&
           fabsf(lateral)<=NAV_MOTION_STATION_TOLERANCE_MM) {
            if(++stable==1) {
                int refined=nav_station_fine_heading();
                if(refined<0) {Serial_Printf("~STVIS:FINE_YAW:FAILED\n");return 0;}
                /* 第一次位置合格后细定角，下一次请求新图作第二次确认。
                 * 摄像头偏离旋转中心，转动后清除旧平移误差的比较基准。
                 * 若第二次位置超差，仍需平移并重新走完整确认流程。 */
                if(refined>0) previous=-1;
            } else {
                hmi_show_vision_state("STATION ALIGNED");return 1;
            }
            continue;
        }
        stable=0;distance=hypotf(forward,lateral);
        if(previous>0 && distance>previous*1.6f+2.0f) return 0;
        previous=distance;
        /* 按标定偏差一次走完，不再乘0.65或拆成40mm小步。
         * 移动后重新识别验收，累计行程和发散检查仍用于拒绝异常结果。 */
        total+=distance;
        if(total>NAV_MOTION_STATION_TOTAL_MM) return 0;
        /* 与平移标定使用同一底盘入口；IMU目标不变。离站不反向撤销修正。 */
        PID_car_move_distance_profile(forward,lateral,nav_heading_target,
            NAV_VISION_ALIGN_SPEED,0,NAV_VISION_ALIGN_RAMP_MS,NAV_VISION_ALIGN_BRAKE_MS);
        nav_station_motion_ms=pwm_millis();
        if(PID_motion_error()!=MOTION_OK) return 0;
        nav_camera_x+=forward;nav_camera_y+=lateral;
    }
    return 0;
}

#endif

/* Execute exactly the continuous runs selected by the partition planner.
 * Every run completes its own deceleration before a direction change. */
static uint8_t nav_execute_planned(const NavLeg *leg,const RoutePathPoint *points,
                                 float radius,float speed,Station target)
{
    const NavHeadingChoice *choice=&nav_heading_choice[nav_mission.cursor];
    RoutePathPoint chunk[ROUTE_PATH_MAX_POINTS];
    unsigned run,start=0;
    uint8_t initial_reverse=nav_road_reversed;
    for(run=0;run<choice->chunks;run++) {
        unsigned end=choice->ends[run],j,slow=0;
        float sign=choice->reverses[run]==initial_reverse?1.0f:-1.0f;
        if(end<=start || end>=leg->count)return 0;
        nav_road_reversed=choice->reverses[run];
        nav_turn(nav_plan_heading(leg->nodes[start],leg->nodes[start+1],nav_road_reversed));
        for(j=start;j<=end;j++) {
            chunk[j-start].x=sign*(points[j].x-points[start].x);
            chunk[j-start].y=sign*(points[j].y-points[start].y);
            if(j>start && j<end && leg->nodes[j]==4)slow=j-start;
        }
        PID_set_scan_vertex(0);
        PID_set_path_calibration_direction(nav_physical_calibration_direction(
            current_station,target,nav_road_reversed?-1:1));
        PID_set_path_cancel_forward_right_exit(
            (current_station==ST_ROUGH && target==ST_TEMP)||
            (current_station==ST_TEMP && target==ST_RAW));
        PID_set_path_distance_adjustment(current_station==ST_TEMP && target==ST_RAW?26.0f:0.0f,
                                        current_station==ST_TEMP && target==ST_RAW?-30.0f:0.0f);
        if(!PID_car_move_path_facing_with_corner(chunk,end-start+1,radius,nav_heading_target,
                speed,slow,nav_road_reversed?-1:1,0,
                run+1==choice->chunks?nav_prepare_arrival:0))return 0;
        nav_require_motion();
        nav_heading_target=nav_plan_heading(leg->nodes[end-1],leg->nodes[end],nav_road_reversed);
        start=end;
    }
    return start+1==leg->count;
}

static void nav_go_path(const RouteConfig *config, Station target,
                        uint8_t target_node, const NavLeg *joined,
                        uint8_t consumed_legs,uint8_t start_connector)
{
    /* 进入本段时保存补偿；到站后current_station会变为ST_RAW。
     * 圆角路径和分段直线路径必须使用同一份首次进站补偿。 */
    const float raw_arrival_extra_x=nav_raw_arrival_extra_x(config);
    const NavLeg *leg;
    uint8_t i,j,k,shorten,center_corner=0,qr_vertex=0;
    uint8_t path_heading=0,center_through=0;
    float longitudinal_extra,lateral_extra=0,path_speed,path_radius;
    float road_start_heading=0,road_finish_heading=0;
    uint8_t lateral_leg;
    const char *stages[5]={"RETURN","TO QR","TO RAW","TO ROUGH","TO TEMP"};
    if(target==ST_START) nav_park_extended=0;
    hmi_show_stats(&match_stats,stages[target]);
    if (!NAV_FIELD_CALIBRATED) safe_stop(&match_stats, "CAL NEEDED");
    leg = joined ? joined : nav_cached_leg(config->start_zone,
                                          config->obstacle_mask,
                                          nav_current_node, target_node);
    if (!config->locked || !leg || !leg->count ||
        leg->nodes[0] != nav_current_node ||
        leg->nodes[leg->count-1] != target_node ||
        nav_mission.cursor + consumed_legs > NAV_LEG_COUNT)
        safe_stop(&match_stats, "PLAN INVALID");
    if(NAV_HEADING_PLANNER_ENABLED && !joined && nav_mission.cursor>=2 && nav_mission.cursor<=6) {
        const NavHeadingChoice *choice=&nav_heading_choice[nav_mission.cursor];
        PID_test_log("~PLAN:leg=%u:face=%u:rev=%u:budget_ms=%.0f,%.0f:turns=%u,%u\n",
            nav_mission.cursor,choice->facing,choice->reverse,
            (double)choice->before_ms,(double)choice->after_ms,
            choice->turns_before,choice->turns_after);
    }
    for(k=1;k+1<leg->count;++k)
        if(leg->nodes[k]==4) { center_corner=k; break; }
    shorten=nav_raw_longitudinal_leg(leg,current_station,target);
    longitudinal_extra=nav_raw_longitudinal_extra(current_station,target);
    /* 复用已有纵向路段修正，不追加停车后的平移，也不把末段横移改成斜线。
     * longitudinal_extra正值指向原料区，与地图Y方向相反时需换号。 */
    longitudinal_extra += (nav_points[1].y<nav_points[4].y ? -1.0f:1.0f) *
                          nav_raw_return_extra_y(config,current_station,target);
    lateral_extra=nav_raw_lateral_extra(config->start_zone,current_station,target,raw_visit_count);
    lateral_leg=nav_raw_lateral_leg(leg,lateral_extra);
    if (tray_clearance_pending) PID_set_overlap_work(finish_empty_tray_clearance);
    nav_arrival_target=target;
    nav_arm_prepared=0;
    nav_road_reversed=nav_outer_leg_reversed(config,current_station,target);
    center_through=nav_outer_right_arm_active(config->start_zone,config->obstacle_mask) &&
                   current_station==ST_RAW && target==ST_ROUGH &&
                   !nav_heading_choice[nav_mission.cursor].facing;
    path_speed=center_through ? NAV_CENTER_CROSS_SPEED:NAV_ROUTE_SPEED;
    path_radius=(current_station==ST_ROUGH && target==ST_TEMP) ?
                NAV_ROUGH_TO_TEMP_CURVE_RADIUS_MM:NAV_CURVE_RADIUS_MM;
    /* 中心直线保持原料区航向并横移；外圈圆角使用切线航向，避免横移过弯。 */
    path_heading=NAV_OUTER_PATH_HEADING_ENABLED &&
                 nav_outer_right_arm_active(config->start_zone,config->obstacle_mask) &&
                 !center_through;
    if(nav_heading_choice[nav_mission.cursor].facing) path_heading=1;
    if(path_heading) {
        float error;
        road_start_heading=nav_leg_heading(leg,0);
        road_finish_heading=nav_leg_heading(leg,1);
        if(target!=ST_START && !nav_heading_choice[nav_mission.cursor].facing) {
            error=road_finish_heading-nav_station_yaw[target];
            while(error>180.0f) error-=360.0f;
            while(error<-180.0f) error+=360.0f;
            if(fabsf(error)>0.5f) safe_stop(&match_stats,"ARM SIDE ROUTE");
        }
    }
    /* 只有道路终向已与原料工位一致，才允许末直线提前伸出。
     * 还有到站原地转向的路线，保留到站后前推。 */
    nav_arm_raw_push_road_allowed=0;
    if(target==ST_RAW && path_heading) {
        float error=road_finish_heading-nav_station_yaw[ST_RAW];
        while(error>180.0f) error-=360.0f;
        while(error<-180.0f) error+=360.0f;
        nav_arm_raw_push_road_allowed=(fabsf(error)<=0.5f);
    }
    if(target==ST_RAW) {
        char diagnostic[64];
        unsigned used;
        snprintf(diagnostic,sizeof(diagnostic),"~RAWCOMP:mask=%lu,visit=%u,lat=%d,leg=%u,rev=%u\n",
                 (unsigned long)config->obstacle_mask,(unsigned)raw_visit_count+1,
                 (int)lateral_extra,(unsigned)lateral_leg,(unsigned)nav_road_reversed);
        Serial_SendString(diagnostic);
        used=(unsigned)snprintf(diagnostic,sizeof(diagnostic),"~RAWPATH:");
        for(k=0;k<leg->count;++k)
            used+=(unsigned)snprintf(diagnostic+used,sizeof(diagnostic)-used,
                                    "%u%s",(unsigned)leg->nodes[k]+1,
                                    k+1==leg->count ? "\n":",");
        Serial_SendString(diagnostic);
    }
    /* 扫码位已保持道路0°，跳过重复回0°以减少等待；平移PID仍保持航向，其他离站照常检查。 */
    if (!(current_station == ST_QR && nav_heading_target == 0 &&
          nav_camera_x == 0 && nav_camera_y == 0 && nav_dock_mm[ST_QR] == 0))
    {
        if (current_station != ST_START && !nav_departed_early)
            nav_leave_station();
        if(path_heading) nav_turn(road_start_heading);
        /* 工位转向完成后仍可能被离站运动带偏；中心横移前用IMU重新校正当前90度航向。 */
        else if(center_through) nav_turn(nav_heading_target);
        else if(!nav_road_reversed && !center_through) nav_turn(0);
    }
    nav_departed_early = 0;
    if(target==ST_QR || (current_station==ST_START && joined)) {
        for(k=1;k<leg->count;k++) if(leg->nodes[k]==5) { qr_vertex=k;break; }
    }
    if(current_station==ST_QR && target==ST_RAW)
        qr_vertex=NAV_QR_AT_START_VERTEX;
    /* 此开关只包住本次阻塞道路运动；到站旋转及其他路线恢复通用航向参数。 */
    /* 中心横移与料盘收至0度并行；不等待料盘插值，不打断底盘动作。 */
    if(center_through) {
        /* 跨中心前先让空爪退出车盘，避免换盘扫到夹爪。
         * 标记先置位，使收臂回调不再索引60度；到站准备仍恢复60度。 */
        nav_tray_center_stowed=1;
        if(tray_clearance_pending) finish_empty_tray_clearance();
        set_wukuaipingtai_Angle(0.0f,500);
    }
    PID_set_center_cross_heading(center_through);
    i = 1;
#if NAV_CURVE_ENABLED && !NAV_POINT_CALIBRATION_MODE
    {
        RoutePathPoint points[ROUTE_PATH_MAX_POINTS];
        uint8_t point_offset=start_connector ? 1:0;
        uint8_t point_count=leg->count+point_offset;
        uint8_t path_corner=start_connector ? 1:
                            (center_corner ? center_corner+point_offset:0);
        uint8_t path_scan=qr_vertex ? qr_vertex+point_offset:0;
        uint8_t eligible=leg->count>=2 && point_count<=ROUTE_PATH_MAX_POINTS &&
                         !(NAV_CENTER_CROSS_SPLIT_TEST && center_through);
        float start_entry_x=0.0f;
        float start_entry_y=0.0f;
        if(point_count>ROUTE_PATH_MAX_POINTS) safe_stop(&match_stats,"START PATH LONG");
        if(start_connector) {
            start_entry_x=nav_start_entries[config->start_zone-1].x;
            start_entry_y=nav_start_entries[config->start_zone-1].y;

        }
        if(start_connector)
            nav_path_axes(nav_start_points[config->start_zone-1].x,
                          nav_start_points[config->start_zone-1].y,center_through,
                          &points[0].x,&points[0].y);
        for(k=0;k<leg->count;++k) {
            uint8_t node=leg->nodes[k];
            uint8_t point_index=k+point_offset;
            if(k==0) {
                if(start_connector) {
                    float dx=start_entry_x-nav_start_points[config->start_zone-1].x;
                    float dy=start_entry_y-nav_start_points[config->start_zone-1].y;
                    float forward,lateral;
                    nav_path_axes(dx,dy,center_through,&forward,&lateral);
                    points[point_index].x=points[0].x+forward;
                    points[point_index].y=points[0].y+lateral;
                } else {
                    nav_path_axes(nav_points[node].x,nav_points[node].y,center_through,
                                  &points[point_index].x,&points[point_index].y);
                }
            } else {
                float dx,dy,forward,lateral;
                if(start_connector && k==1) {
                    dx=nav_points[node].x-start_entry_x;
                    dy=nav_points[node].y-start_entry_y;
                } else {
                    nav_travel_delta(leg,k,shorten,longitudinal_extra,lateral_leg,lateral_extra,&dx,&dy);
                }
                /* 按向量累加路线，缩短纵向段不能改变下一横向段方向或距离。 */
                nav_path_axes(dx,dy,center_through,&forward,&lateral);
                points[point_index].x=points[point_index-1].x+forward;
                points[point_index].y=points[point_index-1].y+lateral;
            }
            /* 作业靠近量不改变经过节点的道路几何，只在最终工位定角后执行。 */
        }
        if(eligible) {
            float dx=points[point_count-1].x-points[point_count-2].x;
            float dy=points[point_count-1].y-points[point_count-2].y;
            nav_compensate_raw_arrival(target,&dx,&dy);
            /* 作业点连接合入同一段末端，不先停在N2再单独移动95mm。 */
            if(target==ST_RAW) {
                float task_forward,task_lateral,extra_forward,extra_lateral;
                nav_path_axes((float)NAV_RAW_TASK_X-nav_points[1].x,0,
                              center_through,&task_forward,&task_lateral);
                nav_path_axes(raw_arrival_extra_x,0,
                              center_through,&extra_forward,&extra_lateral);
                dx+=task_forward+extra_forward;
                dy+=task_lateral+extra_lateral;
            }
            /* 回程仍经过N9；只把同方向的入库距离接到最后直线末端。 */
            if(target==ST_START && NAV_PARK_STRAIGHT_DISTANCE_MM>0.0f) {
                float length=sqrtf(dx*dx+dy*dy);
                if(length<0.01f) eligible=0;
                else {
                    dx+=NAV_PARK_STRAIGHT_DISTANCE_MM*dx/length;
                    dy+=NAV_PARK_STRAIGHT_DISTANCE_MM*dy/length;
                }
            }
            points[point_count-1].x=points[point_count-2].x+dx;
            points[point_count-1].y=points[point_count-2].y+dy;
        }
        /* 一号无障碍路线的扫码折返点向后延长410mm（原400mm再加10mm）。
         * 去程终点和折返起点共用同一实点，不移动公共节点；
         * 折返必须同步更新起点，避免将新增10mm带到原料区停车位置。 */
        if(eligible && config->start_zone==1 && config->obstacle_mask==0) {
            float extra_f,extra_l;
            nav_path_axes(0,410.0f,center_through,&extra_f,&extra_l);
            if(current_station==ST_START && target==ST_QR) {
                points[point_count-1].x+=extra_f;
                points[point_count-1].y+=extra_l;
            } else if(current_station==ST_QR) {
                points[0].x+=extra_f;
                points[0].y+=extra_l;
            }
        }
        /* 沿用道路几何与积分缓启停；掉头使用原有回退路径。 */
        if(eligible) {
            PID_set_scan_vertex(path_scan);
            PID_set_path_calibration_direction(nav_physical_calibration_direction(
                current_station,target,nav_road_reversed ? -1:1));
            PID_set_path_cancel_forward_right_exit(
                (current_station==ST_ROUGH && target==ST_TEMP) ||
                (current_station==ST_TEMP && target==ST_RAW));
            /* TEMP->RAW: undo the -26 mm early entry; shorten exit by 30 mm. */
            PID_set_path_distance_adjustment(
                current_station==ST_TEMP && target==ST_RAW ? 26.0f:0.0f,
                current_station==ST_TEMP && target==ST_RAW ? -30.0f:0.0f);

        }
        if(path_heading && !eligible) safe_stop(&match_stats,"FACE PATH INVALID");
        /* 回库道路段也不在段尾补位置/角度；随后用原航向连接发车中心。 */
        if(eligible && (target==ST_START ||
           (config->start_zone==1 && current_station==ST_START && target==ST_QR)))
            PID_set_finish_zero_only(1);
        if(eligible &&
           (nav_heading_choice[nav_mission.cursor].facing ?
            nav_execute_planned(leg,points,path_radius,path_speed,target):
            path_heading ?
            (start_connector ?
             PID_car_move_path_facing_start_with_corner(points,point_count,
                  path_radius,nav_heading_target,path_speed,path_corner,
                  nav_road_reversed ? -1:1,0,nav_prepare_arrival):
             PID_car_move_path_facing_with_corner(points,point_count,
                  path_radius,nav_heading_target,path_speed,path_corner,
                  nav_road_reversed ? -1:1,0,nav_prepare_arrival)):
            PID_car_move_path_with_corner(points,point_count,
                  path_radius,nav_heading_target,path_speed,path_corner,
                  0,nav_prepare_arrival))) {
            for(k=1;k<leg->count;++k) {
                uint8_t edge=nav_edge_index(leg->nodes[k-1],leg->nodes[k]);
                snprintf(hmi_navigation_buffer,sizeof(hmi_navigation_buffer),"b%u.bco=9227",(unsigned)edge+12);
                hmi_command(hmi_navigation_buffer);
            }
            if(target==ST_START) nav_park_extended=1;
            if(target==ST_RAW) nav_raw_task_offset_active=1;
            nav_current_node=leg->nodes[leg->count-1];
            PID_set_finish_zero_only(0);
            if(path_heading && !nav_heading_choice[nav_mission.cursor].facing) nav_heading_target=road_finish_heading;
            if(!(config->start_zone==1 && target==ST_QR))
                nav_step_checkpoint("ROAD END",nav_current_node);
            i=leg->count;
        } else if(path_heading) {
            nav_require_motion();
            safe_stop(&match_stats,"FACE PATH INVALID");
        }
    }
#endif
    nav_require_motion();
    while (i < leg->count)
    {
        float dx,dy;
        unsigned segment_scan=0;
        float segment_speed=path_speed;
        /* 进入扫码点的边终止于局部顶点1，离开扫码点从顶点0开始。 */
        if(qr_vertex && i==qr_vertex) segment_scan=1;
        else if(qr_vertex && ((qr_vertex==NAV_QR_AT_START_VERTEX && i==1) ||
                              i==qr_vertex+1)) segment_scan=NAV_QR_AT_START_VERTEX;
#if NAV_CURVE_ENABLED && !NAV_POINT_CALIBRATION_MODE
        float curve_dx = 0.0f, curve_dy = 0.0f;
        uint8_t curved = 0,slow_corner = 0;
#endif
        /* 连续同方向的前后直行或横向平移合并为一次运动。 */
        j = i;
        nav_travel_delta(leg,i,shorten,longitudinal_extra,lateral_leg,lateral_extra,&dx,&dy);
        nav_undo_node_trim();
        while (!NAV_POINT_CALIBRATION_MODE && j + 1 < leg->count)
        {
            /* 分段观察模式禁止合并N2->N5和N5->N8，保证N5处完成减速并停车。 */
            if(NAV_CENTER_CROSS_SPLIT_TEST && center_through) break;
            if(qr_vertex && (j==qr_vertex || j+1==qr_vertex)) break;
            float next_dx,next_dy;
            nav_travel_delta(leg,j+1,shorten,longitudinal_extra,lateral_leg,lateral_extra,&next_dx,&next_dy);
            if ((dx != 0 && next_dx != 0 && ((dx > 0) == (next_dx > 0))) ||
                (dy != 0 && next_dy != 0 && ((dy > 0) == (next_dy > 0))))
            {
                dx += next_dx;
                dy += next_dy;
                ++j;
            }
            else break;
        }
#if NAV_CURVE_ENABLED && !NAV_POINT_CALIBRATION_MODE
        /* 只连接互相垂直且无节点微调的道路段；连续过弯仍需满足道路与车身包络条件。 */
        if (j + 1 < leg->count &&
            !(qr_vertex && (j==qr_vertex || j+1==qr_vertex)) &&
            nav_node_trims[leg->nodes[j]].x == 0 &&
            nav_node_trims[leg->nodes[j]].y == 0)
        {
            float next_dx,next_dy;
            nav_travel_delta(leg,j+1,shorten,longitudinal_extra,lateral_leg,lateral_extra,&next_dx,&next_dy);
            if ((dx != 0 && next_dy != 0 && next_dx == 0) ||
                (dy != 0 && next_dx != 0 && next_dy == 0))
            {
                uint8_t end = j + 1;
                curve_dx = next_dx;
                curve_dy = next_dy;
                while (end + 1 < leg->count)
                {
                    float more_dx,more_dy;
                    nav_travel_delta(leg,end+1,shorten,longitudinal_extra,lateral_leg,lateral_extra,&more_dx,&more_dy);
                    if ((curve_dx != 0 && more_dx != 0 &&
                         ((curve_dx > 0) == (more_dx > 0))) ||
                        (curve_dy != 0 && more_dy != 0 &&
                         ((curve_dy > 0) == (more_dy > 0))))
                    {
                        curve_dx += more_dx;
                        curve_dy += more_dy;
                        ++end;
                    }
                    else break;
                }
                /* 内部扫码拐角保留给下一弯，避免被前一个弯提前占用。 */
                if (!(joined && end + 1 < leg->count && leg->nodes[end] == 5) &&
                    sqrtf(dx*dx + dy*dy) >= 2.0f * path_radius &&
                    sqrtf(curve_dx*curve_dx + curve_dy*curve_dy) >=
                        2.0f * path_radius)
                {
                    slow_corner = leg->nodes[j]==4 ? 1:0;
                    j = end;
                    curved = 1;
                }
            }
        }
#endif
        for (k = i; k <= j; ++k)
        {
            uint8_t edge=nav_edge_index(leg->nodes[k-1],leg->nodes[k]);
            snprintf(hmi_navigation_buffer,sizeof(hmi_navigation_buffer),"N%u>N%u",(unsigned)leg->nodes[k-1]+1,(unsigned)leg->nodes[k]+1);
            hmi_set_text("t3",hmi_navigation_buffer);
            snprintf(hmi_navigation_buffer,sizeof(hmi_navigation_buffer),"b%u.bco=1183",(unsigned)edge+12);hmi_command(hmi_navigation_buffer);
        }
        if(j+1==leg->count) {
#if NAV_CURVE_ENABLED && !NAV_POINT_CALIBRATION_MODE
            if(curved) nav_compensate_raw_arrival(target,&curve_dx,&curve_dy);
            else
#endif
                nav_compensate_raw_arrival(target,&dx,&dy);
            PID_set_arrival_work(nav_prepare_arrival,NAV_ARM_PREPARATION_ACTIVE ? NAV_ARM_ARRIVAL_LEAD_MS:900);
        }
#if NAV_CURVE_ENABLED && !NAV_POINT_CALIBRATION_MODE
        if (curved)
        {
            RoutePathPoint corner_points[3];
            float first_forward,first_lateral,second_forward,second_lateral;
            nav_path_axes(dx,dy,center_through,&first_forward,&first_lateral);
            nav_path_axes(curve_dx,curve_dy,center_through,&second_forward,&second_lateral);
            corner_points[0].x=corner_points[0].y=0;
            corner_points[1].x=first_forward;
            corner_points[1].y=first_lateral;
            corner_points[2].x=first_forward+second_forward;
            corner_points[2].y=first_lateral+second_lateral;
            PID_set_scan_vertex(segment_scan);
            if (!PID_car_move_path_with_corner(corner_points,3,path_radius,
                    nav_heading_target,segment_speed,
                    slow_corner,0,
                    j+1==leg->count ? nav_prepare_arrival:0))
                { nav_require_motion(); safe_stop(&match_stats, "CURVE INVALID"); }
        }
        else
#endif
        if (segment_scan && (dx!=0 || dy!=0)) {
            RoutePathPoint scan_points[2];
            float forward,lateral;
            nav_path_axes(dx,dy,center_through,&forward,&lateral);
            scan_points[0].x=scan_points[0].y=0;
            scan_points[1].x=forward;
            scan_points[1].y=lateral;
            PID_set_scan_vertex(segment_scan);
            if(!PID_car_move_path_with_corner(scan_points,2,0,nav_heading_target,
                    segment_speed,0,0,j+1==leg->count ? nav_prepare_arrival:0))
                { nav_require_motion(); safe_stop(&match_stats,"SCAN PATH INVALID"); }
        }
        else if (dx != 0 || dy != 0) {
            float forward,lateral;
            nav_path_axes(dx,dy,center_through,&forward,&lateral);
            PID_car_move_distance_with_work(forward,lateral,nav_heading_target,
                                            segment_speed,0);
        }
        nav_require_motion();
        for (k = i; k <= j; ++k)
        {
            uint8_t edge=nav_edge_index(leg->nodes[k-1],leg->nodes[k]);
            snprintf(hmi_navigation_buffer,sizeof(hmi_navigation_buffer),"b%u.bco=9227",(unsigned)edge+12);hmi_command(hmi_navigation_buffer);
        }
        nav_current_node = leg->nodes[j];
        nav_step_checkpoint("ROAD END",nav_current_node);
        if(NAV_CENTER_CROSS_SPLIT_TEST && center_through && j+1<leg->count)
            delay_ms1(NAV_CENTER_CROSS_PAUSE_MS);
#if NAV_POINT_CALIBRATION_MODE
        nav_apply_node_trim(nav_current_node);
        nav_point_calibration_pause(nav_current_node);
#endif
        i = j + 1;
    }
    PID_set_center_cross_heading(0);
    nav_mission.cursor += consumed_legs;
    current_station = target;
#if !NAV_POINT_CALIBRATION_MODE
#if !BASIC_MOTION_ONLY && !NAV_ARM_PREPARATION_ACTIVE
    if (target == ST_RAW || target == ST_ROUGH || target == ST_TEMP)
    {
        /* 到站转臂先于底盘最后的IMU转向；前一工位已留下滑台10mm、升降0的收回姿态。 */
        /* 底盘到站期间预热共用摄像头；坐标请求仍须等待底盘和机械臂停稳。 */
        nav_prepare_arrival();
    }
#endif
#if !BASIC_MOTION_ONLY
    /* 纯横向接近没有纵向道路段，此处按固定地图方向追加一次原料区纵向补偿。 */
    if(target==ST_RAW && shorten==0 && longitudinal_extra!=0.0f)
        nav_world_translate(0,nav_points[1].y<nav_points[4].y ?
                               -longitudinal_extra:longitudinal_extra,NAV_TRIM_SPEED);
#endif
    /* 一号扫码到达保持道路0度，省去重复定角，随后直接反向。 */
    if(!(config->start_zone==1 && target==ST_QR)) nav_face_arrival(target);
    nav_apply_node_trim(target_node);
    if(target==ST_RAW && !nav_raw_task_offset_active) {
        float forward,lateral,extra_forward,extra_lateral;
        nav_road_axes((float)NAV_RAW_TASK_X-nav_points[1].x,0,&forward,&lateral);
        nav_road_axes(raw_arrival_extra_x,0,&extra_forward,&extra_lateral);
        forward+=extra_forward;
        lateral+=extra_lateral;
        PID_car_move_distance(forward,lateral,nav_heading_target,NAV_RAW_TASK_LINK_SPEED);
        nav_require_motion();
        nav_raw_task_offset_active=1;
    }
    if (target != ST_START) PID_car_move_distance(-nav_dock_mm[target], 0, nav_heading_target, NAV_DOCK_SPEED);
    nav_require_motion();
    nav_station_motion_ms=pwm_millis();
    /* 回库道路节点只是连接点，不在这里补做准备位阻塞后续斜线。
     * 行驶中回调仍提前转臂、前推；不足部分在最终停车点处理。 */
    if(target!=ST_START) nav_arm_station_prepare(target);
#if BASIC_MOTION_ONLY && NAV_MOTION_STATION_VISION
    if((target==ST_ROUGH || target==ST_TEMP) && !nav_station_visual_align())
        safe_stop(&match_stats,"STATION VIS ERR");
#endif
    if(!(config->start_zone==1 && target==ST_QR))
        nav_step_checkpoint("DOCK END",target_node);
#if !BASIC_MOTION_ONLY
    if (target == ST_RAW || target == ST_ROUGH || target == ST_TEMP)
    {
        uint16_t waited = 0;
        /* 原料坐标请求必须等摄像头转稳；转动中的画面不符合已标定几何关系。 */
        while (!yuantai_motion_done() && waited < 1500)
        {
            delay_ms1(20);
            waited += 20;
        }
        if (!yuantai_motion_done()) safe_stop(&match_stats, "ARM YAW TIMEOUT");
        /* 底盘和摄像头已到位，立即请求第一张定位图，不等下一工位函数。 */
        if (target == ST_RAW)
        {
            uint8_t batch = raw_visit_count++;
            /* 摄像头稳定后可在滑台准备动作尚未结束时请求；先解析扫码报文，避免被坐标覆盖。 */
            raw_request_first(batch);
            arm_wait_push();
        }
        else if (target == ST_TEMP && !STATION_HELD_ALIGNMENT_ENABLED)
        {
            uint8_t command;
            arm_wait_push(); /* 新定位图需在摄像头及滑台停止后采集。 */
            command = temp_visit_count++ == 0 ? '7' : '9';
            Serial_ClearRxPacket();
            Serial_SendByte(command);
            station_prefetched_command = command;
            station_prefetched_corrections = station_heading_corrections;
        }
    }
#endif
#endif
}

static void nav_go(const RouteConfig *config, Station target, uint8_t target_node)
{
    nav_go_path(config,target,target_node,0,1,0);
}

/* 满足条件时连续直行穿过扫码点或走90°圆角；掉头仍停车，图路线边保持不变。 */
static uint8_t nav_join_qr_route(const RouteConfig *config, NavLeg *joined)
{
    const NavLeg *approach;
    const NavLeg *departure;
    NavPoint before, qr, after;
    int32_t in_x,in_y,out_x,out_y,dot,cross;
    uint8_t i;
    if (!config->locked || !nav_mission.valid || nav_mission.cursor != 0 ||
        nav_mission.zone != config->start_zone ||
        nav_mission.mask != config->obstacle_mask ||
        nav_dock_mm[ST_QR] != 0 ||
        nav_node_trims[5].x != 0 || nav_node_trims[5].y != 0)
        return 0;
    approach = &nav_mission.legs[0];
    departure = &nav_mission.legs[1];
    if (approach->count < 2 || departure->count < 2 ||
        approach->nodes[0] != nav_current_node ||
        approach->nodes[approach->count-1] != 5 ||
        departure->nodes[0] != 5 || departure->nodes[departure->count-1] != 1 ||
        approach->count + departure->count - 1 > 9)
        return 0;
    before = nav_points[approach->nodes[approach->count-2]];
    qr = nav_points[5];
    after = nav_points[departure->nodes[1]];
    in_x=qr.x-before.x; in_y=qr.y-before.y;
    out_x=after.x-qr.x; out_y=after.y-qr.y;
    dot=in_x*out_x+in_y*out_y;
    cross=in_x*out_y-in_y*out_x;
    if (!(cross == 0 && dot > 0))
    {
#if NAV_CURVE_ENABLED && !NAV_POINT_CALIBRATION_MODE
        if (dot != 0 || cross == 0 ||
            in_x*in_x+in_y*in_y < 4.0f*NAV_CURVE_RADIUS_MM*NAV_CURVE_RADIUS_MM ||
            out_x*out_x+out_y*out_y < 4.0f*NAV_CURVE_RADIUS_MM*NAV_CURVE_RADIUS_MM)
            return 0;
#else
        return 0;
#endif
    }
    joined->count = approach->count + departure->count - 1;
    for (i=0;i<approach->count;++i) joined->nodes[i]=approach->nodes[i];
    for (i=1;i<departure->count;++i)
        joined->nodes[approach->count+i-1]=departure->nodes[i];
    return 1;
}

uint8_t navigate_start_to_qr(const RouteConfig *config)
{
    NavLeg joined;
    uint8_t continuous_start=NAV_CURVE_ENABLED && !NAV_POINT_CALIBRATION_MODE &&
                             nav_outer_right_arm_active(config->start_zone,
                                                        config->obstacle_mask);
    /* 发车中心为(2250,150)或(2250,2250)，须实车确认。 */
    hmi_show_stats(&match_stats,"TO QR");
    nav_current_node = config->start_zone == 1 ? 2 : 8;
    if (!NAV_FIELD_CALIBRATED) safe_stop(&match_stats, "CAL NEEDED");
    nav_turn(0);
    /* 当前起点2无障碍路线把原出库斜线和后续道路放进同一次运动，
     * 仍经过原道路入口节点，只取消节点处的停车重启。 */
    PID_set_overlap_work(start_projection_restore);
    PID_set_departure_parallel();
#if NAV_POINT_CALIBRATION_MODE
    nav_start_diagonal(nav_points[nav_current_node].x-nav_start_points[config->start_zone-1].x,
                       nav_points[nav_current_node].y-nav_start_points[config->start_zone-1].y);
    nav_apply_node_trim(nav_current_node);
    nav_point_calibration_pause(nav_current_node);
#else
    if(!continuous_start)
        nav_start_diagonal(nav_points[nav_current_node].x-nav_start_points[config->start_zone-1].x,
                           nav_points[nav_current_node].y-nav_start_points[config->start_zone-1].y);
#endif
    /* 视觉关闭时仍合并扫码前后两段，使纯跑图轨迹与正式比赛一致。 */
#if NAV_TASK_SCAN_ENABLED
    Serial_SendByte('q');
#endif
#if !NAV_POINT_CALIBRATION_MODE
    if (nav_join_qr_route(config,&joined))
    {
        /* 经过扫码点时Jetson仍解码采样窗口，离开任务板前请求首个有效任务。 */
#if NAV_TASK_SCAN_ENABLED
        Serial_ClearRxPacket();
        Serial_SendByte('1');
        qr_request_inflight = 1;
        hmi_show_stats(&match_stats,"QR SCANNING");
#endif
        nav_go_path(config,ST_RAW,1,&joined,2,continuous_start);
        return 1;
    }
#endif
#if NAV_POINT_CALIBRATION_MODE
    nav_go(config, ST_QR, 5);
#else
    if(continuous_start) nav_go_path(config,ST_QR,5,0,1,1);
    else nav_go(config, ST_QR, 5);
#endif
    return 0;
}
void raw_prefetch_first(uint8_t batch)
{
#if NAV_PRELOADED_PLACE_TEST
    (void)batch;
#else
    /* 导航已独立启动观察位准备动作，后续只等待剩余动作，不重发两轴目标。 */
    /* 首次到原料区解析任务码后请求颜色；后续到站可提前请求。 */
    if (raw_prefetched_batch != batch) safe_stop(&match_stats, "RAW PREFETCH");
#endif
    move_all(DYNAMIC_GRASP_ENABLED ? RAW_PICK_OBSERVE_PUSH_MM:40.0f, ARM_PUSH_SPEED_RPM, 200, 0, ARM_LIFT_SPEED_RPM, ARM_LIFT_TRANSFER_ACCEL,
             DYNAMIC_GRASP_ENABLED ? RAW_PICK_OBSERVE_YAW_DEG:YAW_RAW_CENTER_ANGLE_DEG, 13);
}
uint8_t raw_take_prefetched_first(uint8_t batch)
{
    uint8_t ready = raw_prefetched_batch == batch;
    raw_prefetched_batch = 0xff;
    return ready;
}
void navigate_qr_to_raw(const RouteConfig *config)
{
    nav_go(config, ST_RAW, 1);
#if !BASIC_MOTION_ONLY && !NAV_POINT_CALIBRATION_MODE
    if (task_plan_ready) raw_prefetch_first(0);
#endif
}
void navigate_raw_to_rough(const RouteConfig *config) { nav_go(config, ST_ROUGH, 7); }
void navigate_rough_to_temp(const RouteConfig *config) { nav_go(config, ST_TEMP, 3); }
void navigate_temp_to_raw(const RouteConfig *config)
{
    nav_go(config, ST_RAW, 1);
#if !BASIC_MOTION_ONLY && !NAV_POINT_CALIBRATION_MODE
    raw_prefetch_first(1);
#endif
}
void navigate_temp_to_start(const RouteConfig *config)
{
    nav_go(config, ST_START, config->start_zone == 1 ? 2 : 8);
    nav_undo_node_trim();
    {
        const NavPoint *center=&nav_start_points[config->start_zone-1];
        const NavPoint *node=&nav_points[nav_current_node];
        float forward,lateral;
        /* 两个发车点均保持当前航向，双轴同步斜线进入各自发车中心。
         * 最后一段仍采用零速停车，不追加位置回补；出库路线独立不变。 */
        nav_road_axes(center->x-node->x,center->y-node->y,&forward,&lateral);
        if(forward!=0 || lateral!=0) {
            PID_set_finish_zero_only(1);
            PID_car_move_distance(forward,lateral,nav_heading_target,NAV_START_SPEED);
            PID_set_finish_zero_only(0);
        }
        nav_require_motion();
        nav_step_checkpoint("START CENTER",nav_current_node);
    }
    nav_arm_station_prepare(ST_START);
    nav_road_reversed=0; /* 进入启停区后才清除任务状态。 */
}

/* 工位粗定位和精定位重试；临时状态由本模块保存。 */
uint8_t align_station_once(uint8_t coarse_command, uint8_t fine_command)
{
    float coarse_x, coarse_y, coarse_move_x, coarse_move_y;
    float fine_x, fine_y, fine_move_x, fine_move_y;
    float gain_x, gain_y;
    float retry_total_x = 0.0f, retry_total_y = 0.0f;
    uint8_t fine_retry = 0,coarse_ready=0;
    float coarse_heading, coarse_camera_x, coarse_camera_y;
    uint8_t coarse_corrections;
    if (!station_acquire_position(coarse_command,&coarse_ready)) return 0;
    /* 每次Jetson回复已确认两个连续圆心读数。 */
    if (!coarse_ready && !wait_serial_message(coarse_command, SERIAL_MSG_POSITION, VISION_TIMEOUT_MS)) return 0;
    if (Serial_RxPacket[8] == '4') { hmi_show_vision_state("COARSE FAIL"); return 0; }
    hmi_show_vision_point("C");
    station_decode_offset(0, &coarse_x, &coarse_y);
    coarse_move_x = station_one_pass_command(coarse_x,
        STATION_INITIAL_MOTION_GAIN, STATION_COARSE_TOLERANCE_MM,
        STATION_COARSE_STEP_MM);
    coarse_move_y = station_one_pass_command(coarse_y,
        STATION_INITIAL_MOTION_GAIN, STATION_COARSE_TOLERANCE_MM,
        STATION_COARSE_STEP_MM);
    if (!nav_camera_adjust(coarse_move_x, coarse_move_y, NAV_COARSE_ALIGN_SPEED)) return 0;
    coarse_heading=nav_heading_target;
    coarse_camera_x=nav_camera_x; coarse_camera_y=nav_camera_y;
    coarse_corrections=station_heading_corrections;
    /* 粗移后精定位读取新的原分辨率圆心；视觉连线角度不改变正式运行的IMU目标。 */
    gain_x=gain_y=STATION_INITIAL_MOTION_GAIN;
    while(1) {
        uint8_t corrections;
        if(!wait_serial_message(fine_command,SERIAL_MSG_POSITION,VISION_TIMEOUT_MS)) return 0;
        if(Serial_RxPacket[8]=='4') {hmi_show_vision_state("FINE CHECK FAIL");return 0;}
        hmi_show_vision_point("F");
        station_decode_offset(1, &fine_x, &fine_y);
        fine_x=station_fine_x_mm(fine_x); fine_y=station_fine_y_mm(fine_y);
        if(fabsf(fine_x)<=STATION_FINE_TOLERANCE_MM &&
           fabsf(fine_y)<=STATION_FINE_TOLERANCE_MM) {
            corrections=station_heading_corrections;
            if(!station_heading_ready()) return 0;
            if(station_heading_corrections==corrections) return 1;
            if(fine_retry>=STATION_FINE_RETRY_MAX) return 0;
            ++fine_retry;continue; /* 陀螺仪纠偏后也须重新采集精定位画面。 */
        }
        if(fine_retry>=STATION_FINE_RETRY_MAX) {hmi_show_vision_state("FINE LIMIT");return 0;}
        if(fine_retry==0 && fabsf(nav_heading_target-coarse_heading)<=0.01f &&
           station_heading_corrections==coarse_corrections &&
           nav_camera_x==coarse_camera_x && nav_camera_y==coarse_camera_y) {
            gain_x=station_one_pass_gain(coarse_x,fine_x,coarse_move_x);
            gain_y=station_one_pass_gain(coarse_y,fine_y,coarse_move_y);
            if(gain_x==0 || gain_y==0) {hmi_show_vision_state("COARSE DIVERGE");return 0;}
        }
        fine_move_x=station_one_pass_command(fine_x,gain_x,STATION_FINE_TOLERANCE_MM,
                                  fine_retry ? STATION_FINE_RETRY_STEP_MM:STATION_FINE_STEP_MM);
        fine_move_y=station_one_pass_command(fine_y,gain_y,STATION_FINE_TOLERANCE_MM,
                                  fine_retry ? STATION_FINE_RETRY_STEP_MM:STATION_FINE_STEP_MM);
        fine_move_x=station_step(fine_move_x,fmaxf(0,STATION_FINE_RETRY_TOTAL_MM-retry_total_x));
        fine_move_y=station_step(fine_move_y,fmaxf(0,STATION_FINE_RETRY_TOTAL_MM-retry_total_y));
        if(fine_move_x==0 && fine_move_y==0) {hmi_show_vision_state("FINE LIMIT");return 0;}
        retry_total_x+=fabsf(fine_move_x);retry_total_y+=fabsf(fine_move_y);
        if(!nav_camera_adjust(fine_move_x,fine_move_y,NAV_FINE_ALIGN_SPEED)) return 0;
        ++fine_retry;
    }
}

/* ALIGN_STATION_RETRY_BEGIN */
uint8_t align_station(uint8_t coarse_command, uint8_t fine_command)
{
    uint8_t attempt;
    move_all(STATION_DETECT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,
             YAW_PROCESS_CENTER_ANGLE_DEG,13);
    /* 首次尝试加一次完整重试；每轮在当前姿态重新识别，不回旧位置，也不复用上轮增益。 */
    for(attempt=0;attempt<2;++attempt) {
        if(attempt) hmi_show_vision_state("ALIGN RETRY");
        if(align_station_once(coarse_command,fine_command)) return 1;
    }
    /* 达到重试上限后按用户设置继续，这是跳过对齐，不代表已经对齐成功。 */
    hmi_show_vision_state("ALIGN SKIP GO");
    return 1;
}
/* ALIGN_STATION_RETRY_END */

static float nav_road_direction(void) { return nav_road_reversed ? -1.0f:1.0f; }

static uint8_t station_acquire_position(uint8_t coarse_command,uint8_t *position_ready)
{
    uint8_t round, searches[2] = {0,0}, retreated = 0;
    *position_ready=0;
    for (round = 0; round < 10; ++round)
    {
        if (!station_heading_ready()) return 0;
        if (station_heading_corrections != station_prefetched_corrections)
            station_prefetched_command = 0;
        if (!wait_serial_message(coarse_command, SERIAL_MSG_POSITION, VISION_TIMEOUT_MS)) return 0;
        if (Serial_RxPacket[8] == '4') {
            if(NAV_STATION_NO_RING_RETREAT_ENABLED && !STATION_HELD_ALIGNMENT_ENABLED && Serial_RxPacket[9]=='N' && !retreated) {
                retreated=1;
                hmi_show_vision_state("NO RING RETREAT");
                if(!nav_camera_adjust(0,-NAV_STATION_NO_RING_RETREAT_MM,NAV_COARSE_ALIGN_SPEED)) return 0;
                continue; /* 运动后重新观察，不能使用旧的对齐结果。 */
            }
            hmi_show_vision_state("LINE NOT FOUND"); return 0;
        }
        if(Serial_RxPacket[8]=='3') {
            float search;
            uint8_t vertical;
            if(!station_search_distance(&search,&vertical)) {
                hmi_show_vision_state("SEARCH DATA ERR"); return 0;
            }
            if(++searches[vertical]>STATION_PAIR_SEARCH_MAX) {
                hmi_show_vision_state("SEARCH LIMIT"); return 0;
            }
            search=station_step(search,STATION_PAIR_SEARCH_STEP_MM);
            hmi_show_vision_state(vertical ? "SEARCH VERTICAL":
                                  (search>0 ? "SEARCH RIGHT":"SEARCH LEFT"));
            if(!nav_camera_adjust(vertical?0:search,vertical?search:0,NAV_COARSE_ALIGN_SPEED)) return 0;
            continue; /* 开始粗定位前重新检测三圆。 */
        }
        if (Serial_RxPacket[9] != 'A')
        { hmi_show_vision_state("LINE VIS VERSION"); return 0; }
        /* 三圆几何仅提供XY坐标，正式航向保持IMU目标，避免相机安装偏角影响车身角度。 */
        *position_ready=1;
        return 1;
    }
    hmi_show_vision_state("LINE NOT READY");
    return 0;
}

static uint8_t nav_camera_adjust(float x, float y, int speed)
{
    if (x == 0.0f && y == 0.0f) return 1;
    if (!station_heading_ready()) return 0;
    /* 四轮相对位置指令先暂存再同步启动；工位平移不叠加道路速度PID，两端检查航向，下一帧测残余XY偏差。 */
    car_move_xy_position(x,y,70,(uint16_t)speed);
    nav_camera_x += x;
    nav_camera_y += y;
    return station_heading_ready();
}
static void nav_leave_station(void)
{
    nav_arm_travel_prepare();
    /* 两批离站先回原道路N2。按当前车身朝向换算，不继承道路倒车标志。 */
    if(current_station==ST_RAW && nav_raw_task_offset_active) {
        float forward,lateral;
        if(tray_clearance_pending) finish_empty_tray_clearance();
        arm_wait_push();
        arm_wait_lift();
        nav_road_axes(NAV_RAW_DEPARTURE_X_MM,0,&forward,&lateral);
        PID_car_move_distance(forward,lateral,nav_heading_target,NAV_RAW_TASK_LINK_SPEED);
        nav_require_motion();
        nav_raw_task_offset_active=0;
    }
    /* 视觉微调在本工位结束；下一道路段按配置距离走，不反向撤销微调量。 */
    nav_camera_x = nav_camera_y = 0;
    /* 外圈随动模式保留工位航向；下一段在起步前选择正向或倒车并核对首切线。
     * 四个工位航向本身已经保证右侧机械臂朝外，不能在这里先转回0°。 */
    if(nav_mission.valid &&
       nav_outer_right_arm_active(nav_mission.zone,nav_mission.mask)) {
        /* nav_go_path已按“当前工位→目标工位”选好正向/倒车。这里不能清零：
         * 粗加工→暂存区需要保留倒车映射，否则车在完成180°到站转向后，
         * 路径首切线会被重新解释为正向并在起步时跑偏。 */
#if !NAV_POINT_CALIBRATION_MODE
        PID_car_move_distance(nav_dock_mm[current_station],0,
                              nav_heading_target,NAV_DOCK_SPEED);
        nav_require_motion();
#endif
        nav_undo_node_trim();
        return;
    }
    nav_road_reversed=NAV_TEMP_REVERSE_DEPARTURE_ENABLED && current_station==ST_TEMP;
#if !NAV_POINT_CALIBRATION_MODE
    PID_car_move_distance(nav_dock_mm[current_station], 0, nav_heading_target, NAV_DOCK_SPEED);
    nav_require_motion();
#endif
    /* 保持默认半圈航向，仅修正小量视觉角度偏移。 */
    nav_undo_node_trim();
    nav_turn(nav_road_reversed ? nav_station_yaw[ST_TEMP]:0);
}

/* ==================== 原料区抓取、车上转运与加工区抓放 ==================== */

/* raw_color_first.h 的实现已在前面定义。 */

/* INLINE_BEGIN rough_pickup_transition.h */
#ifndef ROUGH_PICKUP_TRANSITION_H
#define ROUGH_PICKUP_TRANSITION_H

/* 仅粗加工站内空爪过渡；升降数值向下增大，转臂和滑台移动前应高出最高物块20mm。 */
static uint8_t arm_prepare_rough_pickup(const PlacementPose *released,
                                      const PlacementPose *pickup)
{
    int clearance= released->lift_mm < pickup->lift_mm ?
                   released->lift_mm : pickup->lift_mm;
    if(released->push_mm<=ARM_PARALLEL_PUSH_MIN_MM ||
       pickup->push_mm<=ARM_PARALLEL_PUSH_MIN_MM) return 0;
    /* 保持旧标定正前方两侧各60°的净空区域，角度以当前正前方为基准。 */
    if(fabsf(released->yaw_command_deg-ARM_FORWARD_YAW_DEG)>60.0f ||
       fabsf(pickup->yaw_command_deg-ARM_FORWARD_YAW_DEG)>60.0f) return 0;
    clearance-=ROUGH_TRANSFER_BLOCK_HEIGHT_MM+ROUGH_TRANSFER_CLEARANCE_MM;
    if(clearance<0) clearance=0;
    /* 先竖直抬离刚放下的物块，避免张开的环形爪横收时拖动物块。
     * 保留原有80mm抬升净空；不降低高度，不走穿过中间物块的直线。
     * 两端都是地面工位，空爪随后沿旋转轴圆弧转移，无需先缩到10mm。 */
    move_all(released->push_mm,ARM_PUSH_SPEED_RPM,200,
             clearance,ARM_EMPTY_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,released->yaw_command_deg,13);
    /* 空爪已高于地面物块，可旋转与推出同步；夹着物块或转向车上时不能复用此路径。 */
    move_all(pickup->push_mm,ARM_PUSH_SPEED_RPM,200,
             clearance,ARM_EMPTY_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,pickup->yaw_command_deg,13);
    return 1;
}
#endif

/* INLINE_END rough_pickup_transition.h */

static uint8_t rough_first_pickup_slot, rough_pickup_prepared_slot;
static uint8_t rough_pickup_transition_pending;
/* 仅暂存平放/码垛最后一件：回转完成即离站，径向收回交给离站异步准备。 */
static uint8_t ground_depart_after_yaw;
/* 三圆定位成功后夹起首件；只允许匹配的阶段/槽位消费一次。 */
static uint8_t held_alignment_ready,held_alignment_stage,held_alignment_slot;
static uint8_t tray_platform_for_slot(const uint8_t ground_slots[3], uint8_t slot);

static void complete_last_tray_transfer(float push,int lift,float yaw);
static uint8_t raw_complete_last_tray(uint8_t batch,uint8_t slot,MatchStats *stats,
                                   float push,float lift,float yaw);
static void wait_tray_index(void);
static void place_from_platform(uint8_t platform, uint8_t slot, uint8_t stage,
                                float next_yaw, uint8_t next_platform);
static void retrieve_to_platform(uint8_t platform, uint8_t slot, uint8_t last,
                                 float next_yaw);
static const PlacementPose *placement_slots(uint8_t stage);
static uint8_t placement_pose_ready(const PlacementPose *pose);
static uint8_t placement_stage_ready(uint8_t stage);
static void place_slot(uint8_t slot, uint8_t stage, float next_yaw,
                       uint8_t next_platform);
static void na_impl(uint8_t task,uint8_t last,float next_yaw);
static void na_last(uint8_t task);


/* INLINE_BEGIN arm_motion_async.h */
#ifndef ARM_MOTION_ASYNC_H
#define ARM_MOTION_ASYNC_H
/* 步进轴是否到位依靠保守时间估算，不是编码器反馈；同一轴上一个动作完成后才能接收新目标。 */
/* 回车盘取55mm；从车盘转出只会预备粗加工取回位。
 * 按实际取回姿态查找，不把其他阶段的前推量混入；回停车角则收至10mm。 */
static float arm_station_push_at_yaw(float yaw)
{
    unsigned slot;
    if(fabsf(yaw-placement_tray.yaw_command_deg)<0.1f)
        return placement_tray.push_mm;
    for(slot=0;slot<3;slot++)
        if(fabsf(placement_rough_pickup[slot].yaw_command_deg-yaw)<0.1f)
            return placement_rough_pickup[slot].push_mm;
    return ARM_RETRACT_PUSH_MM;
}

/* 先竖直抬离，再在当前角度达到所需伸出量，随后整段平滑回转。
 * 回转结束才收至目标前推，下降由调用方执行。 */
static void arm_cross_tray(float push,float yaw,float target_yaw,
                           uint16_t push_speed,uint16_t lift_speed)
{
    float target_push=arm_station_push_at_yaw(target_yaw);
    float turn_push=fmaxf(push,target_push);
    if(fabsf(yaw-placement_tray.yaw_command_deg)<0.1f && turn_push>push+0.1f) {
        float lift=arm_lift_command_position();
        /* 仅车盘向外返回：先竖直抬离至少既有取料净空，再合并剩余上抬与外伸。
         * 不用于地面持料或码垛：那些姿态仍须完整抬高后才能径向移动。
         * 不增加中间滑台目标，前推全程单调；回转仍等待两轴完成。 */
        float gate=fmaxf(0.0f,fminf(lift-TRAY_PICKUP_CLEARANCE_MM,
                                   TRAY_PICKUP_TURN_LIFT_MM));
        if(lift>gate)
            move_all(push,push_speed,200,gate,lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
        move_all(turn_push,push_speed,220,0,lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
    } else {
        move_all(push,push_speed,200,0,lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
        move_all(turn_push,push_speed,220,0,lift_speed,240,yaw,13);
    }
    /* move_all内使用现有400度/秒缓起停插值。 */
    move_all(turn_push,push_speed,220,0,lift_speed,240,target_yaw,13);
    /* 上抬和回转仍须完成；不再先收至55mm又收至行驶位。
     * nav_leave_station中的move_all1直接下发收回，底盘无需等待。 */
    if(ground_depart_after_yaw) return;
    move_all(target_push,push_speed,220,0,lift_speed,240,target_yaw,13);
}

static void arm_retract_begin(float push,int lift,float yaw,float folded_yaw,
                                uint16_t push_speed,uint16_t lift_speed)
{
    if(fabsf(yaw-folded_yaw)>0.1f &&
       (fabsf(yaw-placement_tray.yaw_command_deg)<0.1f ||
        fabsf(folded_yaw-placement_tray.yaw_command_deg)<0.1f)) {
        arm_cross_tray(push,yaw,folded_yaw,push_speed,lift_speed);
        return;
    }
    if(push>ARM_PARALLEL_PUSH_MIN_MM) {
        int gate=lift>ARM_YAW_START_LIFT_MM ? ARM_YAW_START_LIFT_MM : lift;
        /* 滑台全程不越过20mm边界，升降可直接到旋转允许高度，无需先停在31mm。 */
        move_all1(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,gate,
                    lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
        arm_wait_lift();
        /* 滑台收回时独立执行剩余升降；旋转仍须等待滑台让出空间，禁止在完全伸出时转臂。 */
        move_all1(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,0,
                    lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
        arm_wait_push();
        move_all1(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,0,
                    lift_speed,ARM_LIFT_TRANSFER_ACCEL,folded_yaw,13);
        arm_wait_lift();
        /* 升降已回到软件零位，可在旋转期间继续收滑台。 */
        move_all1(ARM_RETRACT_PUSH_MM,push_speed,200,0,
                    lift_speed,ARM_LIFT_TRANSFER_ACCEL,folded_yaw,13);
    } else {
        /* 滑台和升降位于禁止并行的角落时，必须依次运动。 */
        move_all(ARM_RETRACT_PUSH_MM,push_speed,200,lift,
                    lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
        if(lift>ARM_YAW_START_LIFT_MM)
            move_all(ARM_RETRACT_PUSH_MM,push_speed,200,ARM_YAW_START_LIFT_MM,
                        lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
        move_all1(ARM_RETRACT_PUSH_MM,push_speed,200,0,
                    lift_speed,ARM_LIFT_TRANSFER_ACCEL,folded_yaw,13);
    }
    /* 离站前两步进轴应完成动作；机械臂抬起并收回后，可随底盘移动继续旋转，不能覆盖未完成的轴目标。 */
    arm_wait_push();
    arm_wait_lift();
}
static void arm_retract_overlap(float push,int lift,float yaw,float folded_yaw,
                                uint16_t push_speed,uint16_t lift_speed)
{
    arm_retract_begin(push,lift,yaw,folded_yaw,push_speed,lift_speed);
    /* 涉及车盘的回转已在arm_cross_tray到达下一动作的前推位置。
     * 不得再收至10mm，否则随后取料又会伸出，造成伸—收—伸。 */
    if(fabsf(yaw-placement_tray.yaw_command_deg)>=0.1f &&
       fabsf(folded_yaw-placement_tray.yaw_command_deg)>=0.1f)
        move_all(ARM_RETRACT_PUSH_MM,push_speed,200,0,lift_speed,ARM_LIFT_TRANSFER_ACCEL,folded_yaw,13);
}
#endif

/* INLINE_END arm_motion_async.h */

#define ARM_RETRACT_ASYNC 1

/* INLINE_BEGIN arm_motion_boundary.h */
#ifndef ARM_MOTION_BOUNDARY_H
#define ARM_MOTION_BOUNDARY_H
#include <math.h>

/* 调用前机械臂已转到目标角，滑台在起始位、升降为0；并行路径始终避开滑台≤20mm且升降≤30mm的区域，路点预留1mm余量。 */
static void arm_approach_pose(float start_push, float push, int lift,
                              float yaw, uint16_t push_speed,
                              uint16_t lift_speed)
{
    if (push > ARM_PARALLEL_PUSH_MIN_MM)
    {
        if (start_push <= ARM_PARALLEL_PUSH_MIN_MM)
            move_all(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,0,
                     lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
        move_all(push,push_speed,200,lift,lift_speed,240,yaw,13);
    }
    else if (lift > ARM_PARALLEL_LIFT_MIN_MM)
    {
        move_all(start_push,push_speed,200,ARM_PARALLEL_LIFT_WAYPOINT_MM,
                 lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
        move_all(push,push_speed,200,lift,lift_speed,240,yaw,13);
    }
    else
    {
        move_all(push,push_speed,200,0,lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
        move_all(push,push_speed,200,lift,lift_speed,240,yaw,13);
    }
}

/* 一般收臂回高位10mm；回车盘停在55mm，从车盘转出则停在下一取回位。 */
static void arm_retract_pose_to_yaw(float push, int lift, float yaw,
                                    float folded_yaw, uint16_t push_speed,
                                    uint16_t lift_speed)
{
#ifdef ARM_RETRACT_ASYNC
    arm_retract_overlap(push,lift,yaw,folded_yaw,push_speed,lift_speed);
#else
    if (push > ARM_PARALLEL_PUSH_MIN_MM)
    {
        int waypoint_lift = lift > ARM_PARALLEL_LIFT_MIN_MM ?
                            ARM_PARALLEL_LIFT_WAYPOINT_MM : lift;
        move_all(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,
                 waypoint_lift,lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
        if (waypoint_lift > ARM_YAW_START_LIFT_MM)
            move_all(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,
                     ARM_YAW_START_LIFT_MM,lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
        /* 滑台停在让位路点，机械臂旋转与升降最后24mm同时进行，然后再收滑台。 */
        move_all(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,0,
                 lift_speed,ARM_LIFT_TRANSFER_ACCEL,folded_yaw,13);
        move_all(ARM_RETRACT_PUSH_MM,push_speed,200,0,lift_speed,ARM_LIFT_TRANSFER_ACCEL,
                 folded_yaw,13);
    }
    else if (lift > ARM_PARALLEL_LIFT_MIN_MM)
    {
        move_all(ARM_RETRACT_PUSH_MM,push_speed,200,
                 ARM_PARALLEL_LIFT_WAYPOINT_MM,lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
        move_all(ARM_RETRACT_PUSH_MM,push_speed,200,
                 ARM_YAW_START_LIFT_MM,lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
        move_all(ARM_RETRACT_PUSH_MM,push_speed,200,0,lift_speed,ARM_LIFT_TRANSFER_ACCEL,
                 folded_yaw,13);
    }
    else
    {
        /* 短行程也可能靠近夹具，不能在任意滑台位置转臂；先收至10mm。 */
        move_all(ARM_RETRACT_PUSH_MM,push_speed,200,lift,
                 lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
        if (lift > ARM_YAW_START_LIFT_MM)
            move_all(ARM_RETRACT_PUSH_MM,push_speed,200,ARM_YAW_START_LIFT_MM,
                     lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
        move_all(ARM_RETRACT_PUSH_MM,push_speed,200,0,lift_speed,ARM_LIFT_TRANSFER_ACCEL,
                 folded_yaw,13);
    }
#endif
}

/* 码垛三个槽位都视为可能已有两层，不依赖123/321等放置顺序。
 * 转臂时的半径必须大于所有物块中心半径+夹爪/物块净空。
 * 前推是滑台读数，净空是实际毫米，必须除以实测传动比例。 */
static float arm_stack_turn_push(float push)
{
    unsigned i;
    float outer=placement_tray.push_mm;
    for(i=0;i<3;i++) {
        outer=fmaxf(outer,placement_temp_flat[i].push_mm);
        outer=fmaxf(outer,placement_temp_stack[i].push_mm);
    }
    return fmaxf(push,outer+STACK_TRANSFER_CLEARANCE_MM/RH_REACH_PER_PUSH);
}

/* 三维持料去程：最高位的物块底高由平放下降量反推，取三槽最小值。
 * 目标槽只有下层，其余槽按两层；不依赖任务顺序，保留10mm竖直余量。
 * 比较固定半径回转+目标射线进入的路线，以1mm滑台分辨率找最小外伸。
 * 这是限定路径族的最短径向行程，不代表任意三维轨迹的全局最优。 */
static float arm_stack_place_push(float start,const PlacementPose *target)
{
    float bottom=placement_temp_flat[0].lift_mm;
    float outer=arm_stack_turn_push(fmaxf(start,target->push_mm));
    float candidate,lo=fminf(ARM_TRAY_YAW_DEG,target->yaw_command_deg);
    float hi=fmaxf(ARM_TRAY_YAW_DEG,target->yaw_command_deg);
    unsigned i;
    for(i=1;i<3;i++) bottom=fminf(bottom,placement_temp_flat[i].lift_mm);
    for(candidate=fmaxf(start,target->push_mm);candidate<outer;candidate+=1.0f) {
        float r=RH_REACH_OFFSET_MM+RH_REACH_PER_PUSH*candidate;
        float end=RH_REACH_OFFSET_MM+RH_REACH_PER_PUSH*target->push_mm;
        uint8_t clear=1;
        for(i=0;i<3;i++) {
            const PlacementPose *o=&placement_temp_stack[i];
            float height=(o==target ? 1.0f:2.0f)*PLACEMENT_BLOCK_STACK_HEIGHT_MM;
            float ro,angle,delta,d,along,side,nearest;
            if(bottom>=height+10.0f) continue;
            ro=RH_REACH_OFFSET_MM+RH_REACH_PER_PUSH*o->push_mm;
            angle=fmaxf(lo,fminf(hi,o->yaw_command_deg));
            delta=(angle-o->yaw_command_deg)*0.01745329252f;
            d=sqrtf(fmaxf(0,r*r+ro*ro-2*r*ro*cosf(delta)));
            delta=(target->yaw_command_deg-o->yaw_command_deg)*0.01745329252f;
            along=ro*cosf(delta);side=ro*sinf(delta);
            nearest=fmaxf(end,fminf(r,along));
            if(d<STACK_TRANSFER_CLEARANCE_MM ||
               hypotf(nearest-along,side)<STACK_TRANSFER_CLEARANCE_MM) {clear=0;break;}
        }
        if(clear) return candidate;
    }
    return outer;
}

/* 下层物块占据进入路径：先在升降最高位伸出，再竖直下降到对应物块上方。 */
static void arm_stack_approach_pose(float push, int lift, float yaw,
                                    uint16_t push_speed, uint16_t lift_speed)
{
    move_all(push,push_speed,200,0,lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
    move_all(push,push_speed,200,lift,lift_speed,240,yaw,13);
}

/* 松爪后竖直脱离本槽，外伸后绕开其他码垛，再回到车盘角。 */
static void arm_stack_retract_pose(float push, int lift, float yaw, float next_yaw,
                                   uint16_t push_speed, uint16_t lift_speed)
{
    float outer=arm_stack_turn_push(push);
    (void)lift;
    /* 开爪后先竖直脱离本槽，随后径向向外退出，再从所有码垛外侧回转。
     * 不得先内收或在本槽半径上横扫；最后一件回停车角同样执行。 */
    move_all(push,push_speed,200,0,lift_speed,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
    move_all(outer,push_speed,220,0,lift_speed,240,yaw,13);
    move_all(outer,push_speed,220,0,lift_speed,240,next_yaw,13);
    if(!ground_depart_after_yaw)
        move_all(fabsf(next_yaw-placement_tray.yaw_command_deg)<0.1f ?
                 placement_tray.push_mm:ARM_RETRACT_PUSH_MM,
                 push_speed,220,0,lift_speed,240,next_yaw,13);
}

#endif

/* INLINE_END arm_motion_boundary.h */

static void complete_last_tray_transfer(float push,int lift,float yaw)
{
    uint16_t waited = 0;
    (void)lift; /* 本动作统一一次竖直升到最高位，再回车盘。 */
    /* 松爪前保持最终目标槽位；颜色优先模式下最后一个物块可能属于任意转盘槽位。 */
    move_all(push,ARM_PUSH_SPEED_RPM,220,0,ARM_LIFT_SPEED_RPM,240,yaw,13);
    arm_retract_begin(push,0,yaw,
                            placement_tray.yaw_command_deg,ARM_FINAL_RETRACT_SPEED_RPM,ARM_LIFT_SPEED_RPM);
    /* 物块松开放到车上后才允许底盘开始导航。 */
    while (!yuantai_motion_done() && waited < 1500)
    { delay_ms1(20); waited += 20; }
    if (!yuantai_motion_done()) safe_stop(&match_stats, "ARM YAW TIMEOUT");
    wait_tray_index();
    move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,
             placement_tray.yaw_command_deg,13);
    move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,TRAY_DROPOFF_LIFT_MM,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,
             placement_tray.yaw_command_deg,13);
    (void)arm_lift_release_ready(); /* 只记录，不拦截开爪。 */
    set_zhuashou_kai(); /* 阻塞到松爪PWM插值完成。 */
    /* 已松爪入盘，立即允许导航；空爪上抬与收回由行驶回调完成。 */
    tray_clearance_pending = 1;
}

/* 物块已在车上，底盘启动后只完成空夹爪收回；抬离前保持当前槽位。 */
void finish_empty_tray_clearance(void)
{
    if (!tray_clearance_pending) return;
    /* 保持当前前推先竖直脱离已放物块；这段与底盘道路运动并行。
     * 不先强制推到55mm，兼容已在高位或已部分收回的入口。 */
    move_all(arm_push_command_position(),ARM_PUSH_SPEED_RPM,220,0,
             ARM_LIFT_SPEED_RPM,240,placement_tray.yaw_command_deg,13);
    move_all(ARM_RETRACT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,240,
             placement_tray.yaw_command_deg,13);
    /* 收前推完成后再索引料盘，避免抬升时长估算偏短导致夹爪扫碰物块。 */
    if(!nav_tray_center_stowed) set_wukuaipingtai_weizhi(1);
    /* 保持取料角，下一站准备直接从这里开始，不绕回73.1度。 */
    tray_clearance_pending = 0;
}

/* 批次抓取、粗加工及暂存动作链；临时状态由本模块保存。 */

static uint8_t raw_complete_last_tray(uint8_t batch,uint8_t slot,MatchStats *stats,
                                   float push,float lift,float yaw)
{
    (void)batch;
    if (slot != 2) return 0;
    complete_last_tray_transfer(push,(int)lift,yaw);
    stats->grasp_ok++;
    hmi_show_stats(stats,0);
    return 1;
}
#define RAW_HEIGHT_LAST_GRASP_COMPLETE(batch,slot,stats,push,lift,yaw) \
    raw_complete_last_tray(batch,slot,stats,push,lift,yaw)
#define RAW_HEIGHT_FIRST_POSITION_READY(batch) raw_take_prefetched_first(batch)
static uint8_t raw_position_failed(void)
{
	uint8_t i;
	/* 绿色颜色编号也为4；只有零坐标的4号报文表示失败。 */
	if (Serial_RxPacket[8] != '4') return 0;
	for (i = 0; i < 8; i ++)
	{
		if (Serial_RxPacket[i] != '0') return 0;
	}
	return 1;
}

#define RAW_HEIGHT_WAIT_TRAY() wait_tray_index()

/* INLINE_BEGIN raw_height_grasp.h */
#ifndef RAW_HEIGHT_GRASP_H
#define RAW_HEIGHT_GRASP_H
#include <math.h>
#include <float.h>
/* arm_motion_boundary.h 的实现已在前面定义。 */
#ifndef RAW_HEIGHT_FIRST_POSITION_READY
#define RAW_HEIGHT_FIRST_POSITION_READY(batch) 0
#endif
#ifndef RAW_HEIGHT_LAST_GRASP_COMPLETE
#define RAW_HEIGHT_LAST_GRASP_COMPLETE(batch,slot,stats,push,lift,yaw) 0
#endif
static uint8_t raw_height_finite(float x) { return x==x && x<=FLT_MAX && x>=-FLT_MAX; }

static uint8_t raw_height_solve(float u,float v,float *push,float *yaw,float *lift)
{
#if RAW_HEIGHT_CALIBRATED
    float denominator,ground_x,ground_y,x,y;
#if !defined(RAW_FULL_FRAME_FIT)
    float cross,previous=0;
    int i,j;
#endif
    if (!raw_height_finite(u)||!raw_height_finite(v)) return 0;
#if defined(RAW_FULL_FRAME_FIT)
    /* 使用实测地面单应映射外推整幅画面。 */
    if (u<0.0f||u>639.0f||v<0.0f||v>479.0f) return 0;
#else
    for(i=0;i<
#if defined(RAW_SAMPLED_HULL_POINTS)
        RAW_SAMPLED_HULL_POINTS
#else
        4
#endif
        ;i++) {
#if defined(RAW_SAMPLED_HULL_POINTS)
        j=(i+1)%RAW_SAMPLED_HULL_POINTS;
        cross=(raw_sampled_hull_uv[j*2]-raw_sampled_hull_uv[i*2])*(v-raw_sampled_hull_uv[i*2+1])-
              (raw_sampled_hull_uv[j*2+1]-raw_sampled_hull_uv[i*2+1])*(u-raw_sampled_hull_uv[i*2]);
#else
        j=(i+1)%4;
        cross=(raw_corner_uv[j*2]-raw_corner_uv[i*2])*(v-raw_corner_uv[i*2+1])-
              (raw_corner_uv[j*2+1]-raw_corner_uv[i*2+1])*(u-raw_corner_uv[i*2]);
#endif
        if(cross!=0) { if(previous*cross<0) return 0; previous=cross; }
    }
#endif
    denominator=raw_ground_h[6]*u+raw_ground_h[7]*v+raw_ground_h[8];
    if(fabsf(denominator)<1e-9f) return 0;
    ground_x=(raw_ground_h[0]*u+raw_ground_h[1]*v+raw_ground_h[2])/denominator;
    ground_y=(raw_ground_h[3]*u+raw_ground_h[4]*v+raw_ground_h[5])/denominator;
    x=RH_CAMERA_X_MM+(ground_x-RH_CAMERA_X_MM)*(RH_CAMERA_HEIGHT_MM-RH_TARGET_HEIGHT_MM)/RH_CAMERA_HEIGHT_MM-RH_PIVOT_X_MM;
    y=RH_CAMERA_Y_MM+(ground_y-RH_CAMERA_Y_MM)*(RH_CAMERA_HEIGHT_MM-RH_TARGET_HEIGHT_MM)/RH_CAMERA_HEIGHT_MM-RH_PIVOT_Y_MM;
    if(y<=0) return 0;
    *push=(sqrtf(x*x+y*y)-RH_REACH_OFFSET_MM)/RH_REACH_PER_PUSH;
    *yaw=fmodf(RH_YAW_CENTER_DEG+RH_YAW_SIGN*atan2f(x,y)*57.295779513f,360.0f);
    if(*yaw<0) *yaw+=360.0f;
#ifdef RH_GRASP_LIFT_MM
    *lift=RH_GRASP_LIFT_MM;
#else
    *lift=(RH_LIFT_ZERO_HEIGHT_MM-RH_TARGET_HEIGHT_MM)*RH_LIFT_PER_MM;
#endif
    return raw_height_finite(*push)&&raw_height_finite(*yaw)&&raw_height_finite(*lift)&&
        *push>=RH_PUSH_MIN_MM&&*push<=RH_PUSH_MAX_MM&&
        *yaw>=RH_YAW_MIN_DEG&&*yaw<=RH_YAW_MAX_DEG&&*lift>=0&&*lift<=135;
#else
    (void)u;(void)v;(void)push;(void)yaw;(void)lift; return 0;
#endif
}

/* 机械臂返回期间可接收下一坐标，但在准备好夹取前不要覆盖串口报文。 */
static uint8_t raw_height_wait_prefetched(void)
{
    while(1) {
        if(Serial_GetRxMessage(SERIAL_MSG_POSITION)) return 1;
        if(Serial_GetRxMessage(SERIAL_MSG_ERROR)) {
            hmi_show_vision_state("VIS ERROR");
            return 0;
        }
        delay_ms1(10);
    }
}

#if RAW_COLOR_FIRST_ENABLED
/* raw_color_first.h 的实现已在前面定义。 */
#ifndef RAW_HEIGHT_WAIT_TRAY
#define RAW_HEIGHT_WAIT_TRAY() ((void)0)
#endif
static RawTrayInventory raw_tray_inventory;

static uint8_t raw_height_collect_ordered(uint8_t batch,const TaskPlan *plan,MatchStats *stats)
{
    uint8_t picked,i,colour,destination; float u,v,push,yaw,lift;
    raw_tray_begin(&raw_tray_inventory,plan->color_order[batch]);
    if(!RAW_HEIGHT_FIRST_POSITION_READY(batch)) {
        move_all(40,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,240,YAW_RAW_CENTER_ANGLE_DEG,13);
        Serial_ClearRxPacket();raw_pending_request(raw_colour_bit(plan->color_order[batch][0]));
    }
    set_zhuashou_kai();
    for(picked=0;picked<3;++picked) {
        /* 每次只请求任务码当前颜色；错误颜色或不可达坐标只能重试，不能跳到后续颜色。 */
        while(1) {
            if(!raw_height_wait_prefetched()) return 0;
            colour=Serial_RxPacket[8]-'0';
            destination=raw_tray_destination(&raw_tray_inventory,colour);
            for(i=0;i<8;++i) if(Serial_RxPacket[i]<'0'||Serial_RxPacket[i]>'9') break;
            if(colour==plan->color_order[batch][picked] && destination==picked+1 && i==8 && Serial_RxPacket[9]=='F' && !raw_position_failed()) {
                u=(Serial_RxPacket[0]-'0')*1000+(Serial_RxPacket[1]-'0')*100+(Serial_RxPacket[2]-'0')*10+Serial_RxPacket[3]-'0';
                v=(Serial_RxPacket[4]-'0')*1000+(Serial_RxPacket[5]-'0')*100+(Serial_RxPacket[6]-'0')*10+Serial_RxPacket[7]-'0';
                if(raw_height_solve(u,v,&push,&yaw,&lift)) break;
            }
            hmi_show_vision_state("RAW RETRY");
            Serial_ClearRxPacket();raw_pending_request(raw_colour_bit(plan->color_order[batch][picked]));
        }
        /* 摄像头和机械臂已离开转盘，可同时转盘定位；下降到转盘前必须等转盘到位。 */
        set_wukuaipingtai_weizhi(destination);
        move_all(40,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,240,yaw,13);
        arm_approach_pose(40.0f,push,(int)lift,yaw,ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
        grip_close_and_wait();
        if(RAW_HEIGHT_LAST_GRASP_COMPLETE(batch,picked,stats,push,lift,yaw)) {
            raw_tray_commit(&raw_tray_inventory,colour);
            return 1;
        }
        arm_retract_pose_to_yaw(push,(int)lift,yaw,placement_tray.yaw_command_deg,
                                ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
        RAW_HEIGHT_WAIT_TRAY();
        move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,
                 placement_tray.yaw_command_deg,13);
        move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,TRAY_DROPOFF_LIFT_MM,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,
                 placement_tray.yaw_command_deg,13);
        (void)arm_lift_release_ready();
        set_zhuashou_kai();raw_tray_commit(&raw_tray_inventory,colour);
        stats->grasp_ok++;hmi_show_stats(stats,0);
        if(picked<2) {
            move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,240,
                     placement_tray.yaw_command_deg,13);
            move_all(40,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,240,YAW_RAW_CENTER_ANGLE_DEG,13);
            Serial_ClearRxPacket();raw_pending_request(raw_colour_bit(plan->color_order[batch][picked+1]));
        }
    }
    move_all(ARM_RETRACT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,240,
             placement_tray.yaw_command_deg,13);
    set_wukuaipingtai_weizhi(1);
    return 1;
}
#endif

static uint8_t raw_height_collect(uint8_t batch, const TaskPlan *plan, MatchStats *stats)
{
    uint8_t slot,i,expected; float u,v,push,yaw,lift;
    if(!RAW_HEIGHT_CALIBRATED) { hmi_show_vision_state("RAW NEED CAL");return 0; }
    if (!placement_tray.confirmed || placement_tray.push_mm < 1.0f ||
        placement_tray.push_mm > 200.0f ||
        TRAY_DROPOFF_LIFT_MM < 0 || TRAY_DROPOFF_LIFT_MM > 135)
    { hmi_show_vision_state("TRAY POSE UNSET"); return 0; }
#if RAW_COLOR_FIRST_ENABLED
    return raw_height_collect_ordered(batch,plan,stats);
#endif
    /* 优先使用导航阶段预取坐标；未预取时先转到原料视野，再请求坐标。 */
    if (!RAW_HEIGHT_FIRST_POSITION_READY(batch)) {
        move_all(40,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,240,YAW_RAW_CENTER_ANGLE_DEG,13);
        Serial_ClearRxPacket();
        Serial_SendByte((uint8_t)('j'+batch*3));
    }
    set_zhuashou_kai();
    for(slot=0;slot<3;slot++) {
        /* j/k/l对应第一批任务颜色，m/n/o对应第二批。 */
        set_wukuaipingtai_weizhi(slot+1);
        if(!raw_height_wait_prefetched()) return 0;
        if(raw_position_failed()) return 0;
        for(i=0;i<8;i++) if(Serial_RxPacket[i]<'0'||Serial_RxPacket[i]>'9') return 0;
        expected=plan->color_order[batch][slot];
        if(Serial_RxPacket[8]!=(uint8_t)('0'+expected)) return 0;
        u=(Serial_RxPacket[0]-'0')*1000+(Serial_RxPacket[1]-'0')*100+(Serial_RxPacket[2]-'0')*10+Serial_RxPacket[3]-'0';
        v=(Serial_RxPacket[4]-'0')*1000+(Serial_RxPacket[5]-'0')*100+(Serial_RxPacket[6]-'0')*10+Serial_RxPacket[7]-'0';
        if(!raw_height_solve(u,v,&push,&yaw,&lift)) { hmi_show_vision_state("RAW UNREACHABLE");return 0; }
        /* 先在安全准备位转到目标角，再推进和升降。 */
        move_all(40,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,240,yaw,13);
        arm_approach_pose(40.0f,push,(int)lift,yaw,ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
        grip_close_and_wait();
        if (RAW_HEIGHT_LAST_GRASP_COMPLETE(batch,slot,stats,push,lift,yaw)) return 1;
        arm_retract_pose_to_yaw(push,(int)lift,yaw,
                                placement_tray.yaw_command_deg,ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
        move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,
                 placement_tray.yaw_command_deg,13);
        move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,TRAY_DROPOFF_LIFT_MM,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,
                 placement_tray.yaw_command_deg,13);
        (void)arm_lift_release_ready();
        set_zhuashou_kai();stats->grasp_ok++;hmi_show_stats(stats,0);
        if(slot<2) {
            move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,240,
                     placement_tray.yaw_command_deg,13);
            move_all(40,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,240,YAW_RAW_CENTER_ANGLE_DEG,13);
            /* 机械臂及摄像头转稳后才请求新坐标，避免转盘或回转途中的画面误判为蓝色。 */
            Serial_ClearRxPacket();
            Serial_SendByte((uint8_t)('j'+batch*3+slot+1));
        }
    }
    /* 原料离站滑台收至10mm；最后放料已在车上角度，不再额外转回原料区。 */
    move_all(ARM_RETRACT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,240,
             placement_tray.yaw_command_deg,13);
    set_wukuaipingtai_weizhi(1);
    return 1;
}
#endif


/* INLINE_END raw_height_grasp.h */

#if DYNAMIC_GRASP_ENABLED || DUAL_CAMERA_CALIBRATION_MODE
#include "dynamic_pick_runtime.h"
#endif
uint8_t collect_batch(uint8_t batch, const TaskPlan *plan, MatchStats *stats)
{
#if DYNAMIC_GRASP_ENABLED
    return dynamic_collect_batch(batch,plan,stats);
#else
    return raw_height_collect(batch,plan,stats);
#endif

}

static void wait_tray_index(void)
{
    uint16_t waited = 0;
    while (!wukuaipingtai_motion_done() && waited < 650)
    {
        delay_ms1(10);
        waited += 10;
    }
    if (!wukuaipingtai_motion_done()) safe_stop(&match_stats, "TRAY INDEX TIMEOUT");
    /* 转盘插值已完成，不再增加固定等待。 */
}

static void place_from_platform(uint8_t platform, uint8_t slot, uint8_t stage,
                                float next_yaw, uint8_t next_platform)
{
	if(held_alignment_ready) {
		if(stage!=held_alignment_stage || slot!=held_alignment_slot)
			safe_stop(&match_stats,"HELD SLOT MISMATCH");
		place_slot(slot,stage,next_yaw,next_platform);
		return;
	}
	/* 上一放置的外圈回程已到车盘取料角、最高位和55mm。
     * 不再55→10→55往返；等待盘索引完成后仅竖直下降。 */
	set_wukuaipingtai_weizhi(platform);
	wait_tray_index(); /* 转盘未停稳时禁止伸出滑台。 */
	move_all(placement_tray.push_mm, ARM_PUSH_SPEED_RPM, 200, 0, ARM_LIFT_SPEED_RPM, ARM_LIFT_TRANSFER_ACCEL,
	         placement_tray.yaw_command_deg, 13);
	move_all(placement_tray.push_mm, ARM_PUSH_SPEED_RPM, 200, TRAY_PICKUP_LIFT_MM, ARM_LIFT_SPEED_RPM, 240,
	         placement_tray.yaw_command_deg, 13);
	grip_close_and_wait();
	place_slot(slot, stage, next_yaw, next_platform);
}

#if STATION_HELD_ALIGNMENT_ENABLED && !BASIC_MOTION_ONLY
/* 先恢复车盘首件槽位，在空爪高位完成三圆定位，再取料。 */
static uint8_t hold_first_station_piece(uint8_t platform,uint8_t slot,uint8_t stage)
{
    if(held_alignment_ready || !placement_stage_ready(stage) ||
       platform<1 || platform>3 || slot<1 || slot>3) return 0;

    /* 到站为空爪高位：料盘换位与前推同时进行，均完成后才定位。 */
    set_wukuaipingtai_weizhi(platform);
    move_all1(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,
              placement_tray.yaw_command_deg,13);
    arm_wait_push();
    arm_wait_lift();
    wait_tray_index();
    /* 先在空爪高位完成定位，成功后才下降取首件。 */
    if(!nav_station_visual_align()) return 0;
    move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,TRAY_PICKUP_LIFT_MM,
             ARM_LIFT_SPEED_RPM,240,placement_tray.yaw_command_deg,13);
    grip_close_and_wait();
    /* 只抬离车盘净空，剩余上抬交给放置入口与前推并行。 */
    move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,TRAY_PICKUP_TURN_LIFT_MM,
             ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,placement_tray.yaw_command_deg,13);
    held_alignment_stage=stage;
    held_alignment_slot=slot;
    held_alignment_ready=1;
    return 1;
}

#endif

static uint8_t station_prepare_first_piece(uint8_t platform,uint8_t slot,uint8_t stage,
                                          uint8_t coarse,uint8_t fine)
{
#if STATION_HELD_ALIGNMENT_ENABLED && !BASIC_MOTION_ONLY
    (void)coarse;
    (void)fine;
    return hold_first_station_piece(platform,slot,stage);
#else
    (void)platform;
    (void)slot;
    (void)stage;
    return align_station(coarse,fine);
#endif
}

static void retrieve_to_platform(uint8_t platform, uint8_t slot, uint8_t last,
                                 float next_yaw)
{
	set_wukuaipingtai_weizhi(platform);
    if (last) na_last(slot);
    else na_impl(slot,0,next_yaw);
}

uint8_t process_rough(uint8_t batch, const TaskPlan *plan, MatchStats *stats)
{
	uint8_t i;
	hmi_show_stats(stats, (batch == 0) ? "ROUGH B1" : "ROUGH B2");
	if (!station_prepare_first_piece(tray_platform_for_slot(plan->rough_slot[batch],
             plan->rough_slot[batch][0]),plan->rough_slot[batch][0],PLACE_STAGE_ROUGH,'7','8')) return 0;
	/* 正常导航到站时已完成收臂并预转；旧节点标定模式不做机械臂预转。 */
#if NAV_POINT_CALIBRATION_MODE && !STATION_HELD_ALIGNMENT_ENABLED
	move_all(ARM_RETRACT_PUSH_MM, 1000, 200, 0, 1000, 200,
	         YAW_PROCESS_CENTER_ANGLE_DEG, 13);
#endif
	rough_first_pickup_slot=plan->rough_slot[batch][0];
	rough_pickup_prepared_slot=0;
    rough_pickup_transition_pending=0;
	/* 自动运行前，槽位姿态必须已实测确认。 */
	if (!placement_stage_ready(PLACE_STAGE_ROUGH))
	{ hmi_show_vision_state("ROUGH POSE UNSET"); return 0; }
	for (i = 0; i < 3; i ++)
	{
		uint8_t slot=plan->rough_slot[batch][i];
		uint8_t platform=tray_platform_for_slot(plan->rough_slot[batch],slot);
		float next_yaw = i == 2 ?
			placement_rough_pickup[rough_first_pickup_slot - 1].yaw_command_deg :
			placement_tray.yaw_command_deg;
        uint8_t next_platform = i == 2 ?
            tray_platform_for_slot(plan->rough_slot[batch],rough_first_pickup_slot) :
            tray_platform_for_slot(plan->rough_slot[batch],plan->rough_slot[batch][i+1]);
        rough_pickup_transition_pending = i == 2;
		place_from_platform(platform, slot,
		                    PLACE_STAGE_ROUGH, next_yaw, next_platform);
		stats->rough_place_ok ++;
		hmi_show_stats(stats, 0);
	}
	for (i = 0; i < 3; i ++)
	{
        uint8_t slot=plan->rough_slot[batch][i];
        uint8_t platform=tray_platform_for_slot(plan->rough_slot[batch],slot);
		float next_yaw = i < 2 ?
			placement_rough_pickup[plan->rough_slot[batch][i + 1] - 1].yaw_command_deg :
			placement_tray.yaw_command_deg;
		retrieve_to_platform(platform, slot, i == 2, next_yaw);
		stats->grasp_ok ++;
		hmi_show_stats(stats, 0);
	}
    /* 三块物料都放到车上后才离站。 */
    nav_depart_after_last_piece();
	return 1;
}

uint8_t place_first_batch(const TaskPlan *plan, MatchStats *stats)
{
	uint8_t i;
	if (!placement_stage_ready(PLACE_STAGE_TEMP_FLAT))
	{ hmi_show_vision_state("TEMP POSE UNSET"); return 0; }
	hmi_show_stats(stats, "TEMP FLAT");
	if (!station_prepare_first_piece(tray_platform_for_slot(plan->temp_slot,plan->temp_slot[0]),
             plan->temp_slot[0],PLACE_STAGE_TEMP_FLAT,'7','8')) return 0;
	for (i = 0; i < 3; i ++)
	{
		uint8_t slot=plan->temp_slot[i];
		uint8_t platform=tray_platform_for_slot(plan->temp_slot,slot);
		uint8_t next_platform=i==2 ? 1 :
			tray_platform_for_slot(plan->temp_slot,plan->temp_slot[i+1]);
		ground_depart_after_yaw = i == 2;
		place_from_platform(platform, slot, PLACE_STAGE_TEMP_FLAT,
		                    placement_tray.yaw_command_deg,
		                    next_platform);
		ground_depart_after_yaw = 0;
		stats->temp_flat_ok ++;
		hmi_show_stats(stats, 0);
	}
	/* 最后一件已松爪、抬高并回转到位；剩余收前推与离站并行。 */
	nav_depart_after_last_piece();
	return 1;
}

uint8_t stack_second_batch(const TaskPlan *plan, MatchStats *stats)
{
	uint8_t i;
	uint8_t ground_slots[3];
	if (!placement_stage_ready(PLACE_STAGE_TEMP_STACK))
	{ hmi_show_vision_state("STACK POSE UNSET"); return 0; }
	hmi_show_stats(stats, "TEMP STACK");
	/* 第二批每种颜色堆放在第一批同色物块上。 */
	for(i=0;i<3;++i)
		ground_slots[i]=plan->temp_slot_by_color[plan->color_order[1][i]];
	if (!station_prepare_first_piece(tray_platform_for_slot(ground_slots,ground_slots[0]),
             ground_slots[0],PLACE_STAGE_TEMP_STACK,'9','0')) return 0;
	for (i = 0; i < 3; i ++)
	{
		uint8_t slot=ground_slots[i];
		uint8_t platform=tray_platform_for_slot(ground_slots,slot);
		uint8_t next_platform=i==2 ? 1 :
			tray_platform_for_slot(ground_slots,ground_slots[i+1]);
		ground_depart_after_yaw = i == 2;
		place_from_platform(platform, slot, PLACE_STAGE_TEMP_STACK,
		                    i == 2 ? YAW_HOME_ANGLE_DEG : placement_tray.yaw_command_deg,
		                    next_platform);
		ground_depart_after_yaw = 0;
		stats->stack_ok ++;
		hmi_show_stats(stats, 0);
	}
	nav_depart_after_last_piece();
	return 1;
}

void safe_stop(const MatchStats *stats, const char *reason)
{
    char diagnostic[32];
	car_move(0, 0, 0);
	TIM_SetCompare1(TIM3, 0);
    PID_motion_diagnostics();
	hmi_show_stats(stats, reason);
    snprintf(diagnostic,sizeof(diagnostic),"~FAULT:%.20s\n",reason);
    Serial_SendString(diagnostic);
	while (1)
	{
		LED_Toggle2();
		delay_ms1(500);
	}
}

/* 动态视觉预测与PWM插值使用同一个闭合时长；实际接触时刻仍须实测标定。 */
void grip_close_timed(unsigned close_ms)
{
    set_zhuashou_Angle(GRIP_CLOSE_COMMAND_ANGLE, (float)close_ms);
}

/* 动态抓取不等待PWM：由运行状态机继续接收三轴跟随指令。 */
void grip_close_start(unsigned close_ms)
{
    zhuashou_start_angle(GRIP_CLOSE_COMMAND_ANGLE, close_ms);
}
int grip_close_done(void) { return zhuashou_motion_done(); }
void grip_close_cancel(void) { zhuashou_hold_current(); }
/* V5恢复不阻塞收包；重复恢复包由状态机去重。 */
void grip_open_start(void) { zhuashou_start_angle(GRIP_OPEN_COMMAND_ANGLE_DEG, GRIP_OPEN_TIME_MS); }

void grip_close_and_wait(void)
{
	/* 夹爪0°直接对应PWM计数500，不加角度偏置。 */
	set_zhuashou_Angle(GRIP_CLOSE_COMMAND_ANGLE, GRIP_CLOSE_TIME_MS);
}

/* 仅查询寄存器，不修改PWM或GPIO设置。 */
const char *grip_pwm_readback(int selector)
{
	static char result[14];
	uint32_t before;
	uint8_t enabled,mode,af;
	if(selector==1)
		snprintf(result,sizeof(result),"S%04uN%05u",(unsigned int)TIM2->PSC,(unsigned int)TIM2->ARR);
	else if(selector==2)
	{
		before=TIM2->CNT;delay_ms1(2);
		snprintf(result,sizeof(result),"TICK%u",(unsigned int)(before!=TIM2->CNT));
	}
	else
	{
		enabled=(RCC->APB1ENR&RCC_APB1ENR_TIM2EN)&&
		        (TIM2->CR1&TIM_CR1_CEN)&&(TIM2->CCER&TIM_CCER_CC2E);
		mode=(uint8_t)((GPIOA->MODER>>2)&3);
		af=(uint8_t)((GPIOA->AFR[0]>>4)&15);
		snprintf(result,sizeof(result),"P%04uE%uM%uA%u",(unsigned int)TIM2->CCR2,
		         (unsigned int)enabled,(unsigned int)mode,(unsigned int)af);
	}
	return result;
}

/* Each stage owns a calibrated three-slot table; unknown stages have no pose. */
static const PlacementPose *placement_slots(uint8_t stage)
{
    switch (stage) {
    case PLACE_STAGE_ROUGH:      return placement_rough_flat;
    case PLACE_STAGE_TEMP_FLAT:  return placement_temp_flat;
    case PLACE_STAGE_TEMP_STACK: return placement_temp_stack;
    default:                     return 0;
    }
}

static uint8_t placement_pose_ready(const PlacementPose *pose)
{
	return pose && pose->confirmed == 1 &&
	       pose->push_mm >= 1.0f && pose->push_mm <= 200.0f &&
	       pose->lift_mm >= 0 && pose->lift_mm <= 135 &&
	       pose->yaw_command_deg >= 0.0f && pose->yaw_command_deg <= 360.0f &&
	       pose->push_mm == pose->push_mm &&
	       pose->yaw_command_deg == pose->yaw_command_deg;
}

static uint8_t placement_stage_ready(uint8_t stage)
{
	const PlacementPose *poses = placement_slots(stage);
	uint8_t slot;
	if (!placement_pose_ready(&placement_tray) || !poses ||
	    TRAY_DROPOFF_LIFT_MM < 0 || TRAY_DROPOFF_LIFT_MM > 135) return 0;
    if(stage==PLACE_STAGE_TEMP_STACK &&
       (RH_REACH_PER_PUSH<=0 || arm_stack_turn_push(placement_tray.push_mm)>RH_PUSH_MAX_MM)) return 0;
	for (slot = 0; slot < 3; ++slot)
	{
		if (!placement_pose_ready(&poses[slot])) return 0;
		if (stage == PLACE_STAGE_ROUGH &&
		    !placement_pose_ready(&placement_rough_pickup[slot])) return 0;
	}
	return 1;
}

/* 平放仍使用原路径；码垛须在全部高层物块外侧回转，再沿目标射线进入。 */
static float arm_turn_to_place(const PlacementPose *pose,uint8_t stage)
{
    float push=arm_push_command_position();
    float turn_push=fmaxf(push,pose->push_mm);
    float lift=arm_lift_command_position();
    if(stage==PLACE_STAGE_TEMP_STACK) turn_push=arm_stack_place_push(push,pose);
    /* 先按已有8mm取料净空竖直抬离车盘；不把已在高位的夹爪往下降。
     * 余下上抬和向外前推同时启动，两个轴均结束后才回转。 */
    if(lift>TRAY_PICKUP_TURN_LIFT_MM)
        move_all(push,ARM_PUSH_SPEED_RPM,220,TRAY_PICKUP_TURN_LIFT_MM,
                 ARM_LIFT_SPEED_RPM,240,placement_tray.yaw_command_deg,13);
    move_all(turn_push,ARM_PUSH_SPEED_RPM,220,0,ARM_LIFT_SPEED_RPM,240,
             placement_tray.yaw_command_deg,13);
    /* 步进轴已经完成伸出；只有放置回转加长缓起停，不影响回收。 */
    arm_place_yaw(pose->yaw_command_deg);
    return turn_push;
}

static void place_slot(uint8_t slot, uint8_t stage, float next_yaw,
                       uint8_t next_platform)
{
	const PlacementPose *poses = placement_slots(stage);
	const PlacementPose *pose;
	if (!poses || slot < 1 || slot > 3 || !placement_stage_ready(stage))
		safe_stop(&match_stats, "PLACE POSE UNSET");
	pose = &poses[slot - 1];
    Serial_Printf("~PLACE:STAGE%u:SLOT%u:FROM%.2f:P%.2f:L%d:Y%.2f\n",
        stage,slot,arm_push_command_position(),pose->push_mm,pose->lift_mm,pose->yaw_command_deg);
    if(held_alignment_ready) {
        held_alignment_ready=0;
        /* 提前预约下一槽位，TIM2仍在越过防碰角后才启动料盘。
         * 不等整段回转结束后再预约，料盘可与剩余转臂/放料并行。 */
        if(next_platform) set_wukuaipingtai_after_arm_yaw(next_platform,TRAY_INDEX_ARM_CLEAR_YAW_DEG);
        arm_turn_to_place(pose,stage);
    } else {
    /* 放置入口统一完成8mm竖直脱盘，余下上抬与外伸并行。 */
	/* 机械臂向外转到实际120°后，TIM2才启动转盘，避免已抓物块撞上下一物块。 */
	if (next_platform) set_wukuaipingtai_after_arm_yaw(next_platform,
                                      TRAY_INDEX_ARM_CLEAR_YAW_DEG);
    /* 从实测车盘取料位外伸避让，转向地面槽位。 */
    arm_turn_to_place(pose,stage);
    }
    /* 平放恢复前推/下降并行；码垛先在高位对准下层物块。 */
    if(stage==PLACE_STAGE_TEMP_STACK) {
        arm_stack_approach_pose(pose->push_mm,pose->lift_mm,pose->yaw_command_deg,
                                ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
    } else {
        arm_approach_pose(arm_push_command_position(),pose->push_mm,pose->lift_mm,
                         pose->yaw_command_deg,ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
    }
    (void)arm_lift_release_ready(); /* 只记录，不拦截开爪。 */
    set_zhuashou_kai();
	/* 粗加工最后放置直接过渡到第一次地面取回；其他放置和暂存松爪仍正常收臂。 */
    if(stage==PLACE_STAGE_ROUGH && rough_pickup_transition_pending) {
        rough_pickup_transition_pending=0;
        if(rough_first_pickup_slot>=1 && rough_first_pickup_slot<=3 &&
           arm_prepare_rough_pickup(pose,&placement_rough_pickup[rough_first_pickup_slot-1])) {
            rough_pickup_prepared_slot=rough_first_pickup_slot;
            return;
        }
    }
	/* 松爪插值完成后立即收回。 */
    if(stage==PLACE_STAGE_TEMP_STACK) {
        arm_stack_retract_pose(pose->push_mm,pose->lift_mm,pose->yaw_command_deg,next_yaw,
                              ARM_PUSH_SPEED_RPM,ARM_EMPTY_LIFT_SPEED_RPM);
    } else if(ground_depart_after_yaw) {
        /* 最后一件已松爪：高位外伸回转完成即交给离站，收前推不再阻塞底盘。 */
        arm_cross_tray(pose->push_mm,pose->yaw_command_deg,next_yaw,
                       ARM_PUSH_SPEED_RPM,ARM_EMPTY_LIFT_SPEED_RPM);
    } else
        arm_retract_pose_to_yaw(pose->push_mm,pose->lift_mm,
                                pose->yaw_command_deg,next_yaw,
                                ARM_PUSH_SPEED_RPM,ARM_EMPTY_LIFT_SPEED_RPM);
}

static void na_impl(uint8_t task,uint8_t last,float next_yaw)
{
	const PlacementPose *pose;
	if (task < 1 || task > 3 || !placement_stage_ready(PLACE_STAGE_ROUGH))
		safe_stop(&match_stats, "PICK POSE UNSET");
	pose = &placement_rough_pickup[task - 1];
	/* 最后一次粗加工放置可能已把空爪移到首个取回位上方，直接下降，不重复回最高位。 */
    if(rough_pickup_prepared_slot==task) {
        rough_pickup_prepared_slot=0;
        move_all(pose->push_mm,ARM_PUSH_SPEED_RPM,200,pose->lift_mm,
                 ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,pose->yaw_command_deg,13);
    } else {
        rough_pickup_prepared_slot=0;
        /* 上一个回程已在外圈转到本槽角度；不要再110→10→槽位。
         * 保持已下发的滑台位置，完成高位/回转后直接到取料位上方。 */
        move_all(arm_push_command_position(),ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,pose->yaw_command_deg,13);
        arm_approach_pose(arm_push_command_position(),pose->push_mm,pose->lift_mm,
                          pose->yaw_command_deg,ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
    }
	grip_close_and_wait();
	if (task == 2) delay_ms1(ROUGH_CENTER_GRIP_SETTLE_MS);
    if (last)
    {
        complete_last_tray_transfer(pose->push_mm,pose->lift_mm,
                            pose->yaw_command_deg);
        return;
    }
    arm_retract_pose_to_yaw(pose->push_mm,pose->lift_mm,
                            pose->yaw_command_deg,placement_tray.yaw_command_deg,
                            ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
	wait_tray_index();
	move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,
	         placement_tray.yaw_command_deg,13);
	move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,TRAY_DROPOFF_LIFT_MM,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,
	         placement_tray.yaw_command_deg,13);
	(void)arm_lift_release_ready(); /* 只记录，不拦截开爪。 */
    set_zhuashou_kai();
	/* 松爪插值完成后立即收回。 */
	/* 空爪抬离转盘并达到旋转门槛后，转向下一地面取料位；其余升降同时回0。 */
	arm_retract_pose_to_yaw(placement_tray.push_mm,TRAY_DROPOFF_LIFT_MM,
	                        placement_tray.yaw_command_deg,next_yaw,
	                        ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
}

static void na_last(uint8_t task) { na_impl(task,1,placement_tray.yaw_command_deg); }

static uint8_t tray_platform_for_slot(const uint8_t ground_slots[3], uint8_t slot)
{
    uint8_t i;
    for(i=0;i<3;++i) if(ground_slots[i]==slot) return i+1;
    return 0;
}

/* ==================== 网页放置标定 ==================== */


#if PLACEMENT_CALIBRATION_MODE

static int calibration_decode(const uint8_t *p, char *op, int *value);
static void calibration_reply(const uint8_t *request, const char *status);
static int calibration_arm_yaw_from_pwm(void);
static int calibration_arm_yaw_tenths_from_pwm(void);
static const char *calibration_arm_pose_status(uint8_t prepared, uint8_t push_baseline,
                                               int push_offset_mm, int lift_mm);
static const char *calibration_arm_pwm_status(void);
static const char *calibration_arm_precise_status(int push_offset_tenths);
static void calibration_push_to_tenths_profile(int *offset_tenths, int target_tenths,
                                               uint16_t speed,uint8_t accel,uint16_t settle);
static void calibration_push_to_tenths(int *offset_tenths,int target_tenths);

/* G帧，15字节载荷：两位序号+操作+正负号+三位整数，例如01X+010。
 * 放置整段动作和小步微调；R为实际舵机输出角度。
 * 主循环执行动作，UART中断只收包。上电不移动，不自动闭爪。 */
static int calibration_decode(const uint8_t *p, char *op, int *value)
{
    uint8_t i;
    if (p[0]<'0'||p[0]>'9'||p[1]<'0'||p[1]>'9') return 0;
    if (p[3]!='+' && p[3]!='-') return 0;
    for (i=4;i<7;i++) if (p[i]<'0'||p[i]>'9') return 0;
    for (i=7;i<15;i++) if (p[i]!=0) return 0;
    *op=(char)p[2];
    *value=(p[4]-'0')*100+(p[5]-'0')*10+p[6]-'0';
    if (p[3]=='-') *value=-*value;
    return 1;
}

static void calibration_reply(const uint8_t *request, const char *status)
{
    uint8_t i;
    char payload[16];
    snprintf(payload,sizeof(payload),"%c%c%s",request[0],request[1],status);
    for (i=0;i<15;i++) Serial_TxPacket[i]=0;
    for (i=0;i<15 && payload[i];i++) Serial_TxPacket[i]=(uint8_t)payload[i];
    Serial_SetTxType((uint8_t)'G');
    Serial_SendPacket();
}

/* 机械臂旋转轴为TIM2的CCR4；直接读取输出PWM寄存器，不在标定协议中另存一套角度。 */
static int calibration_arm_yaw_from_pwm(void)
{
    int compare=(int)TIM2->CCR4;
    int angle=((compare-500)*360+1000)/2000;
    if (angle<0) angle=0;
    if (angle>360) angle=360;
    return angle;
}

/* PWM角度分辨率约0.18°，回报其实际值并保留一位小数。 */
static int calibration_arm_yaw_tenths_from_pwm(void)
{
    int compare=(int)TIM2->CCR4;
    int angle=((compare-500)*3600+1000)/2000;
    if (angle<0) angle=0;
    if (angle>3600) angle=3600;
    return angle;
}

static const char *calibration_arm_pose_status(uint8_t prepared, uint8_t push_baseline,
                                               int push_offset_mm, int lift_mm)
{
    static char text[14];
    if (!prepared || !push_baseline) return "NOT READY";
    snprintf(text,sizeof(text),"P%+04dL%03dY%03d",
             RAW_DEBUG_READY_PUSH_MM+push_offset_mm,lift_mm,
             calibration_arm_yaw_from_pwm());
    return text;
}

static const char *calibration_arm_pwm_status(void)
{
    static char text[14];
    snprintf(text,sizeof(text),"W%04uY%03d",(unsigned int)TIM2->CCR4,
             calibration_arm_yaw_from_pwm());
    return text;
}

static const char *calibration_arm_precise_status(int push_offset_tenths)
{
    static char text[14];
    snprintf(text,sizeof(text),"T%+05dA%04d",
             RAW_DEBUG_READY_PUSH_MM*10+push_offset_tenths,
             calibration_arm_yaw_tenths_from_pwm());
    return text;
}

/* 先取整绝对目标脉冲，避免反复0.1mm点动产生累计舍入误差。 */
static void calibration_push_to_tenths_profile(int *offset_tenths, int target_tenths,
                                               uint16_t speed,uint8_t accel,uint16_t settle)
{
    int absolute_tenths=RAW_DEBUG_READY_PUSH_MM*10+target_tenths;
    if (absolute_tenths<0 || absolute_tenths>2000)
    { hmi_show_vision_state("PUSH RANGE");
    while(1){} }
    float old_pulses=(float)(*offset_tenths)*RAW_DEBUG_PUSH_PULSES_PER_MM/10.0f;
    float new_pulses=(float)target_tenths*RAW_DEBUG_PUSH_PULSES_PER_MM/10.0f;
    int old_rounded=(int)(old_pulses>=0?old_pulses+0.5f:old_pulses-0.5f);
    int new_rounded=(int)(new_pulses>=0?new_pulses+0.5f:new_pulses-0.5f);
    int delta=new_rounded-old_rounded;
    uint32_t pulses=(uint32_t)(delta<0?-delta:delta);
    if (pulses)
    {
        Emm_V5_Pos_Control(6,delta>0?0:1,speed,accel,pulses,0,0);
        delay_ms1((int)shengjiang_move_delay((float)pulses,accel,speed));
        if(settle) delay_ms1(settle);
    }
    *offset_tenths=target_tenths;
}

static void calibration_push_to_tenths(int *offset_tenths,int target_tenths)
{
    calibration_push_to_tenths_profile(offset_tenths,target_tenths,300,100,300);
}


#if DUAL_CAMERA_CALIBRATION_MODE
static const char *dual_calibration_chassis(char op,int value)
{
    uint32_t sequence,stamp;float yaw;
    static char text[14];
#if STATIC_RAW_PICK_DEBUG_MODE
    /* 原地试抓只允许查询IMU，拒绝所有底盘点动。 */
    if(op!='I') return "CHASSIS LOCK";
#endif
    if(!(((op=='X'||op=='Y') && value!=0 && value>=-20 && value<=20) ||
         (op=='W' && value!=0 && value>=-50 && value<=50) || (op=='I' && value==0))) return "RANGE";
    imu_scan(fAcc,fGyro,fAngle);imu_yaw_sample(&yaw,&sequence,&stamp);
    if(!sequence || (uint32_t)(pwm_sample_millis()-stamp)>250 || !isfinite(yaw) || fabsf(yaw)>180.1f)
        return "IMU INVALID";
    if(op=='I') {snprintf(text,sizeof(text),"Y%+05d",(int)roundf(yaw*10));return text;}
    nav_set_heading_reference(yaw);
    if(op=='W') {
        yaw+=(float)value/10;
        while(yaw>180)yaw-=360;while(yaw< -180)yaw+=360;
        if(!nav_turn_checked(yaw)) {car_move(0,0,0);return "YAW FAILED";}
    } else PID_car_move_distance(op=='X'?(float)value:0,op=='Y'?(float)value:0,
                                 nav_heading_target,NAV_START_SPEED);
    car_move(0,0,0);
    return PID_motion_error()==MOTION_OK?"DONE":"MOTION FAILED";
}
#endif

void placement_calibration_run(void)
{
    uint8_t request[15], last_request[15], i;
    uint8_t have_last=0, prepared=0, bulk_tenth=0;
    char op;
    int value, push_offset_tenths=0;
#if DUAL_CAMERA_CALIBRATION_MODE
    int baseline_lift_mm=-1;
    uint8_t lift_only_ready=0;
#endif
    int push_limit_mm=25;
    int lift_mm=0;
    uint8_t push_baseline=0;
    const char *status;
    car_move(0,0,0);
    hmi_show_vision_state("PLACEMENT CAL");
    /* 保持当前朝向，不在标定入口自动转动车身。 */
    /* Jetson标定入口负责停止正式视觉。三圆锁角模式上电输出155.2°，
     * 此处不自动移动升降/前推；显式P指令才执行准备位动作。 */
    push_limit_mm=RAW_DEBUG_PUSH_LIMIT_MM;
#if DUAL_CAMERA_CALIBRATION_MODE
    hmi_show_vision_state(STATIC_RAW_PICK_DEBUG_MODE ? "STATIC PICK" : "DUAL CAMERA CAL");
#else
    hmi_show_vision_state("RAW GRAB MANUAL");
#endif
    Serial_ClearRxPacket();
    while (1)
    {
        HMI_RoutePacket packet;
        if (HMI_TakeRoutePacket(&packet)) screen_imu_handle(&packet);
        if (!Serial_GetRxMessage((uint8_t)'G')) { delay_ms1(10);
        continue; }
        for (i=0;i<15;i++) request[i]=Serial_RxPacket[i];
        if (!calibration_decode(request,&op,&value))
        { calibration_reply(request,"FORMAT");
        continue; }
        /* 相同序号只能重发同一请求，避免超时重试导致重复移动。 */
        if (have_last && request[0]==last_request[0] && request[1]==last_request[1])
        {
            calibration_reply(request,memcmp(request,last_request,15)==0?status:"SEQ ERR");
            continue;
        }
        status="RANGE";
        if (op=='s' && value==0) status=STATIC_RAW_PICK_DEBUG_MODE?"STATIC PICK V1":"ROUTE MODE";
        else if (op=='Q' && value==0)
        {
#if DUAL_CAMERA_CALIBRATION_MODE
            status="DUAL CAM V1";
#else
            status="RAW GRAB V7";
#endif
        }
#if THREE_CIRCLE_FIXED_YAW_ACTIVE
        /* 三圆采样必须保持相机回转外参。明确拒绝改角/动态试抓，
         * 不静默改写目标后假报DONE；查询、基准及升降/前推仍可使用。
         * B会设置前方角且重新建立推杆基准，因此也禁止。 */
        else if(op=='j'||op=='w'||op=='r'||op=='R'||op=='Z'||op=='d'||op=='B')
            status="YAW LOCKED";
#endif
#if DUAL_CAMERA_CALIBRATION_MODE
        /* 重装回转舵机后的独立点动：不调用准备位，不移动其它轴。
         * q只读PWM；j以0.1度为单位，每次最多5度。PWM不是实测机械角。
         * 实物空间由操作者确认；点动后废弃旧准备位，禁止沿用其几何关系。 */
        /* e0查询独立升降；e1采用人工确认的最高位，不输出电机指令。
         * l仅在该基准已确认后点动，保持前推、回转和整臂准备状态独立。 */
        /* 独立前推：u读取，k采用实测坐标(整毫米)，g相对点动(0.1mm)。
         * 不调用准备位、不改变升降；未知前推必须先人工建立基准。 */
        else if(op=='u' && value==0)
        {
            static char push_text[8];
            if(push_baseline) {
                snprintf(push_text,sizeof(push_text),"P%04d",(int)roundf(arm_push_command_position()*10));
                status=push_text;
            } else status="PUSH UNSET";
        }
        else if(op=='k' && value>=0 && value<=(STATIC_RAW_PICK_DEBUG_MODE?200:999) &&
                arm_axes_motion_done() && yuantai_motion_done() && zhuashou_motion_done())
        {
            arm_adopt_push_position((float)value);
            push_offset_tenths=value*10-RAW_DEBUG_READY_PUSH_MM*10;
            push_baseline=1;prepared=0;baseline_lift_mm=-1;status="DONE";
        }
        /* 限位探索每次20mm以内，不套用正式抓取的190mm行程限制。 */
        else if(op=='g' && value!=0 && value>=-200 && value<=200 && push_baseline &&
                arm_axes_motion_done() && yuantai_motion_done() && zhuashou_motion_done())
        {
            int target=(int)roundf(arm_push_command_position()*10)+value;
            if(target>=0 && target<=(STATIC_RAW_PICK_DEBUG_MODE?2000:9999)) {
                double wait_ms=arm_push_limit_step(target/10.0f);
                if(wait_ms<0.0) {status="RANGE";}
                else {
                prepared=0;
                delay_ms1((int)wait_ms);
                delay_ms1(300);
                push_offset_tenths=target-RAW_DEBUG_READY_PUSH_MM*10;status="DONE";
                }
            }
        }
        /* 夹爪c查询CCR2，v小步调角，单位0.1度。270度是PWM换算范围，
         * 不是机构可用范围；仅允许人工逐步试角，不执行整段自动开合。 */
        else if(op=='c' && value==0)
        {
            static char grip_text[14];
            unsigned int pwm=(unsigned int)TIM2->CCR2;
            if(pwm>=500 && pwm<=2500) {
                snprintf(grip_text,sizeof(grip_text),"W%04uA%04d",pwm,
                         (int)roundf((pwm-500)*2700.0f/2000.0f));
                status=grip_text;
            }
        }
        else if(op=='v' && value!=0 && value>=-50 && value<=50 &&
                arm_axes_motion_done() && yuantai_motion_done() && zhuashou_motion_done())
        {
            int pwm=(int)TIM2->CCR2;
            float target=(pwm-500)*270.0f/2000.0f+value/10.0f;
            if(pwm>=500 && pwm<=2500 && target>=0 && target<=270) {
                unsigned int waited=0;
                prepared=0;
                zhuashou_start_angle(target,600);
                while(!zhuashou_motion_done() && waited<2000) {delay_ms1(10);waited+=10;}
                if(!zhuashou_motion_done()) {zhuashou_hold_current();status="GRIP TIMEOUT";}
                else status="DONE";
            }
        }
        else if(op=='e' && value==0)
        {
            static char lift_text[8];
            if(lift_only_ready) {snprintf(lift_text,sizeof(lift_text),"L%03d",lift_mm);status=lift_text;}
            else status="LIFT UNSET";
        }
        else if(op=='e' && value==1 && yuantai_motion_done() && arm_axes_motion_done())
        {
            lift_mm=0;arm_adopt_lift_position(0);
            lift_only_ready=1;prepared=0;baseline_lift_mm=-1;status="DONE";
        }
        else if(op=='l' && lift_only_ready && value>=0 && value<=RAW_DEBUG_LIFT_MAX_MM &&
                value-lift_mm>=-10 && value-lift_mm<=10 && yuantai_motion_done() && arm_axes_motion_done())
        {
            delay_ms1((int)shengjiang_control(value,300,100));
            delay_ms1(300);lift_mm=value;status="DONE";
        }
        else if(op=='q' && value==0)
        {
            static char yaw_text[14];
            snprintf(yaw_text,sizeof(yaw_text),"W%04uA%04d",(unsigned int)TIM2->CCR4,
                     calibration_arm_yaw_tenths_from_pwm());
            status=yaw_text;
        }
        /* 常用回转位直接引用现有标定参数；只转臂，不自动收臂/升降。
         * 人工确认整条扫掠路径后使用；90度/秒平滑转动，避免大角度猛转。 */
        else if(op=='w' && value>=1 && value<=3 &&
                yuantai_motion_done() && arm_axes_motion_done() && zhuashou_motion_done())
        {
            float target=value==1?ARM_HOME_YAW_DEG:(value==2?ARM_TRAY_YAW_DEG:ARM_FORWARD_YAW_DEG);
            unsigned int waited=0;
            prepared=0;
            set_yuantai_rate(target,90.0f);
            while(!yuantai_motion_done() && waited<8000) {delay_ms1(10);waited+=10;}
            status=yuantai_motion_done()?"DONE":"YAW TIMEOUT";
        }
        else if(op=='j' && value!=0 && value>=-50 && value<=50)
        {
            int target=calibration_arm_yaw_tenths_from_pwm()+value;
            if(target>=0 && target<=3600 && yuantai_motion_done())
            {
                uint16_t waited=0;
                prepared=0;
                set_yuantai_calibration_angle((float)target/10.0f);
                while(!yuantai_motion_done() && waited<2000)
                { delay_ms1(10); waited+=10; }
                status=yuantai_motion_done()?"DONE":"YAW TIMEOUT";
            }
        }
        /* 专用标定单次试抓：从人工确认的当前姿态开始，成功后保持夹持。
         * 复用正式动态追踪，禁止在这里自动入库、开爪或启动底盘路线。 */
        /* 人工测量后建立软件坐标，不驱动任何轴、不套用旧准备角。
         * h先暂存升降基准，E+b提交前推基准，防止只改一个轴便进入试验。 */
        else if(op=='h' && value>=0 && value<=135 && yuantai_motion_done())
        { baseline_lift_mm=value;prepared=0;status="DONE"; }
        else if(op=='b' && value>=0 && value<=200 && value*10+bulk_tenth<=2000 &&
                baseline_lift_mm>=0 && yuantai_motion_done())
        {
            lift_mm=baseline_lift_mm;baseline_lift_mm=-1;
            push_offset_tenths=value*10+bulk_tenth-RAW_DEBUG_READY_PUSH_MM*10;
            arm_adopt_feedback_position((float)value+bulk_tenth/10.0f,(float)lift_mm);
            push_baseline=prepared=1;status="DONE";
        }
        else if(op=='t' && value==0) status="TRIAL V1";
        /* 只读能力查询：避免新标定界面误用旧的连续追踪试抓固件。 */
        else if(op=='j' && value==0) status=RAW_INDEXED_STOP_PICK?"INDEXED V5":"LEGACY V4";
        else if(op=='d' && value>=1 && value<=6)
        {
            float p,z,a;
            if(!prepared || !push_baseline || !yuantai_motion_done() ||
               arm_push_command_position()<(RAW_INDEXED_STOP_PICK?1:25) || arm_push_command_position()>200 ||
               arm_yaw_estimated_deg()<ARM_FORWARD_YAW_DEG-50.0f ||
               arm_yaw_estimated_deg()>ARM_FORWARD_YAW_DEG+50.0f)
                status="NOT READY";
            else {
                uint8_t ok=dynamic_pick_one((uint8_t)value,&p,&z,&a);
                push_offset_tenths=(int)roundf((p-RAW_DEBUG_READY_PUSH_MM)*10.0f);
                lift_mm=(int)roundf(z);
                /* 失败时不能沿用不确定的机械基准继续叠加动作。 */
                if(!ok) prepared=0;
                status=ok?"DONE":"TRIAL ABORT";
            }
        }
        else if(op=='X'||op=='Y'||op=='W'||op=='I') status=dual_calibration_chassis(op,value);
#endif
        else if(op=='A'&&value==0)
            status="CAL MANUAL";
        else if(op=='H'&&value>=0&&value<=2)
            status=grip_pwm_readback(value);
        else if(op=='V'&&value==0)
            status=calibration_arm_pose_status(prepared,push_baseline,
                (push_offset_tenths>=0?(push_offset_tenths+5)/10:(push_offset_tenths-5)/10),lift_mm);
        else if(op=='V'&&value==1)
            status=calibration_arm_pwm_status();
        else if(op=='V'&&value==2)
            status=calibration_arm_precise_status(push_offset_tenths);
        else if(op=='E'&&value==-1) status="BULK V1";
        else if(op=='E'&&value>=0&&value<=9)
        { bulk_tenth=(uint8_t)value;
        status="DONE"; }
        else if(op=='N'&&prepared&&push_baseline&&value>=1&&value<=200&&
                value*10+bulk_tenth<=2000&&
                value*10+bulk_tenth-RAW_DEBUG_READY_PUSH_MM*10>=-push_limit_mm*10&&
                value*10+bulk_tenth-RAW_DEBUG_READY_PUSH_MM*10<=push_limit_mm*10)
        {
            calibration_push_to_tenths_profile(&push_offset_tenths,
                value*10+bulk_tenth-RAW_DEBUG_READY_PUSH_MM*10,ARM_PUSH_SPEED_RPM,200,0);
            status="DONE";
        }
        else if(op=='M'&&prepared&&push_baseline&&value>=0&&value<=RAW_DEBUG_LIFT_MAX_MM)
        {
            int wait_ms=(int)shengjiang_control(value,ARM_LIFT_SPEED_RPM,200);
            if(wait_ms>0) delay_ms1(wait_ms);
            lift_mm=value;
            status="DONE";
        }
        else if(op=='Z'&&prepared&&push_baseline&&value>=0&&value<=360&&
                value*10+bulk_tenth<=3600&&lift_mm<25&&
                RAW_DEBUG_READY_PUSH_MM*10+push_offset_tenths<=ARM_RETRACT_PUSH_MM*10)
        {
            uint16_t waited=0;
            set_yuantai_Angle((float)value+bulk_tenth/10.0f,900.0f);
            while(!yuantai_motion_done()&&waited<1500)
            { delay_ms1(10);
            waited+=10; }
            status=yuantai_motion_done()?"DONE":"YAW TIMEOUT";
        }
        else if(op=='K'&&value==0) status="STATION V1";
        else if(op=='K'&&(value==1||value==2))
        {
            if(!prepared || !push_baseline || lift_mm!=0 ||
               RAW_DEBUG_READY_PUSH_MM*10+push_offset_tenths>100)
                status="ARM NOT SAFE";
            else
            {
                uint8_t attempt,aligned=0;
                /* 以手动停车时的IMU航向为基准，随后按三圆连线调整到平行。 */
                imu_scan(fAcc,fGyro,fAngle);
                if(fAngle[2]!=fAngle[2] || fabsf(fAngle[2])>360.0f)
                { calibration_reply(request,"IMU INVALID");
                continue; }
                nav_set_heading_reference(fAngle[2]);
                station_prefetched_command=0;
                for(attempt=0;attempt<2 && !aligned;++attempt)
                    aligned=align_station_once(value==1?'7':'9',value==1?'8':'0');
                car_move(0,0,0);
                /* 标定必须区分真正对齐与正式运行中的跳过继续，不能把失败当成功。 */
                status=aligned?"ALIGN OK":"ALIGN FAILED";
            }
        }
        else if (op=='U' && prepared && value>=0 && value<=200 &&
                 value-RAW_DEBUG_READY_PUSH_MM>=-push_limit_mm &&
                 value-RAW_DEBUG_READY_PUSH_MM<=push_limit_mm)
        {
            /* U命令按整数mm，f命令按0.1mm点动。 */
            int target=(value-RAW_DEBUG_READY_PUSH_MM)*10;
            while (push_offset_tenths!=target)
            {
                int step=target-push_offset_tenths;
                if (step>50) step=50;
                if (step<-50) step=-50;
                calibration_push_to_tenths(&push_offset_tenths,push_offset_tenths+step);
            }
            status="DONE";
        }
        else if (op=='T' && value==0 && prepared && lift_mm==0 &&
                 RAW_DEBUG_GRAB_HEIGHT_MM>0 &&
                 RAW_DEBUG_GRAB_HEIGHT_MM<=RAW_DEBUG_LIFT_MAX_MM)
        {
            set_zhuashou_kai();
            while (lift_mm<RAW_DEBUG_GRAB_HEIGHT_MM)
            {
                int target=lift_mm+10;
                if (target>RAW_DEBUG_GRAB_HEIGHT_MM) target=RAW_DEBUG_GRAB_HEIGHT_MM;
                delay_ms1((int)shengjiang_control(target,300,100));
                delay_ms1(300);
                lift_mm=target;
            }
            grip_close_and_wait();
            status="DONE";
        }
        else if (op=='B' && value==0)
        {
            /* 采用当前真实伸出位置，只设置旋转角，不调用绝对平推。 */
            if (!push_baseline)
            {
                push_baseline=1;
                push_offset_tenths=0;
                set_yuantai_Angle(ARM_FORWARD_YAW_DEG,1000);
                delay_ms1(1200);
            }
            status="DONE";
        }
        else if (op=='L' && prepared && push_baseline && value>=0 && value<=200 &&
                 push_offset_tenths>=-value*10 && push_offset_tenths<=value*10)
        {
            /* 操作者确认实际剩余行程后设置；不移动，不重置累计偏移。 */
            push_limit_mm=value;
            status="DONE";
        }
        else if (op=='F' && push_baseline && value>=-5 && value<=5 &&
                 RAW_DEBUG_READY_PUSH_MM*10+push_offset_tenths+value*10>=0 &&
                 RAW_DEBUG_READY_PUSH_MM*10+push_offset_tenths+value*10<=2000 &&
                 push_offset_tenths+value*10>=-push_limit_mm*10 &&
                 push_offset_tenths+value*10<=push_limit_mm*10)
        {
            /* 独立相对点动；不能将轮边距离当成pingtui_control绝对行程。 */
            calibration_push_to_tenths(&push_offset_tenths,push_offset_tenths+value*10);
            status="DONE";
        }
        else if (op=='f' && push_baseline && value>=-50 && value<=50 && value!=0 &&
                 RAW_DEBUG_READY_PUSH_MM*10+push_offset_tenths+value>=0 &&
                 RAW_DEBUG_READY_PUSH_MM*10+push_offset_tenths+value<=2000 &&
                 push_offset_tenths+value>=-push_limit_mm*10 &&
                 push_offset_tenths+value<=push_limit_mm*10)
        {
            calibration_push_to_tenths(&push_offset_tenths,push_offset_tenths+value);
            status="DONE";
        }
        else if (op=='D' && push_baseline && value>=0 &&
                 value<=RAW_DEBUG_LIFT_MAX_MM &&
                 value-lift_mm>=-10 && value-lift_mm<=10)
        {
            /* 仅升降，不调用move_all，保留真实前推位置。基准须在上位0。 */
            delay_ms1((int)shengjiang_control(value,300,100));
            delay_ms1(300);
            lift_mm=value;
            if (lift_mm>=40) prepared=1;
            status="DONE";
        }
        else if (op=='P' && value==0 &&
                 1)
        {
            set_zhuashou_kai();
            if (!push_baseline)
            {
                delay_ms1(move_all1((float)RAW_DEBUG_READY_PUSH_MM,1000,100,0,1000,100,
                                   RAW_DEBUG_YAW_COMMAND_DEG,13));
                push_baseline=1;
                push_offset_tenths=0;
                lift_mm=0;
            }
            else
            {
                while (lift_mm>0)
                {
                    int target=lift_mm-10;
                    if (target<0) target=0;
                    delay_ms1((int)shengjiang_control(target,300,100));
                    delay_ms1(300);
                    lift_mm=target;
                }
                while (push_offset_tenths!=0)
                {
                    int step=-push_offset_tenths;
                    if (step>50) step=50;
                    if (step<-50) step=-50;
                    calibration_push_to_tenths(&push_offset_tenths,push_offset_tenths+step);
                }
                set_yuantai_Angle(RAW_DEBUG_YAW_COMMAND_DEG,1000);
                delay_ms1(1200);
            }
            delay_ms1(500);
            prepared=1;
            status="DONE";
        }
        else if (op=='R' && prepared && value>=0 && value<=360 &&
                 value-calibration_arm_yaw_from_pwm()>=-5 &&
                 value-calibration_arm_yaw_from_pwm()<=5)
        {
            set_yuantai_Angle((float)value,1000);
            delay_ms1(1200);
            status="DONE";
        }
        else if (op=='J' && prepared && value>=1 && value<=3 && push_baseline &&
                 lift_mm==0 &&
                 RAW_DEBUG_READY_PUSH_MM*10+push_offset_tenths<=ARM_RETRACT_PUSH_MM*10)
        {
            /* 机械臂抬起并收回后才允许转盘定位。 */
            uint16_t waited=0;
            set_wukuaipingtai_weizhi(value);
            while (!wukuaipingtai_motion_done() && waited<650)
            { delay_ms1(10);
            waited+=10; }
            status=wukuaipingtai_motion_done()?"DONE":"TRAY TIMEOUT";
        }
        else if (op=='r' && prepared && value>=-50 && value<=50 && value!=0 &&
                 calibration_arm_yaw_tenths_from_pwm()+value>=0 &&
                 calibration_arm_yaw_tenths_from_pwm()+value<=3600)
        {
            set_yuantai_Angle((float)(calibration_arm_yaw_tenths_from_pwm()+value)/10.0f,1000);
            delay_ms1(1200);
            status="DONE";
        }
        else if (op=='O' && value==0)
        { set_zhuashou_kai();
        status="DONE"; }
        else if (op=='C' && prepared && value==0)
        { grip_close_and_wait();
        status="DONE"; }
        else if (op=='S' && value==0)
        { car_move(0,0,0);
        status="DONE"; }
        if(op!='E') bulk_tenth=0;
        for (i=0;i<15;i++) last_request[i]=request[i];
        have_last=1;
        calibration_reply(request,status);
        hmi_show_vision_state(status);
    }
}

#endif
