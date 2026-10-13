#ifndef ROBOT_INTERNAL_H
#define ROBOT_INTERNAL_H
#include "stm32f4xx.h"
#include "usart.h"
#include "delay.h"
#include "board.h"
#include "Emm_V5.h"
#include <math.h>
#include "raw_grab_config.h"
#include "navigation_config.h"
#include "placement_config.h"
#include "uart6_ckp.h"
#include "Serial.h"
#include "yyb_move.h"
#include "imu.h"
#include "PWM.h"
#include "LED.h"
#include "OLED.h"
#include "swith.h"
#include "pid.h"
#include "usart5.h"
#include "wit_c_sdk.h"
#include "exti.h"
#include <string.h>
#include "robot_build_config.h"
#include "start_projection_config.h"
#include "servo_motion_profile.h"

#define YAW_HOME_ANGLE_DEG 52.9f
#define YAW_RAW_CENTER_ANGLE_DEG 180.0f
#define YAW_RAW_POSITION2_ANGLE_DEG (YAW_RAW_CENTER_ANGLE_DEG + 17.0f)
#define YAW_RAW_POSITION3_ANGLE_DEG (YAW_RAW_CENTER_ANGLE_DEG - 17.0f)
#define YAW_PROCESS_CENTER_ANGLE_DEG 182.0f
#define GRIP_CLOSE_COMMAND_ANGLE 0.0f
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

/* Shared match state; module scratch remains private. */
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

/* Cross-module application calls. Driver calls keep their existing headers. */
void robot_run(void);
void start_projection_prepare(void);
void start_projection_restore(void);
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
uint8_t wait_vision_and_start_zone2(RouteConfig *config);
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
const char *grip_pwm_readback(int selector);
void placement_calibration_run(void);
#define set_zhuashou_he() grip_close_and_wait()
#endif
