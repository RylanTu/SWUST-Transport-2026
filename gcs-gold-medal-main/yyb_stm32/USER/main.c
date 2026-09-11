#include "stm32f4xx.h"
#include "usart.h"
#include "delay.h"
#include "board.h"
#include "Emm_V5.h"

/* Temporary commissioning mode: navigation motion only, no Jetson vision,
 * QR recognition, station alignment, pickup or placement. Set to 0 to restore
 * the complete competition workflow. */
#define BASIC_MOTION_ONLY 1
/* Stationary recognition commissioning: 0 disables; choose 'K' QR, 'B' barcode,
 * 'G' planar shape, 'D' digits, 'T' text, 'C' color, 'O' 3D model.
 * Nonzero takes precedence over motion mode and never starts the route. */
#define VISION_RECOGNITION_TEST 0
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

#define VISION_TIMEOUT_MS 20000U
#define QR_TIMEOUT_MS 25000U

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

//x减物块右移（从外侧往内看）//y+物块往地图内侧走
#define  x_center_red       955
#define  y_center_red		519

#define  x_center_green		955
#define  y_center_green		519

#define  x_center_blue		955
#define  y_center_blue		519

char tjcstr[100];
int acc[4];
float direct_x = 0;
float direct_y = 0;
float distance_wukuai = 150;
float x_origin = 0;
float y_origin = 0;
int task[6]; //存储颜色信息
int ypcode[6]; //存储颜色信息
float angle = 0;

void transfer_position_wukuai(uint8_t task_choose,float distance,uint8_t color);
void transfer_position_sehuan(uint8_t fenbian_choose,uint8_t task_num);

void fangzhi(uint8_t task); //色环位置放置物块
void fangzhi_maduo(uint8_t task);  //码垛位置放置物块
void na(uint8_t task);   //色环位置拿物块

void yuantai_na(uint8_t task);//圆盘位置拿物块
void yuantai_na1(uint8_t task);//圆盘位置拿物块，识别就位
void yuantai_na2(uint8_t task);//圆盘位置拿物块，识别到物块静止，此时抓取

void wait_send_shumeipai(uint8_t message,uint16_t time);
void clear_ckp(void);
void jixie_reset(void);

static void robot_init_2026(void);
static uint8_t wait_serial_message(uint8_t command, uint8_t expected_type, uint32_t timeout_ms);
static uint8_t parse_task_plan(TaskPlan *plan);
static void hmi_set_text(const char *component, const char *text);
static void hmi_show_route_config(const RouteConfig *config);
static void hmi_show_task(const TaskPlan *plan);
static void hmi_show_stats(const MatchStats *stats, const char *stage);
static void hmi_show_vision_point(const char *tag);
static void hmi_show_vision_state(const char *state);
static uint8_t wait_route_config(RouteConfig *config);
static void navigate_start_to_qr(const RouteConfig *config);
static void navigate_qr_to_raw(const RouteConfig *config);
static void navigate_raw_to_rough(const RouteConfig *config);
static void navigate_rough_to_temp(const RouteConfig *config);
static void navigate_temp_to_raw(const RouteConfig *config);
static void navigate_temp_to_start(const RouteConfig *config);
static uint8_t align_station(uint8_t coarse_command, uint8_t fine_command);
static uint8_t collect_batch(uint8_t batch, const TaskPlan *plan, MatchStats *stats);
static void place_from_platform(uint8_t platform, uint8_t slot, uint8_t stack);
static void retrieve_to_platform(uint8_t platform, uint8_t slot);
static uint8_t process_rough(uint8_t batch, const TaskPlan *plan, MatchStats *stats);
static uint8_t place_first_batch(const TaskPlan *plan, MatchStats *stats);
static uint8_t stack_second_batch(const TaskPlan *plan, MatchStats *stats);
static void safe_stop(const MatchStats *stats, const char *reason);

char message[] = "Hello, BT - 04 from STM32F407!\r\n";

static RouteConfig route_config = {1, 0, 0};
static TaskPlan task_plan;
static MatchStats match_stats;
static Station current_station = ST_START;
static uint8_t vision_online = 0;

static void robot_init_2026(void)
{
	delay_init(168);
	board_init();
    ChassisFeedback_Init();
	LED_Init();
	OLED_Init();
	Timer6_Init();
	PWM_Init();
	uart5_init(9600);
	uart6_init(9600);
	Serial_Init();
	Swith_Init();
	imu_init();
	PIDInit();
	Key_EXTI_Init();
	clear_ckp();
	dianji_move_flag = 1;
	TIM_SetCompare1(TIM3, 0);
	HMI_UnlockRouteConfig();
	Serial_ClearRxPacket();
}

static void hmi_set_text(const char *component, const char *text)
{
	char command[128];
	/* text may point to tjcstr; keep the output buffer independent. */
	snprintf(command, sizeof(command), "%s.txt=\"%s\"", component, text);
	HMISends(command);
	HMISendb(0xff);
}

static void hmi_show_route_config(const RouteConfig *config)
{
	snprintf(tjcstr, sizeof(tjcstr), "S%u B%06X",
		(unsigned int)config->start_zone,
		(unsigned int)config->obstacle_mask);
	hmi_set_text("t3", tjcstr);
}

static void hmi_show_task(const TaskPlan *plan)
{
	hmi_set_text("t0", plan->raw_code);
}

static void hmi_show_stats(const MatchStats *stats, const char *stage)
{
	if (stage != 0) hmi_set_text("t1", stage);
	snprintf(tjcstr, sizeof(tjcstr), "G%u R%u F%u S%u",
		(unsigned int)stats->grasp_ok,
		(unsigned int)stats->rough_place_ok,
		(unsigned int)stats->temp_flat_ok,
		(unsigned int)stats->stack_ok);
	hmi_set_text("t2", tjcstr);
}

static void hmi_show_vision_state(const char *state)
{
	hmi_set_text("t3", state);
}

static uint8_t vision_position_valid(void)
{
	uint8_t i;
	for (i = 0; i < 8; i ++)
	{
		if ((Serial_RxPacket[i] < '0') || (Serial_RxPacket[i] > '9')) return 0;
	}
	return 1;
}

static void hmi_show_vision_point(const char *tag)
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
	snprintf(tjcstr, sizeof(tjcstr), "%s %u,%u", tag, (unsigned)x, (unsigned)y);
	hmi_set_text("t3", tjcstr);
}

static uint8_t wait_serial_message(uint8_t command, uint8_t expected_type, uint32_t timeout_ms)
{
	uint32_t waited = 0;
	Serial_ClearRxPacket();
	Serial_SendByte(command);
	while (waited < timeout_ms)
	{
		if (Serial_GetRxMessage(expected_type) != 0)
		{
			return 1;
		}
		if ((Serial_RxFlag != 0) && (Serial_RxType == SERIAL_MSG_ERROR))
		{
			Serial_GetRxFlag();
			hmi_show_vision_state("VIS ERROR");
			return 0;
		}
		delay_ms1(10);
		waited += 10;
	}
	hmi_show_vision_state("VIS TIMEOUT");
	return 0;
}

static uint8_t vision_query(uint32_t timeout_ms)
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

static uint8_t parse_task_plan(TaskPlan *plan)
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

/* ROUTE_GRAPH_TEST_BEGIN: 9 junctions + 12 selectable road midpoints.
 * Conservative topology model, not obstacle-footprint collision detection.
 * Floyd dynamic programming runs ONLY on confirmation while parked.
 */
#define NAV_NODE_COUNT 9U
#define NAV_EDGE_COUNT 12U
#define NAV_MASK_ALL 0x001FFFFFUL
#define NAV_LEG_COUNT 8U
#define NAV_INF 0xFFFFU
typedef struct { int16_t x,y; } NavPoint;
static const NavPoint nav_points[9] = {
	{275,275},
	{1200,275},
	{2125,275},
	{275,1200},
	{1200,1200},
	{2125,1200},
	{275,2125},
	{1200,2125},
	{2125,2125}
};
/* Bits 0..8: junctions. Bits 9..20: these road midpoints. */
static const uint8_t nav_edges[12][2] = {
    {0,1},{1,2},{3,4},{4,5},{6,7},{7,8},
    {0,3},{1,4},{2,5},{3,6},{4,7},{5,8}
};
typedef struct { uint8_t count, nodes[9]; } NavLeg;
typedef struct {
    NavLeg legs[NAV_LEG_COUNT];
    uint32_t mask, preview, total_mm;
    uint16_t sequence;
    uint8_t zone, valid, cursor;
} NavMission;
static NavMission nav_mission;
/* Static scratch avoids using the small embedded stack. */
static uint16_t nav_dist[9][9];
static uint8_t nav_next[9][9];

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
static uint8_t nav_prepare_mission(uint8_t zone,uint32_t mask,uint16_t sequence)
{
    const uint8_t stops[7]={5,1,7,3,1,7,3};
    uint8_t i,j,from,to,edge;
    nav_mission.valid=0;nav_mission.cursor=0;
    nav_mission.preview=0;nav_mission.total_mm=0;
    if((zone!=1 && zone!=2) || (mask & ~NAV_MASK_ALL)) return 0;
    nav_floyd(mask);
    from=zone==1?2:8;
    for(i=0;i<NAV_LEG_COUNT;++i)
    {
        to=i<7?stops[i]:(zone==1?2:8);
        if(!nav_extract(from,to,&nav_mission.legs[i])) return 0;
        nav_mission.total_mm+=nav_dist[from][to];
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

/* PRESTART_TEST_BEGIN: pure state machine, no motion or screen I/O.
 * Replies: 0 edited, 1 ready, 2 no route, 3 freeze request,
 * 4 start committed, 5 timeout/unfreeze, 6 confirm required; 255 no reply.
 */
typedef struct
{
    HMI_RoutePacket current;
    uint8_t valid,confirmed,waiting,started,button_up,low_ticks,reply;
    uint16_t nonce,elapsed;
} PrestartState;
static uint8_t prestart_receive(PrestartState *s,const HMI_RoutePacket *p)
{
    if(s->started) return 255;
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
    /* Screen start request: validate the confirmed snapshot first, then ask the
     * HMI to freeze and resend it as kind 2. Repeated requests are harmless. */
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
    ++s->nonce;if(!s->nonce) ++s->nonce;
    s->waiting=1;s->elapsed=0;s->reply=3;return 3;
}
/* PRESTART_TEST_END */

static void hmi_command(const char *command)
{
    HMISends((char *)command);HMISendb(0xff);
}
static void hmi_number(const char *name,uint32_t value)
{
    char command[48];snprintf(command,sizeof(command),"%s=%u",name,(unsigned)value);
    hmi_command(command);
}
static void hmi_prestart_reply(const PrestartState *s)
{
    /* Callback compares sequence AND full selection; stale replies do not overwrite edits. */
    hmi_number("ackseq",s->current.sequence);
    hmi_number("ackzone",s->current.start_zone);
    hmi_number("ackmask",s->current.obstacle_mask);
    hmi_number("acknonce",s->nonce);
    hmi_number("ackpath",nav_mission.valid?nav_mission.preview:0);
    hmi_number("ackstate",s->reply);
    hmi_command("click b25,1");
}
static uint8_t wait_route_config(RouteConfig *config)
{
    PrestartState state;
    HMI_RoutePacket packet;
    uint8_t reply;
    uint16_t heartbeat=0;
#if !BASIC_MOTION_ONLY
	uint16_t vision_heartbeat=0;
#endif
    memset(&state,0,sizeof(state));
    state.current.start_zone=1;state.valid=1;
#if !BASIC_MOTION_ONLY
	Serial_ClearRxPacket();
	Serial_SendByte('h');
#endif
    while(!state.started)
    {
#if !BASIC_MOTION_ONLY
		if (Serial_GetRxMessage(SERIAL_MSG_STATUS))
		{
			vision_online = 1;
			hmi_set_text("t2", "CAM READY");
			vision_heartbeat = 0;
		}
		else if ((Serial_RxFlag != 0) && (Serial_RxType == SERIAL_MSG_ERROR))
		{
			Serial_GetRxFlag();
			vision_online = 0;
			hmi_set_text("t2", "CAM ERROR");
		}
#endif
        if(HMI_TakeRoutePacket(&packet))
        {
            reply=prestart_receive(&state,&packet);
            if(reply!=255) hmi_prestart_reply(&state);
            heartbeat=0;
        }
        if(state.started) break;
        reply=prestart_tick(&state,swith_out()==0);
        if(reply!=255) {hmi_prestart_reply(&state);heartbeat=0;}
        if(++heartbeat>=50) {hmi_prestart_reply(&state);heartbeat=0;}
#if !BASIC_MOTION_ONLY
		if (++vision_heartbeat >= 250)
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

/* REAL-CAR CALIBRATION GATE. Leave 0 until signs, yaw, start offsets,
 * docking, camera correction recovery and swept footprint are field-tested.
 * A graph route is NOT proof that the physical vehicle can safely execute it.
 */
/* User-enabled execution; this does not certify that calibration is complete. */
#define NAV_FIELD_CALIBRATED 1
#define NAV_WORLD_X_SIGN (-1.0f)
#define NAV_WORLD_Y_SIGN (1.0f)
static const float nav_station_yaw[5] = {0, -90, 0, -180, 90};
static const float nav_dock_mm[5] = {0, 0, 0, 0, 0}; /* Measure for this robot. */
static uint8_t nav_current_node = 2;
static float nav_camera_x = 0, nav_camera_y = 0;

/* All station headings stay in the start-aligned world frame.
 * These are heading checks, not gyro-bias or magnetic calibration.
 * Durations below count polling delays; CAN writes add a small overhead. */
#define NAV_IMU_POLL_MS 20U
#define NAV_IMU_STALE_MS 300U
#define NAV_IMU_TIMEOUT_MS 8000U
#define NAV_IMU_SETTLE_MS 400U
#define NAV_IMU_ZERO_MS 1000U
#define NAV_IMU_TOL_DEG 1.0f
#define NAV_IMU_STILL_DEG 0.3f
#define NAV_IMU_MAX_TURN 150.0f
#define NAV_IMU_MIN_TURN 6.0f
#define NAV_IMU_TURN_KP 3.0f
#define NAV_IMU_TURN_KI 4.0f
#define NAV_IMU_TURN_KD 0.25f
static float nav_yaw_zero = 0.0f;

static float nav_wrap_yaw(float degrees)
{
    while (degrees > 180.0f) degrees -= 360.0f;
    while (degrees < -180.0f) degrees += 360.0f;
    return degrees;
}

static float nav_abs(float value) { return value < 0 ? -value : value; }

/* Shared turn law: faster coarse rotation, bounded integral near target,
 * measured-rate damping, and enough output to overcome small-angle stiction. */
static float nav_heading_output(float error, float rate, float dt, float *integral, float limit)
{
    float output;
    if (nav_abs(error) <= NAV_IMU_TOL_DEG) { *integral = 0; return 0; }
    if (error * *integral < 0 || nav_abs(error) > 15) *integral = 0;
    else *integral += error * dt * NAV_IMU_TURN_KI;
    if (*integral > 12) *integral = 12;
    if (*integral < -12) *integral = -12;
    output = NAV_IMU_TURN_KP * error + *integral - NAV_IMU_TURN_KD * rate;
    if (output > limit) output = limit;
    if (output < -limit) output = -limit;
    if (nav_abs(rate) < 5 && output * error >= 0 && nav_abs(output) < NAV_IMU_MIN_TURN)
        output = error > 0 ? NAV_IMU_MIN_TURN : -NAV_IMU_MIN_TURN;
    return output;
}

static void nav_heading_check(float target, uint8_t establish_zero)
{
    uint32_t elapsed, stale = 0, stable = 0, samples = 0;
    uint32_t sequence, previous;
    float raw, anchor = 0, error, output;
    float integral = 0, last_raw = 0, rate = 0;
    uint32_t last_sample_ms = 0, sample_ms;
    uint8_t have_anchor = 0;
    uint32_t required = establish_zero ? NAV_IMU_ZERO_MS : NAV_IMU_SETTLE_MS;

    TIM_Cmd(TIM4, DISABLE);
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    car_move(0, 0, 0);
    change_A(230);
    mypid.integral = mypid.error = mypid.lastError = mypid.output = 0;
    hmi_set_text("t2", establish_zero ? "IMU ZERO" : "IMU ALIGN");
    delay_ms1(300);
    previous = imu_read_yaw(&raw);
    last_raw = raw;
    last_sample_ms = ChassisMillis();
    for (elapsed = 0; elapsed < NAV_IMU_TIMEOUT_MS; elapsed += NAV_IMU_POLL_MS)
    {
        delay_ms1(NAV_IMU_POLL_MS);
        stale += NAV_IMU_POLL_MS;
        sequence = imu_read_yaw(&raw);
        if (sequence == previous)
        {
            if (stale >= NAV_IMU_STALE_MS)
            {
                safe_stop(&match_stats, "IMU NO DATA");
                return;
            }
            continue;
        }
        previous = sequence;
        sample_ms = ChassisMillis() - last_sample_ms;
        if (!sample_ms) sample_ms = NAV_IMU_POLL_MS;
        rate = nav_wrap_yaw(raw - last_raw) * 1000.0f / sample_ms;
        last_raw = raw;
        last_sample_ms = ChassisMillis();
        error = nav_wrap_yaw(target - nav_wrap_yaw(raw - nav_yaw_zero));
        if ((establish_zero || nav_abs(error) <= NAV_IMU_TOL_DEG) &&
            (!have_anchor || nav_abs(nav_wrap_yaw(raw - anchor)) <= NAV_IMU_STILL_DEG))
        {
            if (!have_anchor) { anchor = raw; have_anchor = 1; stable = 0; samples = 0; }
            else stable += stale;
            ++samples;
            car_move(0, 0, 0);
            if (stable >= required && samples >= (establish_zero ? 8U : 5U))
            {
                if (establish_zero) nav_yaw_zero = raw;
                hmi_set_text("t2", "IMU OK");
                return;
            }
        }
        else
        {
            have_anchor = 0;
            stable = samples = 0;
            output = 0;
            if (!establish_zero && nav_abs(error) > NAV_IMU_TOL_DEG)
            {
                output = nav_heading_output(error, rate, sample_ms / 1000.0f,
                                            &integral, NAV_IMU_MAX_TURN);
            }
            car_move(0, 0, (int)output);
        }
        stale = 0;
    }
    safe_stop(&match_stats, establish_zero ? "IMU NOT STILL" : "IMU ALIGN FAIL");
}

static void nav_turn(float yaw)
{
    nav_heading_check(yaw, 0);
}

/* MOVING_CONTROL_TEST_BEGIN */
#define NAV_ENCODER_STALE_MS 200U
#define NAV_DISTANCE_TOL_MM 2.0f
/* Preserve the existing 96-mm calibration, assuming configured 3200 pulses/rev. */
#define NAV_MM_PER_REV_X (3200.0f / 10.94f)
#define NAV_MM_PER_REV_Y (3200.0f / 10.73f)

static void nav_encoder_delta(const ChassisFeedback old[4], const ChassisFeedback now[4],
                              float *dx, float *dy)
{
    float wheel_rev_1 = (float)(now[1].position - old[1].position) / 65536.0f; /* ID2 */
    float wheel_rev_2 = -(float)(now[0].position - old[0].position) / 65536.0f; /* ID1 */
    float wheel_rev_3 = (float)(now[2].position - old[2].position) / 65536.0f; /* ID3 */
    float wheel_rev_4 = -(float)(now[3].position - old[3].position) / 65536.0f; /* ID4 */
    *dx = (wheel_rev_1-wheel_rev_2-wheel_rev_3+wheel_rev_4) * 0.25f * NAV_MM_PER_REV_X;
    *dy = (wheel_rev_1+wheel_rev_2+wheel_rev_3+wheel_rev_4) * 0.25f * NAV_MM_PER_REV_Y;
}

static void nav_request_feedback(uint8_t flags)
{
    uint8_t id;
    for (id = 1; id <= 4; ++id)
    {
        Emm_V5_Read_Sys_Params(id, S_CPOS);
        delay_ms1(1);
        if (flags) { Emm_V5_Read_Sys_Params(id, S_FLAG); delay_ms1(1); }
    }
}

static void nav_drive(float x, float y, float heading, int speed)
{
    ChassisFeedback old[4], now[4];
    uint32_t start, tick, last_poll, last_flags, last_imu, last_control;
    uint32_t yaw_seq, seq, stable = 0, progress_time;
    float raw, last_raw, error, rate = 0, integral = 0, turn = 0;
    float px = 0, py = 0, dx, dy, ex, ey, dt, vx = 0, vy = 0, want_x, want_y;
    float total = nav_abs(x) + nav_abs(y), progress = 0, step;
    uint32_t timeout;
    uint8_t i, fresh;
    if (total < 0.01f) return;
    if (speed <= 0 || speed > 120) { safe_stop(&match_stats, "SPEED INVALID"); return; }
    timeout = 5000U + (uint32_t)(total * 1000.0f / speed);
    TIM_Cmd(TIM4, DISABLE);
    car_move(0, 0, 0);
    change_A(230);
    start = ChassisMillis();
    last_poll = start;
    last_flags = start;
    ChassisFeedback_Read(old);
    yaw_seq = imu_read_yaw(&raw);
    last_raw = raw;
    last_imu = start;
    nav_request_feedback(1);
    /* Require a new response from every wheel before commanding motion. */
    for (;;)
    {
        ChassisFeedback_Read(now);
        tick = ChassisMillis();
        fresh = 1;
        for (i = 0; i < 4; ++i)
            if (now[i].position_seq == old[i].position_seq || now[i].flags_seq == old[i].flags_seq) fresh = 0;
        seq = imu_read_yaw(&raw);
        if (fresh && seq != yaw_seq) break;
        if (tick-start >= NAV_IMU_STALE_MS) { safe_stop(&match_stats, "FEEDBACK MISSING"); return; }
        if (tick-last_poll >= 40) { nav_request_feedback(1); last_poll = tick; }
        delay_ms1(1);
    }
    for (i = 0; i < 4; ++i) old[i] = now[i];
    yaw_seq = seq;
    last_raw = raw;
    last_imu = last_control = progress_time = tick;
    for (;;)
    {
        tick = ChassisMillis();
        if (tick-start > timeout) { safe_stop(&match_stats, "MOVE TIMEOUT"); return; }
        if (tick-last_poll >= 20)
        {
            fresh = tick-last_flags >= 100;
            nav_request_feedback(fresh);
            last_poll = tick;
            if (fresh) last_flags = tick;
        }
        ChassisFeedback_Read(now);
        tick = ChassisMillis();
        for (i = 0; i < 4; ++i)
        {
            if (tick-now[i].position_ms > NAV_ENCODER_STALE_MS || tick-now[i].flags_ms > 300)
                { safe_stop(&match_stats, "ENCODER LOST"); return; }
            if (!(now[i].flags & 1) || (now[i].flags & 12))
                { safe_stop(&match_stats, "MOTOR FAULT"); return; }
        }
        fresh = 1;
        for (i = 0; i < 4; ++i) if (now[i].position_seq == old[i].position_seq) fresh = 0;
        if (fresh)
        {
            for (i = 0; i < 4; ++i)
                if (now[i].position-old[i].position > 65536 || old[i].position-now[i].position > 65536)
                    { safe_stop(&match_stats, "ENCODER JUMP"); return; }
            nav_encoder_delta(old, now, &dx, &dy);
            if (nav_abs(dx) + nav_abs(dy) > 100) { safe_stop(&match_stats, "ENCODER JUMP"); return; }
            px += dx; py += dy;
            if (px*x + py*y < -10.0f*total)
                { safe_stop(&match_stats, "ENCODER SIGN"); return; }
            for (i = 0; i < 4; ++i) old[i] = now[i];
        }
        seq = imu_read_yaw(&raw);
        error = nav_wrap_yaw(heading - nav_wrap_yaw(raw-nav_yaw_zero));
        if (seq != yaw_seq)
        {
            dt = (tick-last_imu) / 1000.0f;
            if (dt < 0.001f) dt = 0.001f;
            rate = nav_wrap_yaw(raw-last_raw) / dt;
            turn = nav_heading_output(error, rate, dt, &integral, 50.0f);
            last_raw = raw; last_imu = tick; yaw_seq = seq;
        }
        if (tick-last_imu > NAV_IMU_STALE_MS) { safe_stop(&match_stats, "IMU NO DATA"); return; }
        ex = x-px; ey = y-py;
        /* Small encoder-axis cross-track correction; not external localization. */
        want_x = nav_abs(ex) <= NAV_DISTANCE_TOL_MM ? 0 : ex*1.2f;
        want_y = nav_abs(ey) <= NAV_DISTANCE_TOL_MM ? 0 : ey*1.2f;
        if (nav_abs(want_x)+nav_abs(want_y) > speed)
        {
            dt = speed / (nav_abs(want_x)+nav_abs(want_y));
            want_x *= dt; want_y *= dt;
        }
        if (want_x && nav_abs(want_x) < 6) want_x = want_x > 0 ? 6 : -6;
        if (want_y && nav_abs(want_y) < 6) want_y = want_y > 0 ? 6 : -6;
        /* Large yaw error: stop translation while keeping the turn loop alive. */
        if (nav_abs(error) > 12) want_x = want_y = vx = vy = 0;
        if (nav_abs(ex) <= NAV_DISTANCE_TOL_MM && nav_abs(ey) <= NAV_DISTANCE_TOL_MM && nav_abs(error) <= NAV_IMU_TOL_DEG)
        {
            car_move(0, 0, 0); vx = vy = 0;
            if (!stable) stable = tick;
            if (tick-stable >= 200) return;
        }
        else
        {
            stable = 0;
            if (tick-last_control >= 20)
            {
                dt = (tick-last_control)/1000.0f;
                step = 160.0f*dt;
                vx += want_x-vx > step ? step : (want_x-vx < -step ? -step : want_x-vx);
                vy += want_y-vy > step ? step : (want_y-vy < -step ? -step : want_y-vy);
                car_move((int)vx, (int)vy, (int)turn);
                last_control = tick;
            }
        }
        if (nav_abs(nav_abs(px)+nav_abs(py)-progress) > 0.5f || nav_abs(error) > 12 || stable)
        {
            progress = nav_abs(px)+nav_abs(py); progress_time = tick;
        }
        else if (tick-progress_time > 1500) { safe_stop(&match_stats, "NO PROGRESS"); return; }
        delay_ms1(1);
    }
}
/* MOVING_CONTROL_TEST_END */

static void nav_camera_adjust(float x, float y, int acceleration, int speed)
{
    car_move_distance(x, y, acceleration, speed);
    nav_camera_x += x;
    nav_camera_y += y;
}

static void nav_leave_station(void)
{
    /* Verify heading before undoing camera translations in the station frame. */
    nav_turn(nav_station_yaw[current_station]);
    /* Reverse visual translations before returning from dock to road centre. */
    car_move_distance(0, -nav_camera_y, 100, 80);
    car_move_distance(-nav_camera_x, 0, 100, 80);
    nav_camera_x = nav_camera_y = 0;
    nav_drive(0, nav_dock_mm[current_station], nav_station_yaw[current_station], 80);
    nav_turn(0);
}

static void nav_go(const RouteConfig *config, Station target, uint8_t target_node)
{
    const NavLeg *leg;
    uint8_t i;
    const char *stages[5]={"RETURN","TO QR","TO RAW","TO ROUGH","TO TEMP"};
    hmi_show_stats(&match_stats,stages[target]);
    if (!NAV_FIELD_CALIBRATED) safe_stop(&match_stats, "CAL NEEDED");
    leg = nav_cached_leg(config->start_zone, config->obstacle_mask, nav_current_node, target_node);
    if (!config->locked || !leg) safe_stop(&match_stats, "PLAN INVALID");
    if (current_station != ST_START) nav_leave_station();
    nav_turn(0);
    for (i = 1; i < leg->count; ++i)
    {
        float dx = nav_points[leg->nodes[i]].x - nav_points[leg->nodes[i-1]].x;
        float dy = nav_points[leg->nodes[i]].y - nav_points[leg->nodes[i-1]].y;
        uint8_t edge=nav_edge_index(leg->nodes[i-1],leg->nodes[i]);
        snprintf(tjcstr,sizeof(tjcstr),"N%u>N%u",(unsigned)leg->nodes[i-1]+1,(unsigned)leg->nodes[i]+1);
        hmi_set_text("t3",tjcstr);
        snprintf(tjcstr,sizeof(tjcstr),"b%u.bco=1183",(unsigned)edge+12);hmi_command(tjcstr);
        if (dx != 0) nav_drive(-NAV_WORLD_X_SIGN * dx, 0, 0, 120);
        if (dy != 0) nav_drive(0, -NAV_WORLD_Y_SIGN * dy, 0, 120);
        /* Encoder distance and IMU heading are controlled throughout each leg. */
        nav_turn(0);
        nav_current_node = leg->nodes[i];
        snprintf(tjcstr,sizeof(tjcstr),"b%u.bco=9227",(unsigned)edge+12);hmi_command(tjcstr);
    }
    ++nav_mission.cursor;
    current_station = target;
    nav_turn(nav_station_yaw[target]);
    if (target != ST_START)
    {
        nav_drive(0, -nav_dock_mm[target], nav_station_yaw[target], 80);
        nav_turn(nav_station_yaw[target]);
    }
}

static void navigate_start_to_qr(const RouteConfig *config)
{
    /* Nominal start centre (2250,150)/(2250,2250); field calibration required. */
    hmi_show_stats(&match_stats,"TO QR");
    nav_current_node = config->start_zone == 1 ? 2 : 8;
    if (!NAV_FIELD_CALIBRATED) safe_stop(&match_stats, "CAL NEEDED");
    nav_turn(0);
    nav_drive(0, -NAV_WORLD_Y_SIGN * (config->start_zone == 1 ? 125 : -125), 0, 80);
    nav_drive(NAV_WORLD_X_SIGN * 125, 0, 0, 80);
    nav_go(config, ST_QR, 5);
}
static void navigate_qr_to_raw(const RouteConfig *config) { nav_go(config, ST_RAW, 1); }
static void navigate_raw_to_rough(const RouteConfig *config) { nav_go(config, ST_ROUGH, 7); }
static void navigate_rough_to_temp(const RouteConfig *config) { nav_go(config, ST_TEMP, 3); }
static void navigate_temp_to_raw(const RouteConfig *config) { nav_go(config, ST_RAW, 1); }
static void navigate_temp_to_start(const RouteConfig *config)
{
    nav_go(config, ST_START, config->start_zone == 1 ? 2 : 8);
    nav_drive(-NAV_WORLD_X_SIGN * 125, 0, 0, 80);
    nav_drive(0, -NAV_WORLD_Y_SIGN * (config->start_zone == 1 ? -125 : 125), 0, 80);
}

static uint8_t align_station(uint8_t coarse_command, uint8_t fine_command)
{
	uint8_t retry;
	for (retry = 0; retry < 2; retry ++)
	{
		if (wait_serial_message(coarse_command, SERIAL_MSG_POSITION, VISION_TIMEOUT_MS) == 0)
		{
			continue;
		}
		if (Serial_RxPacket[8] == '4')
		{
			hmi_show_vision_state("COARSE FAIL");
			continue;
		}
		hmi_show_vision_point("C");
		transfer_position_sehuan(0x01, 0x02);
		nav_camera_adjust(direct_x, direct_y, 150, 120);
		break;
	}
	if (retry >= 2)
	{
		return 0;
	}
	if (wait_serial_message(fine_command, SERIAL_MSG_POSITION, VISION_TIMEOUT_MS) == 0)
	{
		return 0;
	}
	if (Serial_RxPacket[8] == '4')
	{
		hmi_show_vision_state("FINE FAIL");
		return 0;
	}
	hmi_show_vision_point("F");
	transfer_position_sehuan(0x02, 0x02);
	nav_camera_adjust(direct_x, direct_y, 100, 80);
	return 1;
}

static uint8_t collect_batch(uint8_t batch, const TaskPlan *plan, MatchStats *stats)
{
	uint8_t command_align = (batch == 0) ? '2' : 'a';
	uint8_t command_order = (batch == 0) ? '3' : '4';
	uint8_t command_second = (batch == 0) ? '5' : 'b';
	uint8_t command_third = (batch == 0) ? '6' : 'c';
	uint8_t positions[3];
	(void)plan;

	hmi_show_stats(stats, (batch == 0) ? "RAW B1" : "RAW B2");
	move_all1(40.0f, 1000, 200, 0, 2000, 200, 278, 13);
	if (wait_serial_message(command_align, SERIAL_MSG_POSITION, VISION_TIMEOUT_MS) == 0)
	{
		return 0;
	}
	if (Serial_RxPacket[8] == '4')
	{
		hmi_show_vision_state("RAW POS FAIL");
		return 0;
	}
	hmi_show_vision_point("R");
	transfer_position_wukuai(0x01, 70.0f, 0x00);
	nav_camera_adjust(direct_x, direct_y, 100, 80);
	if (wait_serial_message(command_order, SERIAL_MSG_POSITION, VISION_TIMEOUT_MS) == 0)
	{
		return 0;
	}
	positions[0] = Serial_RxPacket[0] - '0';
	positions[1] = Serial_RxPacket[1] - '0';
	positions[2] = Serial_RxPacket[2] - '0';
	if ((positions[0] < 1) || (positions[0] > 3) ||
		(positions[1] < 1) || (positions[1] > 3) ||
		(positions[2] < 1) || (positions[2] > 3))
	{
		return 0;
	}
	snprintf(tjcstr, sizeof(tjcstr), "ORDER %u%u%u", (unsigned)positions[0],
		(unsigned)positions[1], (unsigned)positions[2]);
	hmi_set_text("t3", tjcstr);

	set_wukuaipingtai_weizhi(1);
	yuantai_na(positions[0]);
	stats->grasp_ok ++;
		hmi_show_stats(stats, 0);
	set_wukuaipingtai_weizhi(2);
	yuantai_na1(positions[1]);
	if (wait_serial_message(command_second, SERIAL_MSG_VERIFY, VISION_TIMEOUT_MS) == 0)
	{
		return 0;
	}
	hmi_show_vision_state("TARGET STABLE");
	yuantai_na2(positions[1]);
	stats->grasp_ok ++;
		hmi_show_stats(stats, 0);
	set_wukuaipingtai_weizhi(3);
	yuantai_na1(positions[2]);
	if (wait_serial_message(command_third, SERIAL_MSG_VERIFY, VISION_TIMEOUT_MS) == 0)
	{
		return 0;
	}
	hmi_show_vision_state("TARGET STABLE");
	yuantai_na2(positions[2]);
	stats->grasp_ok ++;
		hmi_show_stats(stats, 0);
	set_wukuaipingtai_weizhi(1);
	move_all1(-120.0f, 1000, 200, 0, 1000, 200, 278, 13);
	set_zhuashou_kai();
	return 1;
}

static void place_from_platform(uint8_t platform, uint8_t slot, uint8_t stack)
{
	set_wukuaipingtai_weizhi(platform);
	delay_ms1((int)shengjiang_control(33, 2000, 240));
	move_all(-48.0f, 1000, 200, 33, 1000, 200, 135, 13);
	set_zhuashou_he();
	if (stack != 0)
	{
		fangzhi_maduo(slot);
	}
	else
	{
		fangzhi(slot);
	}
}

static void retrieve_to_platform(uint8_t platform, uint8_t slot)
{
	set_wukuaipingtai_weizhi(platform);
	na(slot);
}

static uint8_t process_rough(uint8_t batch, const TaskPlan *plan, MatchStats *stats)
{
	uint8_t i;
	hmi_show_stats(stats, (batch == 0) ? "ROUGH B1" : "ROUGH B2");
	if (align_station('7', '8') == 0)
	{
		return 0;
	}
	for (i = 0; i < 3; i ++)
	{
		place_from_platform(i + 1, plan->rough_slot[batch][i], 0);
		stats->rough_place_ok ++;
		hmi_show_stats(stats, 0);
	}
	for (i = 0; i < 3; i ++)
	{
		retrieve_to_platform(i + 1, plan->rough_slot[batch][i]);
		stats->grasp_ok ++;
		hmi_show_stats(stats, 0);
	}
	set_wukuaipingtai_weizhi(1);
	move_all1(-120.0f, 1000, 200, 0, 1000, 200, 278, 13);
	set_zhuashou_kai();
	return 1;
}

static uint8_t place_first_batch(const TaskPlan *plan, MatchStats *stats)
{
	uint8_t i;
	hmi_show_stats(stats, "TEMP FLAT");
	if (align_station('7', '8') == 0)
	{
		return 0;
	}
	for (i = 0; i < 3; i ++)
	{
		place_from_platform(i + 1, plan->temp_slot[i], 0);
		stats->temp_flat_ok ++;
		hmi_show_stats(stats, 0);
	}
	return 1;
}

static uint8_t stack_second_batch(const TaskPlan *plan, MatchStats *stats)
{
	uint8_t i;
	hmi_show_stats(stats, "TEMP STACK");
	if (align_station('9', '0') == 0)
	{
		return 0;
	}
	for (i = 0; i < 3; i ++)
	{
		uint8_t color = plan->color_order[1][i];
		uint8_t slot = plan->temp_slot_by_color[color];
		place_from_platform(i + 1, slot, 1);
		stats->stack_ok ++;
		hmi_show_stats(stats, 0);
	}
	return 1;
}

static void safe_stop(const MatchStats *stats, const char *reason)
{
    TIM_Cmd(TIM4, DISABLE);
	car_move(0, 0, 0);
	TIM_SetCompare1(TIM3, 0);
	hmi_show_stats(stats, reason);
	while (1)
	{
		LED_Toggle2();
		delay_ms1(500);
	}
}

int main(void)
{
	robot_init_2026();
	memset(&task_plan, 0, sizeof(task_plan));
	memset(&match_stats, 0, sizeof(match_stats));
#if VISION_RECOGNITION_TEST
    {
        uint8_t i;
        char recognized[SERIAL_PAYLOAD_SIZE + 1];
        hmi_show_stats(&match_stats, "VISION TEST");
        if (!wait_serial_message(VISION_RECOGNITION_TEST, VISION_RECOGNITION_TEST, 25000U))
            safe_stop(&match_stats, "RECOG FAILED");
        for (i = 0; i < SERIAL_PAYLOAD_SIZE; ++i)
        {
            uint8_t value = Serial_RxPacket[i];
            /* HMI command text must not contain quotes or control characters. */
            recognized[i] = (value == '"' || value == '\\' || (value && value < 32)) ? ' ' : value;
        }
        recognized[SERIAL_PAYLOAD_SIZE] = 0;
        hmi_set_text("t3", recognized);
        safe_stop(&match_stats, "RECOG DONE");
    }
#endif


	if (wait_route_config(&route_config) == 0)
	{
		safe_stop(&match_stats, "CONFIG ERR");
	}
#if BASIC_MOTION_ONLY
	hmi_show_stats(&match_stats, "MOTION TEST");
	mypid.integral = 0;
	nav_heading_check(0, 1);
	navigate_start_to_qr(&route_config);
	navigate_qr_to_raw(&route_config);
	navigate_raw_to_rough(&route_config);
	navigate_rough_to_temp(&route_config);
	navigate_temp_to_raw(&route_config);
	navigate_raw_to_rough(&route_config);
	navigate_rough_to_temp(&route_config);
	navigate_temp_to_start(&route_config);
	safe_stop(&match_stats, "MOTION DONE");
#else
	if (!vision_query(3000U))
	{
		safe_stop(&match_stats, "VISION OFFLINE");
	}

	mypid.integral = 0;
	nav_heading_check(0, 1);

	navigate_start_to_qr(&route_config);
	hmi_show_stats(&match_stats, "SCAN QR");
	hmi_show_vision_state("QR SEARCH");
	if (wait_serial_message('1', SERIAL_MSG_TASK, QR_TIMEOUT_MS) == 0)
	{
		safe_stop(&match_stats, "QR TIMEOUT");
	}
	hmi_show_vision_state("QR OK");
	if (parse_task_plan(&task_plan) == 0)
	{
		safe_stop(&match_stats, "TASK INVALID");
	}
	hmi_show_task(&task_plan);

	navigate_qr_to_raw(&route_config);
	if (collect_batch(0, &task_plan, &match_stats) == 0)
	{
		safe_stop(&match_stats, "RAW B1 ERR");
	}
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
	if (collect_batch(1, &task_plan, &match_stats) == 0)
	{
		safe_stop(&match_stats, "RAW B2 ERR");
	}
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
	safe_stop(&match_stats, "FINISHED");
#endif
	return 0;
}

#if 0 /* 2025旧赛程保留供机械标定对照，不编译 */
static int legacy_main(void)
{
/*
	所有的中断：
		1.OLED每隔500ms更新角度数据（最好不启用，里面耗时很长）（会影响delay函数的调用正确与否）
		2.delayms1函数在启用时最好关闭所有中断
		3.PID每间隔50ms进行一次PID计算，花25ms给所有电机发送指令（耗时中等）
		4.IMU每次接受信息触发一次中断
		5.树莓派给stm32发送信息时触发中断
		6.步进电机到位时发送信息中断
		7.舵机控制每隔20ms定时控制角度
*/
	delay_init(168);
	board_init();  //配置can总线协议
	LED_Init();  //配置LED指示灯
	OLED_Init();   //暂时不启用OLED //OLED中断和TIM5绑定在一起（两个必须同时用）
	Timer6_Init(); //delayms1的时钟
	PWM_Init();	  //使用定时器二，开启中断，实时控制舵机角度
	uart5_init(9600);
	uart6_init(9600);//串口屏用的UART6
	Serial_Init();	//通讯串口1初始化，用UART1
	Swith_Init();   //开关初始化
	imu_init();     //使用UART2
	PIDInit();		//用定时器实现定时中断//周期为50ms//该中断最好不要被别的中断打断
	Key_EXTI_Init();//按键中断//向树莓派发送重启命令
    clear_ckp();    //清空串口屏
	dianji_move_flag = 1;//使能电机的运动
	TIM_SetCompare1(TIM3,0);  //关闭补光灯
//**************************测试代码***************************//
	while(swith_out() == 1){
		LED_Toggle2();
		delay_ms1(50);
	}//树莓派已经准备好，按下开关即可启动
	move_all(-120.0f,1000,200   ,0,2000,200   ,278.0f,13);
	set_zhuashou_kai();
	jixie_reset();
	while(1){}
//*************************第一轮*************************//
	while(1){
		LED_Toggle2();
		delay_ms1(200);
		if((Serial_RxPacket[0]==0x39) && (Serial_RxPacket[1]==0x38)){
			break;
	    }
	}
//**************************指示灯闪烁，可以开始***************************//
	while(swith_out() == 1){
		LED_Toggle2();
		delay_ms1(50);
	}//树莓派已经准备好，按下开关即可启动
	mypid.integral = 0;
	WHT101_ANGLEZCali();//101z轴置零
	Serial_GetRxFlag();Serial_SendByte(0x31);
//***************************第一部分，识别二维码并显示，大致移动到原料区*********************//
	//扫二维码
	car_move2(150,0,150,150);
	car_move1(0,-530,150,200);
    //读取树莓派信息
	while(1){
		if (Serial_GetRxFlag() == 1){   //收到数据包
			   sprintf(tjcstr, "t0.txt=\"%d%d%d+%d%d%d \"",
										Serial_RxPacket[0]-0x30,Serial_RxPacket[1]-0x30,Serial_RxPacket[2]-0x30,
										Serial_RxPacket[4]-0x30,Serial_RxPacket[5]-0x30,Serial_RxPacket[6]-0x30);
				HMISends(tjcstr);
	            HMISendb(0xff);//在显示屏上面显示任务
				break;
			  }
	}
    task[0]= Serial_RxPacket[0]-0x30;task[1] = Serial_RxPacket[1]-0x30;task[2] = Serial_RxPacket[2]-0x30;
	task[3]= Serial_RxPacket[4]-0x30;task[4] = Serial_RxPacket[5]-0x30;task[5] = Serial_RxPacket[6]-0x30;
	set_wukuaipingtai_weizhi(0x01);
//****************************调整(亮度等参数)****************************//
	TIM_SetCompare1(TIM3,300);
//********************第二部分，识别物块颜色，按照指定的顺序搬运**************************//
	//复位到识别的位置
	move_all1(-120.0f,1000,200   ,0,2000,200   ,278,13);
	set_zhuashou_kai();

	car_move1(0,-1000+90,150,200);
	move_all1(40.0f,1000,200   ,0,2000,200   ,278,13);
	//提前发送命令2
	Serial_GetRxFlag();Serial_SendByte(0x32);
	car_move2(-30,0,100,100);
	while(1){
		while(1){
			if(Serial_GetRxFlag() == 1){
				break;  //是wait发送的分解
			}
		}
		//0x01代表选择的是转盘上的物块，70.0f是物块的高度，0x00代表不选择颜色
		transfer_position_wukuai(0x01,70.0f,0x00);
		car_move_distance(direct_x,direct_y,100,80);
		if(Serial_RxPacket[8] != 0x34){
			break;
		}else{
			wait_send_shumeipai(0x32,15000);
		}
	}
	move_all(60.0f,1000,200   ,0,2000,200   ,278,13);
	wait_send_shumeipai(0x33,20000);  //识别圆盘上要抓物块的顺序
	ypcode[0]= Serial_RxPacket[0]-0x30;ypcode[1] = Serial_RxPacket[1]-0x30;ypcode[2] = Serial_RxPacket[2]-0x30;
	//1.圆台拿走第一个物块
	set_wukuaipingtai_weizhi(0x01);
	yuantai_na(ypcode[0]);

	//2.圆台拿走第二个物块
	set_wukuaipingtai_weizhi(0x02);
	yuantai_na1(ypcode[1]);   //达到指定的识别的位置
	//判断物块是否静止
	wait_send_shumeipai(0x35,30000);
	while(1){
		if(Serial_RxPacket[0] == 0x39 && Serial_RxPacket[1] == 0x38){
			break;
		}
	}Serial_RxPacket[0] = 0x30;Serial_RxPacket[1] = 0x30;
	yuantai_na2(ypcode[1]);  //一旦识别到物块静止，抓物块到物块平台上

	//3.圆台拿走第三个物块
	set_wukuaipingtai_weizhi(0x03);
	yuantai_na1(ypcode[2]);	 //达到指定的识别的位置
	//判断物块是否静止
	wait_send_shumeipai(0x36,30000);
	while(1){
		if(Serial_RxPacket[0] == 0x39 && Serial_RxPacket[1] == 0x38){
			break;
		}
	}Serial_RxPacket[0] = 0x30;Serial_RxPacket[1] = 0x30;
	yuantai_na2(ypcode[2]);	 //一旦识别到物块静止，抓物块到物块平台上

	TIM_SetCompare1(TIM3,0); //关闭补光灯
	//复位到识别的位置
	set_wukuaipingtai_weizhi(0x01);
	move_all1(-120.0f,1000,200   ,0,1000,200   ,278,13);
	set_zhuashou_kai();
//***************************到下一个区域**************************//
	//到粗加工区
	PID_move(-30,0,0,400,0,1);//回倒车
	delay_ms1(200);
	car_move1(0,400,150,200);

	mypid.integral = 0;PID_move(0,0,0,1000,90,0);//在原地旋转
	PID_move(0,0,0,1000,90,3);

	car_move1(0,-1700,150,250);//快速通过

	mypid.integral = 0;PID_move(0,0,0,1000,-180,0);//在粗加工区原地旋转
	PID_move(0,0,0,1000,-180,3);
//****************************调整(亮度等参数)****************************//
	TIM_SetCompare1(TIM3,300);
//*************************第三部分，色环位置拿并放置**********************//
	while(1){
		wait_send_shumeipai(0x37,10000);//如果发送了信息，但是一直没有得到回应，那么就一直发送
		transfer_position_sehuan(0x01,0x02);
		car_move_distance(direct_x,direct_y,180,150);
		if(Serial_RxPacket[8] != 0x34){
			break;
		}
		//如果返回了没看到的信息，那就微微调整一下，再重复给树莓派发送
		//反之如果返回了看到的信息（也即第九位并非0x34）,则可以退出该程序
	}
	PID_move(0,0,0,1000,-180.0f,4);  //暂时按照没有角度矫正的思路调试
	//精细定标
	{
		wait_send_shumeipai(0x38,10000);//如果发送了信息，但是一直没有得到回应，那么就一直发送
		transfer_position_sehuan(0x02,0x02);
		if(Serial_RxPacket[8] == 0x34){
			car_move_distance(0,0,70,50);//如果没有看到颜色，那就不移动
		}else{
			car_move_distance(direct_x,direct_y,130,100);//如果看到颜色，那就按照正常的方式移动
		}
	}//至此第二次定标完成

	//物块平台抓物块
	move_all(-48.0f,1000,200   ,33,1000,200   ,135,13);
	set_zhuashou_he();
	//色换放置第一个
	fangzhi(task[0]);
	set_wukuaipingtai_weizhi(0x02);
	delay_ms1((int)shengjiang_control(33,2000,240));
	//物块平台抓物块
	move_all(-48.0f,1000,200   ,33,1000,200   ,135,13);
	set_zhuashou_he();

	//色环放置第二个
	fangzhi(task[1]);
	set_wukuaipingtai_weizhi(0x03);
	delay_ms1((int)shengjiang_control(33,2000,240));
	//物块平台抓物块
	move_all(-48.0f,1000,200   ,33,2000,200   ,135,13);
	set_zhuashou_he();

	//色环放置第三个
	fangzhi(task[2]);
	set_wukuaipingtai_weizhi(0x01);
	//色环拿一
	na(task[0]);
	set_wukuaipingtai_weizhi(0x02);
	//色环拿二
	na(task[1]);
	set_wukuaipingtai_weizhi(0x03);
	//色环拿三
	na(task[2]);
	//复位到识别的位置
	set_wukuaipingtai_weizhi(0x01);
	move_all1(-120.0f,1000,200   ,0,1000,200   ,278,13);
	set_zhuashou_kai();
//*************************到下一个区域***************************//
	PID_move(-30,0,0,300,-180,1);//在粗加工区回退
	PID_move(0,0,0,500,-180,3);
	car_move1(140,140+680,180,180);//从绿色出发
	delay_ms1(100);

	mypid.integral = 0;PID_move(0,0,0,1000,90,0);
	PID_move(0,0,0,1000,90,3);

	car_move1(140,140+620,180,150);
//****************************调整(亮度等参数)****************************//
	TIM_SetCompare1(TIM3,300);
//*************************第四部分，色环位置放置**********************//
	while(1){
		wait_send_shumeipai(0x37,10000);//如果发送了信息，但是一直没有得到回应，那么就一直发送
		transfer_position_sehuan(0x01,0x02);
		car_move_distance(direct_x,direct_y,180,150);
		if(Serial_RxPacket[8] != 0x34){
			break;
		}
		//如果返回了没看到的信息，那就微微调整一下，再重复给树莓派发送
		//反之如果返回了看到的信息（也即第九位并非0x34）,则可以退出该程序
	}
	PID_move(0,0,0,1000,90.0f,4);
	//精细定标
	{
		wait_send_shumeipai(0x38,10000);//如果发送了信息，但是一直没有得到回应，那么就一直发送
		transfer_position_sehuan(0x02,0x02);
		if(Serial_RxPacket[8] == 0x34){
			car_move_distance(0,0,70,50);//如果没有看到颜色，那就不移动
		}else{
			car_move_distance(direct_x,direct_y,130,100);//如果看到颜色，那就按照正常的方式移动
		}
	}//至此第二次定标完成

	//物块平台抓物块
	move_all(-48.0f,1000,200   ,33,1000,200   ,135,13);
	set_zhuashou_he();
	//色环放置第一个
	fangzhi(task[0]);
	set_wukuaipingtai_weizhi(0x02);
	delay_ms1((int)shengjiang_control(33,2000,240));

	//物块平台抓物块
	move_all(-48.0f,1000,200   ,33,1000,200   ,135,13);
	set_zhuashou_he();
	//色环放置第二个
	fangzhi(task[1]);
	set_wukuaipingtai_weizhi(0x03);
	delay_ms1((int)shengjiang_control(33,2000,240));

	//物块平台抓物块
	move_all(-48.0f,1000,200   ,33,2000,200   ,135,13);
	set_zhuashou_he();
	//放置第三个
	fangzhi(task[2]);

	//复位到识别的位置
	set_wukuaipingtai_weizhi(0x01);
	move_all1(-120.0f,1000,200   ,0,1000,200   ,278,13);
	set_zhuashou_kai();
//*************************第五部分，回到圆盘**********************//
	PID_move(-30,0,0,300,90,1);//回退
	delay_ms1(100);
	//回到原料
	car_move1(140,220+650,180,180);//从绿色出发

	mypid.integral = 0;PID_move(0,0,0,1000,0,0);
	PID_move(0,0,0,1000,0,3);

	car_move1(140,370+20,180,180);
//*****************************第二轮**************************//
//****************************调整(亮度等参数)****************************//
	TIM_SetCompare1(TIM3,300);
//********************第二部分，识别物块颜色，按照指定的顺序搬运**************************//
	move_all1(40.0f,1000,200   ,0,2000,200   ,278,13);
	//提前发送0x61
	Serial_GetRxFlag();Serial_SendByte(0x61);
	PID_move(30,0,0,300,0,1);//在粗加工区往前靠
	delay_ms1(100);
	while(1){
		while(1){
			if(Serial_GetRxFlag() == 1){
				break;  //是wait发送的分解版
			}
		}
		transfer_position_wukuai(0x01,70.0f,0x00);
		car_move_distance(direct_x,direct_y,100,80);//至此第一次定标完成
		if(Serial_RxPacket[8] != 0x34){
			break;
		}else{
			wait_send_shumeipai(0x61,15000);
		}
	}
	move_all(60.0f,1000,200   ,0,2000,200   ,278,13);
	wait_send_shumeipai(0x34,20000);
	ypcode[0]= Serial_RxPacket[0]-0x30;ypcode[1] = Serial_RxPacket[1]-0x30;ypcode[2] = Serial_RxPacket[2]-0x30;

	//1.圆台拿走第一个物块
	set_wukuaipingtai_weizhi(0x01);
	yuantai_na(ypcode[0]);

	//2.圆台拿走第二个物块
	set_wukuaipingtai_weizhi(0x02);
	yuantai_na1(ypcode[1]);   //达到指定的识别的位置
		//判断物块是否静止
	wait_send_shumeipai(0x62,30000);
	while(1){
		if(Serial_RxPacket[0] == 0x39 && Serial_RxPacket[1] == 0x38){
			break;
		}
	}Serial_RxPacket[0] = 0x30;Serial_RxPacket[1] = 0x30;
	yuantai_na2(ypcode[1]);  //一旦识别到物块静止，抓物块到物块平台上

	//3.圆台拿走第三个物块
	set_wukuaipingtai_weizhi(0x03);
	yuantai_na1(ypcode[2]);	 //达到指定的识别的位置
	wait_send_shumeipai(0x63,30000);
	while(1){
		if(Serial_RxPacket[0] == 0x39 && Serial_RxPacket[1] == 0x38){
			break;
		}
	}Serial_RxPacket[0] = 0x30;Serial_RxPacket[1] = 0x30;
	yuantai_na2(ypcode[2]);	 //一旦识别到物块静止，抓物块到物块平台上

	TIM_SetCompare1(TIM3,0); //关闭补光灯
	//复位到识别的位置
	set_wukuaipingtai_weizhi(0x01);
	move_all1(-120.0f,1000,200   ,0,1000,200   ,278,13);
	set_zhuashou_kai();
//***************************到下一个区域**************************//
	//到粗加工区
	PID_move(-30,0,0,400,0,1);//回倒车
	delay_ms1(200);
	car_move1(0,400,150,200);

	mypid.integral = 0;PID_move(0,0,0,1000,90,0);//在原地旋转
	PID_move(0,0,0,1000,90,3);

	car_move1(0,-1700,150,250);//快速通过

	mypid.integral = 0;PID_move(0,0,0,1000,-180,0);//在粗加工区原地旋转
	PID_move(0,0,0,1000,-180,3);
//****************************调整(亮度等参数)****************************//
	TIM_SetCompare1(TIM3,300);
//*************************第三部分，色环位置拿并放置**********************//
	while(1){
		wait_send_shumeipai(0x37,20000);//如果发送了信息，但是一直没有得到回应，那么就一直发送
		transfer_position_sehuan(0x01,0x02);
		car_move_distance(direct_x,direct_y,180,150);
		if(Serial_RxPacket[8] != 0x34){
			break;
		}
		//如果返回了没看到的信息，那就微微调整一下，再重复给树莓派发送
		//反之如果返回了看到的信息（也即第九位并非0x34）,则可以退出该程序
	}
	PID_move(0,0,0,1000,-180.0f,4);
	//精细定标
	{
		wait_send_shumeipai(0x38,20000);//如果发送了信息，但是一直没有得到回应，那么就一直发送
		transfer_position_sehuan(0x02,0x02);
		if(Serial_RxPacket[8] == 0x34){
			car_move_distance(0,0,70,50);//如果没有看到颜色，那就不移动
		}else{
			car_move_distance(direct_x,direct_y,130,100);//如果看到颜色，那就按照正常的方式移动
		}
	}//至此第二次定标完成
	//物块平台抓物块
	move_all(-48.0f,1000,200   ,33,1000,200   ,135,13);
	set_zhuashou_he();
	//色环放置第一个
	fangzhi(task[3]);
	set_wukuaipingtai_weizhi(0x02);
	delay_ms1((int)shengjiang_control(33,2000,240));
	move_all(-48.0f,1000,200   ,33,1000,200   ,135,13);//物块平台抓物块
	set_zhuashou_he();

	//色环放置第二个
	fangzhi(task[4]);
	set_wukuaipingtai_weizhi(0x03);
	delay_ms1((int)shengjiang_control(33,2000,240));
	move_all(-48.0f,1000,200   ,33,2000,200   ,135,13);//物块平台抓物块
	set_zhuashou_he();

	//色环放置第二个
	fangzhi(task[5]);
	set_wukuaipingtai_weizhi(0x01);
	//拿一
	na(task[3]);
	set_wukuaipingtai_weizhi(0x02);
	//拿二
	na(task[4]);
	set_wukuaipingtai_weizhi(0x03);
	//拿三
	na(task[5]);
	//复位到识别的位置
	set_wukuaipingtai_weizhi(0x01);
	move_all1(-120.0f,1000,200   ,0,1000,200   ,278,13);
	set_zhuashou_kai();
//*************************到下一个区域***************************//
	PID_move(-30,0,0,300,-180,1);//在粗加工区回退
	PID_move(0,0,0,500,-180,3);
	car_move1(140,140+680,180,180);//从绿色出发
	delay_ms1(100);

	mypid.integral = 0;PID_move(0,0,0,1000,90,0);
	PID_move(0,0,0,1000,90,3);

	car_move1(140,140+620,180,150);
//****************************调整(亮度等参数)****************************//
	TIM_SetCompare1(TIM3,300);
//********************************码垛****************************
	while(1){
		wait_send_shumeipai(0x39,10000);
		transfer_position_wukuai(0x02,70.0f,0x02);
		car_move_distance(direct_x,direct_y,180,150);//至此第一次定标完成
		delay_ms1(200);
		if(Serial_RxPacket[8] != 0x34){
			break;
		}
	}
	{
		wait_send_shumeipai(0x39,10000);
		transfer_position_wukuai(0x02,70.0f,0x02);
		if(Serial_RxPacket[8] == 0x34){
			car_move_distance(0,0,70,50);
		}else{
			car_move_distance(direct_x,direct_y,180,150);//至此第二次定标完成
		}
	}
	move_all(-48.0f,1000,200   ,33,1000,200   ,135,13);//物块平台抓物块
	set_zhuashou_he();
	//放置第一个
	fangzhi_maduo(task[3]);
	set_wukuaipingtai_weizhi(0x02);
	delay_ms1((int)shengjiang_control(33,2000,240));
	move_all(-48.0f,1000,200   ,33,1000,200   ,135,13);//物块平台抓物块
	set_zhuashou_he();

	//放置第二个
	fangzhi_maduo(task[4]);
	set_wukuaipingtai_weizhi(0x03);
	delay_ms1((int)shengjiang_control(33,2000,240));
	move_all(-48.0f,1000,200   ,33,2000,200   ,135,13);//物块平台抓物块
	set_zhuashou_he();

	//放置第三个
	fangzhi_maduo(task[5]);
	set_wukuaipingtai_weizhi(0x01);
	//回到启停区
	PID_move(-30,0,0,300,90,1);//回退
	car_move1(140,220+650,180,180);//从绿色出发
	move_all1(0.0f,1000,200   ,0,1000,200   ,64.8,13);

	mypid.integral = 0;PID_move(0,0,0,1000,0,0);
	PID_move(0,0,0,1000,0,3);

	car_move1(140,2000-150,180,180);
	car_move2(-130,0,150,150);//在粗加工区往前靠

	jixie_reset();
}
#endif

void fangzhi_green(void)
{
	move_all(-48.0f,1000,200   ,25,1000,200   ,135,13);
	move_all(-20.0f,1000,200   ,25,1000,200   ,135,13);
	move_all(-20.0f,1000,200   ,25,1000,200   ,278,13);
	move_all(-50.0f,1000,200   ,132,1000,200   ,278,13);
	set_zhuashou_kai();
}

void fangzhi_red(void)
{
	move_all(-48.0f,1000,200   ,25,1000,200   ,135,13);
	move_all(3.0f+1.0f,1000,200   ,25,1000,200   ,236.0f,13);
	move_all(3.0f+1.0f,1000,200   ,132,1000,200   ,236.0f,13);

	set_zhuashou_kai();
}
void fangzhi_blue(void)
{
	move_all(-48.0f,1000,200   ,25,1000,200   ,135,13);
	move_all(3.0f+5.8f,1000,200   ,25,1000,200   ,317.0f+1.4f,13);
	move_all(3.0f+5.8f,1000,200   ,132,1000,200   ,317.0f+1.4f,13);
	set_zhuashou_kai();
}

void fangzhi(uint8_t task)
{
	if(task == 0x01){
		fangzhi_red();
	}else if(task == 0x02){
		fangzhi_green();
	}else if(task == 0x03){
		fangzhi_blue();
	}
}

void fangzhi_maduo(uint8_t task)
{
	if(task == 0x01){
		move_all(-48.0f,1000,200   ,25,1000,200   ,135,13);
		move_all(3.0f,1000,200   ,25,1000,200   ,236,13);
		move_all(3.0f,1000,200   ,130-70,1000,200   ,236,13);
		set_zhuashou_kai();
	}else if(task == 0x02){
		move_all(-48.0f,1000,200   ,25,1000,200   ,135,13);
		move_all(-48.0f,1000,200   ,25,1000,200   ,180,13);
		move_all(-120.0f,1000,200   ,25,1000,200   ,278,13);
		move_all(-50.0f,1000,200   ,130-70,1000,200   ,278,13);
		set_zhuashou_kai();
	}else if(task == 0x03){
		move_all(-48.0f,1000,200   ,25,1000,200   ,135,13);
		move_all(-48.0f,1000,200   ,25,1000,200   ,180,13);
		move_all(-120.0f,1000,200   ,25,1000,200   ,317,13);
		move_all(3.0f,1000,200   ,130-70,1000,200   ,317,13);
		set_zhuashou_kai();
	}
}

void na_green(void)
{
	move_all(-10.0f,1000,200   ,130,1000,200   ,278,13);
	move_all(-50.0f,1000,200   ,130,1000,200   ,278,13);
	set_zhuashou_he();
	move_all(-50.0f,1000,200   ,50,1000,220   ,278,13);
	move_all(-48.0f,1000,200   ,25,1000,220   ,135,13);
	move_all(-48.0f,1000,200   ,33,1000,220   ,135,13);
	set_zhuashou_kai();
}

void na_blue(void)
{
	move_all(3.0f,1000,200   ,110,1000,200   ,317,13);
	move_all(3.0f,1000,200   ,130,1000,200   ,317,13);
	set_zhuashou_he();
	move_all(8.0f,1000,200   ,25,1000,220   ,317,13);
	move_all(-48.0f,1000,200   ,25,1000,220   ,135,13);
	move_all(-48.0f,1000,200   ,33,1000,220   ,135,13);
	set_zhuashou_kai();
}

void na_red(void)
{
	move_all(3.0f,1000,200   ,130,1000,200   ,236,13);
	set_zhuashou_he();
	move_all(-50.0f,1000,200   ,50,1000,220   ,236,13);
	move_all(-48.0f,1000,200   ,25,1000,220   ,135,13);
	move_all(-48.0f,1000,200   ,33,1000,220   ,135,13);
	set_zhuashou_kai();
}

void na(uint8_t task)
{
	if(task == 0x01){
		na_red();
	}else if(task == 0x02){
		na_green();
	}else if(task == 0x03){
		na_blue();
	}
}

void yuantai_na(uint8_t task)
{
	if(task == 0x01){
		set_zhuashou_kai();
		move_all(-100.0f,1000,220   ,50,2000,220   ,278,13);
		set_zhuashou_he();
		move_all(-48.0f,1000,200   ,25,2000,220   ,135,13);
		move_all(-48.0f,1000,200   ,33,2000,220   ,135,13);
		set_zhuashou_kai();
	}else if(task == 0x02){
		set_zhuashou_kai();
		move_all(63.0f,1000,200   ,48,2000,220   ,295,13);
		set_zhuashou_he();
		move_all(20.0f,1000,200   ,25,2000,220   ,295,13);//**********多一个回收的动作
		move_all(-20.0f,1000,200   ,25,2000,220   ,135,13);
		move_all(-48.0f,1000,200   ,25,2000,220   ,135,13);
		move_all(-48.0f,1000,200   ,33,2000,220   ,135,13);
		set_zhuashou_kai();
	}else if(task == 0x03){
		set_zhuashou_kai();
		move_all(63.0f,1000,200   ,48,2000,220   ,261,13);
		set_zhuashou_he();
		move_all(-48.0f,1000,200   ,25,2000,220   ,135,13);
		move_all(-48.0f,1000,200   ,33,2000,220   ,135,13);
		set_zhuashou_kai();
	}
}

void yuantai_na1(uint8_t task)
{
	if(task == 0x01){
		set_zhuashou_kai();
		move_all(40.0f,1000,200   ,0,2000,200   ,278,13);
	}else if(task == 0x02){
		set_zhuashou_kai();
		move_all(63.0f,1000,200   ,18,2000,220   ,295,13);
	}else if(task == 0x03){
		set_zhuashou_kai();
		move_all(63.0f,1000,200   ,18,2000,220   ,261,13);
	}
}

void yuantai_na2(uint8_t task)
{
	if(task == 0x01){
		move_all(-100.0f,1000,220   ,50,2000,220   ,278,13);
		set_zhuashou_he();
		move_all(-48.0f,1000,200   ,25,2000,220   ,135,13);
		move_all(-48.0f,1000,200   ,33,2000,220   ,135,13);
		set_zhuashou_kai();
	}else if(task == 0x02){
		move_all(63.0f,1000,200   ,48,2000,220   ,295,13);
		set_zhuashou_he();
		move_all(20.0f,1000,200   ,25,2000,220   ,295,13);//**********多一个回收的动作
		move_all(-20.0f,1000,200   ,25,2000,220   ,135,13);
		move_all(-48.0f,1000,200   ,25,2000,220   ,135,13);
		move_all(-48.0f,1000,200   ,33,2000,220   ,135,13);
		set_zhuashou_kai();
	}else if(task == 0x03){
		move_all(63.0f,1000,200   ,48,2000,220   ,261,13);
		set_zhuashou_he();
		move_all(-48.0f,1000,200   ,25,2000,220   ,135,13);
		move_all(-48.0f,1000,200   ,33,2000,220   ,135,13);
		set_zhuashou_kai();
	}
}


//if task_choose = 0x01,则为检测转盘处的物块圆心
//if task_choose = 0x02,则为检测码垛处的物块圆心
//distance 为物块的高度
//color 为选择定标到哪一个物块的位置 为0表示任何位置都可以
void transfer_position_wukuai(uint8_t task_choose,float distance,uint8_t color)
{
	x_origin = (Serial_RxPacket[0]-0x30)*1000+(Serial_RxPacket[1]-0x30)*100+(Serial_RxPacket[2]-0x30)*10+(Serial_RxPacket[3]-0x30);
	y_origin = (Serial_RxPacket[4]-0x30)*1000+(Serial_RxPacket[5]-0x30)*100+(Serial_RxPacket[6]-0x30)*10+(Serial_RxPacket[7]-0x30);
	float bilichi = 0;
	if(task_choose == 0x01){
		bilichi = -0.0035f*(distance+80.0f) + 1.1967f;
		x_origin = x_origin - 322;
		y_origin = y_origin - 165;
	}else if(task_choose == 0x02){
		bilichi = -0.0033f*(distance) + 1.1655f;
		x_origin = x_origin - 314;
		y_origin = y_origin - 238;
	}
	direct_x = x_origin * bilichi;
	direct_y = y_origin * bilichi;
	//下面的代码仅仅和颜色有关
	if(color == 2){
		if(Serial_RxPacket[8] == 0x32){
		}else if(Serial_RxPacket[8] == 0x31){
				direct_x = direct_x + distance_wukuai;
		}else if(Serial_RxPacket[8] == 0x33){
				direct_x = direct_x - distance_wukuai;
		}
	}else if(color == 1){
		if(Serial_RxPacket[8] == 0x31){
		}else if(Serial_RxPacket[8] == 0x32){
			direct_x = direct_x - distance_wukuai;
		}else if(Serial_RxPacket[8] == 0x33){
				direct_x = direct_x - 2*distance_wukuai;
		}
	}else if(color == 3){
		if(Serial_RxPacket[8] == 0x33){
		}else if(Serial_RxPacket[8] == 0x32){
			direct_x = direct_x + distance_wukuai;
		}else if(Serial_RxPacket[8] == 0x31){
				direct_x = direct_x + 2*distance_wukuai;
		}
	}
	if(Serial_RxPacket[8] == 0x34){
		direct_y = 5;direct_x = -5;
	}
}


//与任务码相关联，定位色环位置
//fenbian_choose
	//fenbian_choose == 0x01 则为小分辨率
	//fenbian_choose == 0x02 则为大分辨率
//task_num
	//选择移动到对应颜色的位置 为零表示与颜色无关
void transfer_position_sehuan(uint8_t fenbian_choose,uint8_t task_num)
{
	x_origin = (Serial_RxPacket[0]-0x30)*1000+(Serial_RxPacket[1]-0x30)*100+(Serial_RxPacket[2]-0x30)*10+(Serial_RxPacket[3]-0x30);
	y_origin = (Serial_RxPacket[4]-0x30)*1000+(Serial_RxPacket[5]-0x30)*100+(Serial_RxPacket[6]-0x30)*10+(Serial_RxPacket[7]-0x30);
	float x_center,y_center;//x加物块右移//y+物块下移
	if(fenbian_choose == 0x01){
		x_center =316;y_center =238;
		x_origin = x_origin - x_center;
		y_origin = y_origin - y_center;

		direct_x = x_origin * 1.1805555;    //实际尺寸系数
		direct_y = y_origin * 1.1805555;
	}else if(fenbian_choose == 0x02){
		if(Serial_RxPacket[8] == 0x31){
			x_center = x_center_red;y_center = y_center_red;
		}else if(Serial_RxPacket[8] == 0x32){
			x_center = x_center_green;y_center = y_center_green;
		}else if(Serial_RxPacket[8] == 0x33){
			x_center = x_center_blue;y_center = y_center_blue;
		}
		x_origin = x_origin - x_center;
		y_origin = y_origin - y_center;

		direct_x = x_origin * 0.29239766;    //实际尺寸系数
		direct_y = y_origin * 0.29239766;
	}

	if(task_num == 2){
		if(Serial_RxPacket[8] == 0x32){
		}else if(Serial_RxPacket[8] == 0x31){
				direct_x = direct_x + distance_wukuai;
		}else if(Serial_RxPacket[8] == 0x33){
				direct_x = direct_x - distance_wukuai;
		}
	}else if(task_num == 1){
		if(Serial_RxPacket[8] == 0x31){
		}else if(Serial_RxPacket[8] == 0x32){
			direct_x = direct_x - distance_wukuai;
		}else if(Serial_RxPacket[8] == 0x33){
				direct_x = direct_x - 2*distance_wukuai;
		}
	}else if(task_num == 3){
		if(Serial_RxPacket[8] == 0x33){
		}else if(Serial_RxPacket[8] == 0x32){
			direct_x = direct_x + distance_wukuai;
		}else if(Serial_RxPacket[8] == 0x31){
				direct_x = direct_x + 2*distance_wukuai;
		}
	}
	if(Serial_RxPacket[8] == 0x34){
				direct_y = 3;direct_x = -3;
	}
}

void jixie_reset(void)
{
	while(swith_out() == 1){
		LED_Toggle2();
		delay_ms1(50);
	}

	set_zhuashou_kai();
	move_all(0.0f,1000,200   ,0,1000,200   ,68.4,13);
	set_wukuaipingtai_Angle(20.0f,300);
	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
	TIM_Cmd(TIM5, ENABLE);
	while(1){}
}

/*
	先发送命令，等待一段时间如果还没有返回
	则继续发送，直到收到信息，立刻退出
*/
void wait_send_shumeipai(uint8_t message,uint16_t time)
{
	Serial_GetRxFlag();//清空标志位
	Serial_SendByte(message);
	while(1){
		if(Serial_GetRxFlag() == 1){
			break;
		}
	}
}

//定时显示OLED和LCD显示屏
void TIM5_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM5, TIM_IT_Update) == SET)
	{
		imu_scan(fAcc, fGyro, fAngle);
		TIM_ClearITPendingBit(TIM5, TIM_IT_Update);
		OLED_ShowSignedNum(1,1,fAngle[2],3);
		OLED_ShowChar(1,5,'.');
		OLED_ShowNum(1,6,ABS((fAngle[2]-(int)fAngle[2])*1000),3);
		OLED_ShowSignedNum(2,1,angle,3);
		OLED_ShowChar(2,5,'.');
		OLED_ShowNum(2,6,ABS((angle-(int)angle)*1000),3);

	}
}

void clear_ckp(void)
{
	sprintf(tjcstr, "t0.txt=\"  \"");
			HMISends(tjcstr);
	        HMISendb(0xff);//在显示屏上面显示任务
}
