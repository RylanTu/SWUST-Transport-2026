#include "stm32f4xx.h"
#include "usart.h"
#include "delay.h"
#include "board.h"
#include "Emm_V5.h"
#include <math.h>
#include "start_projection_config.h"

/* 跑图测试模式：1=按规划跑完整地图，不进行识别、抓取和放置；
 * 0=恢复完整比赛流程。 */
/* BASIC_MOTION_ONLY is configured in start_projection_config.h. */

/* IMU一次性静态校准模式：1=只执行校准并保存，0=正常运行。
 * 校准成功并断电后务必改回0重新编译。 */
/* IMU_CALIBRATION_MODE is configured in start_projection_config.h. */

/* 1=独立视觉/机械标定，等待Jetson点动指令；0=正式比赛。 */
/* VISION_MECHANICAL_CALIBRATION_MODE is configured in start_projection_config.h. */

/* 1=上电直接进入RAW GRAB V6独立机械臂标定，不跑图、不扫码。 */
/* RAW_GRAB_DEBUG_MODE is configured in start_projection_config.h. */
/* 1=normal run waits for the Jetson vision ready reply, then launches from
 * start zone 2 with no blocked roads; 0=screen/physical start workflow. */
#define AUTO_START_ZONE2_WHEN_VISION_READY 0
#include "raw_grab_config.h"
#include "navigation_config.h"
#include "placement_config.h"
#include "station_fine_geometry.h"
#include "station_one_pass.h"
/* 1=run map only, stop at each node for web X/Y trim and explicit E continue. */
/* NAV_POINT_CALIBRATION_MODE is configured in start_projection_config.h. */

/* 轮子位置标定模式：1=初始化后只走一段；0=正常选路跑图。
 * AXIS：1为前后(car_move1)，2为横移(car_move2)。 */
/* WHEEL_CALIBRATION_MODE is configured in start_projection_config.h. */
#define WHEEL_CALIBRATION_AXIS 2
#define WHEEL_CALIBRATION_DISTANCE_MM 1000.0f
#define WHEEL_CALIBRATION_DIRECTION (-1.0f)
#define WHEEL_CALIBRATION_ACCELERATION 120
#define WHEEL_CALIBRATION_SPEED 60

/* Arm API angles are physical servo output degrees. */
#define YAW_HOME_ANGLE_DEG 52.9f
/* Raw pickup centre is an actual output angle of 180 degrees. */
#define YAW_RAW_CENTER_ANGLE_DEG 180.0f
#define YAW_RAW_POSITION2_ANGLE_DEG (YAW_RAW_CENTER_ANGLE_DEG + 17.0f)
#define YAW_RAW_POSITION3_ANGLE_DEG (YAW_RAW_CENTER_ANGLE_DEG - 17.0f)
/* Processing/storage slots are shifted +2 degrees from the old 180/150/210
 * physical yaw references.  Keep the separately measured raw-grasp yaw. */
#define YAW_PROCESS_CENTER_ANGLE_DEG 182.0f
#define GRIP_CLOSE_COMMAND_ANGLE 0.0f
#define PLACE_STAGE_ROUGH 0
#define PLACE_STAGE_TEMP_FLAT 1
#define PLACE_STAGE_TEMP_STACK 2

#include "uart6_ckp.h"
#include "Serial.h"
#if RAW_COLOR_FIRST_ENABLED
#include "raw_color_first.h"
#endif

#include "yyb_move.h"
#include "imu.h"
#include "PWM.h"
#include "servo_motion_profile.h"
#include "arm_motion_async.h"
#define ARM_RETRACT_ASYNC 1
#include "arm_motion_boundary.h"
#include "rough_pickup_transition.h"
static uint8_t rough_first_pickup_slot=0, rough_pickup_prepared_slot=0;
static uint8_t rough_pickup_transition_pending=0;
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
static void hmi_command(const char *command);
static void hmi_show_route_config(const RouteConfig *config);
static void hmi_show_task(const TaskPlan *plan);
static void hmi_show_stats(const MatchStats *stats, const char *stage);
static void hmi_show_vision_point(const char *tag);
static void hmi_show_vision_state(const char *state);
static void grip_close_and_wait(void);
/* 正常流程中所有夹取统一使用PWM=500并等待夹紧。 */
#define set_zhuashou_he() grip_close_and_wait()
static uint8_t wait_route_config(RouteConfig *config, uint8_t allow_physical_start);
static void start_projection_restore(void);
static uint8_t navigate_start_to_qr(const RouteConfig *config);
static void navigate_qr_to_raw(const RouteConfig *config);
static void navigate_raw_to_rough(const RouteConfig *config);
static void navigate_rough_to_temp(const RouteConfig *config);
static void navigate_temp_to_raw(const RouteConfig *config);
static void navigate_temp_to_start(const RouteConfig *config);
static uint8_t align_station(uint8_t coarse_command, uint8_t fine_command);
static uint8_t collect_batch(uint8_t batch, const TaskPlan *plan, MatchStats *stats);
static void place_from_platform(uint8_t platform, uint8_t slot, uint8_t stage,
                                float next_yaw, uint8_t next_platform);
static void retrieve_to_platform(uint8_t platform, uint8_t slot, uint8_t last,
                                 float next_yaw);
static void na_impl(uint8_t task,uint8_t last,float next_yaw);
static void na_last(uint8_t task);
static void place_slot(uint8_t slot, uint8_t stage, float next_yaw,
                       uint8_t next_platform);
static uint8_t placement_stage_ready(uint8_t stage);
static uint8_t process_rough(uint8_t batch, const TaskPlan *plan, MatchStats *stats);
static uint8_t place_first_batch(const TaskPlan *plan, MatchStats *stats);
static uint8_t stack_second_batch(const TaskPlan *plan, MatchStats *stats);
static void safe_stop(const MatchStats *stats, const char *reason);
static void wait_tray_index(void);
static void complete_last_tray_transfer(float push,int lift,float yaw);

char message[] = "Hello, BT - 04 from STM32F407!\r\n";

static RouteConfig route_config = {1, 0, 0};
static TaskPlan task_plan;
static MatchStats match_stats;
static Station current_station = ST_START;
static uint8_t vision_online = 0;
static uint8_t qr_request_inflight = 0;
static uint8_t task_plan_ready = 0;
static uint8_t nav_departed_early = 0;
/* Only an empty gripper may finish retracting during road travel. */
static uint8_t tray_clearance_pending = 0;
static void finish_empty_tray_clearance(void);
static uint8_t raw_prefetched_batch = 0xff;
static uint8_t raw_visit_count = 0;
static uint8_t temp_visit_count = 0;
static uint8_t station_prefetched_command = 0;
static uint8_t station_heading_corrections = 0;
static uint8_t station_prefetched_corrections = 0;

static void robot_init_2026(void)
{
	delay_init(168);
	board_init();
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
    const char *page="page0";
    /* Text fields are global-scoped in the native three-page HMI. */
    if(!strcmp(component,"t35") || !strcmp(component,"t40") ||
       !strcmp(component,"t41") || !strcmp(component,"t42")) page="page2";
    else if(!strcmp(component,"t31") || !strcmp(component,"t32") ||
            !strcmp(component,"t33") || !strcmp(component,"t34")) page="page1";
	snprintf(command, sizeof(command), "%s.%s.txt=\"%s\"", page, component, text);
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
	char group[4];
	uint8_t i;
	hmi_set_text("t0", plan->raw_code);
	hmi_set_text("t35", plan->raw_code);
	for (i = 0; i < 4; ++i)
	{
		/* Four large three-digit groups on the new 4.8-inch task page. */
		memcpy(group, plan->raw_code + i * 4, 3);
		group[3] = '\0';
		snprintf(tjcstr, sizeof(tjcstr), "t%u", (unsigned int)(31 + i));
		hmi_set_text(tjcstr, group);
	}
	hmi_command("page 1"); /* Keep all four large code groups on screen during the run. */
}

static void hmi_show_stats(const MatchStats *stats, const char *stage)
{
	unsigned int place_total = (unsigned int)stats->rough_place_ok +
		(unsigned int)stats->temp_flat_ok + (unsigned int)stats->stack_ok;
	if (stage != 0) hmi_set_text("t1", stage);
	if (stage != 0) hmi_set_text("t42", stage);
	snprintf(tjcstr, sizeof(tjcstr), "G%u R%u F%u S%u",
		(unsigned int)stats->grasp_ok,
		(unsigned int)stats->rough_place_ok,
		(unsigned int)stats->temp_flat_ok,
		(unsigned int)stats->stack_ok);
	hmi_set_text("t2", tjcstr);
	snprintf(tjcstr, sizeof(tjcstr), "%u", (unsigned int)stats->grasp_ok);
	hmi_set_text("t40", tjcstr);
	snprintf(tjcstr, sizeof(tjcstr), "%u", place_total);
	hmi_set_text("t41", tjcstr);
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
	/* Recognition retries keep waiting, including raw colours j..o while the
	 * material rotates into view. Station alignment/health checks stay bounded. */
	uint8_t keep_waiting = (command == '1' || command == 'K' || command == 'B' ||
		command == 'G' || command == 'D' || command == 'T' || command == 'C' || command == 'O' ||
		command == '2' || command == 'a' || command == '3' || command == '4' ||
		command == '5' || command == '6' || command == 'b' || command == 'c' ||
		(command >= 'j' && command <= 'o'));
	if (command == '1' && qr_request_inflight)
        qr_request_inflight = 0; /* Preserve the reply from QR-to-raw travel. */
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
		if ((Serial_RxFlag != 0) && (Serial_RxType == SERIAL_MSG_ERROR))
		{
			Serial_GetRxFlag();
			hmi_show_vision_state("VIS ERROR");
			return 0;
		}
		delay_ms1(10);
		if (!keep_waiting) waited += 10;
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
static const NavPoint nav_points[9] = NAV_POINT_INITIALIZER;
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
    if(p->kind==4) return 255; /* handled only by the parked calibration bridge */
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
    /* The PC9 button issues the same request as the screen Start button.
     * Use the confirmed route and the same snapshot/nonce validation. */
    {
        HMI_RoutePacket request=s->current;
        request.kind=3;
        request.token=s->nonce;
        return prestart_receive(s,&request);
    }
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
/* Avoid re-running the screen's complete map repaint on unchanged heartbeats. */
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
    /* State 3 must repeat the start handshake if its response was lost. */
    if(!changed && s->reply!=3) return;
    for(i=0;i<6;i++) hmi_route_reply_snapshot[i]=snapshot[i];
    hmi_route_reply_valid=1;
    /* Reply on the current page: forcing page 0 reloads and flashes the map. */
    /* Callback compares sequence AND full selection; stale replies do not overwrite edits. */
    hmi_number("ackseq",s->current.sequence);
    hmi_number("ackzone",s->current.start_zone);
    hmi_number("ackmask",s->current.obstacle_mask);
    hmi_number("acknonce",s->nonce);
    hmi_number("ackpath",nav_mission.valid?nav_mission.preview:0);
    hmi_number("ackstate",s->reply);
    hmi_command("click b25,1");
}
/* CAL_BRIDGE_TEST_BEGIN: no camera, screen, serial or motor I/O. */
typedef struct {
    HMI_RoutePacket request;
    uint16_t ticks;
    uint8_t active,pending,state,error,quality,coverage,result;
} CalibrationBridge;
static uint8_t cal_request(CalibrationBridge *s,const HMI_RoutePacket *p)
{
    if(p->kind!=4 || p->token<1 || p->token>9 || p->start_zone<1 ||
       p->start_zone>2 || p->obstacle_mask>6 || s->pending) return 0;
    if(s->request.kind==4 && s->state && p->sequence==s->request.sequence &&
       p->token==s->request.token && p->start_zone==s->request.start_zone &&
       p->obstacle_mask==s->request.obstacle_mask) return 3; /* replay completed reply */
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
    snprintf(tjcstr,sizeof(tjcstr),"Q%u%% C%u%% COLOR%u",
        (unsigned)s->quality,(unsigned)s->coverage,(unsigned)(s->state==10?0:s->result));
    hmi_set_text("t16",tjcstr);
    hmi_command("click b47,1");
}

#include "screen_imu_calibration.h"
#include "start_heading_prepare.h"

static uint8_t wait_route_config(RouteConfig *config, uint8_t allow_physical_start)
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
#if !BASIC_MOTION_ONLY
	uint16_t vision_heartbeat=0;
#endif
    memset(&state,0,sizeof(state));
    memset(&calibration,0,sizeof(calibration));
    state.current.start_zone=1;state.valid=1;
#if !BASIC_MOTION_ONLY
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
#if !BASIC_MOTION_ONLY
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
		else if ((Serial_RxFlag != 0) && (Serial_RxType == SERIAL_MSG_ERROR))
		{
			Serial_GetRxFlag();
			vision_online = 0;
			hmi_set_text("t2", "CAM ERROR");
		}
#endif
        if(HMI_TakeRoutePacket(&packet))
        {
            /* A fresh request may come from a restarted screen: always acknowledge it. */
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
                calibration.request.kind=0; /* route edit acknowledges leaving calibration */
                if((packet.kind==2 || packet.kind==3) && !BASIC_MOTION_ONLY && !vision_online) {
                    hmi_set_text("t2","CAM WAIT");
                    continue;
                }
                reply=prestart_receive(&state,&packet);
                if(reply!=255) {
                    /* Calculate route first, then settle/zero before publishing READY. */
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
        reply=(calibration.active || screen_imu_hold)?255:prestart_tick(&state,allow_physical_start && (BASIC_MOTION_ONLY || vision_online) && !screen_imu_hold && swith_out()==0);
        if(reply!=255) {hmi_prestart_reply(&state);heartbeat=0;}
        if(++heartbeat>=50)
        {
            if(calibration.request.kind==4 && !calibration.pending) hmi_calibration_reply(&calibration);
            else if(!calibration.active && !screen_imu_hold) hmi_prestart_reply(&state);
            heartbeat=0;
        }
#if !BASIC_MOTION_ONLY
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

#if AUTO_START_ZONE2_WHEN_VISION_READY && !BASIC_MOTION_ONLY
static uint8_t wait_vision_and_start_zone2(RouteConfig *config)
{
    car_move(0,0,0);
    hmi_show_stats(&match_stats,"WAIT VISION");
    /* Keep the chassis parked until the running vision service answers h.
     * A missing or late Jetson must never turn into an automatic launch. */
    while (1) {
        HMI_RoutePacket packet;
        if (HMI_TakeRoutePacket(&packet)) screen_imu_handle(&packet);
        if (!screen_imu_hold) {
            uint8_t ready = vision_query(3000U);
            /* A screen request may arrive during the vision query. Drain it
             * before deciding to launch, so calibration wins over ready. */
            while (HMI_TakeRoutePacket(&packet)) screen_imu_handle(&packet);
            if (ready && !screen_imu_hold) break;
        }
        delay_ms1(200);
    }
    if (!nav_prepare_mission(2,0,0)) return 0;
    if(!start_heading_prepare()) {
        hmi_show_stats(&match_stats,start_heading_failure);
        return 0;
    }
    config->start_zone=2;
    config->obstacle_mask=0;
    config->locked=1;
    HMI_LockRouteConfig();
    hmi_show_route_config(config);
    hmi_show_stats(&match_stats,"STARTING");
    return 1;
}
#endif

/* REAL-CAR CALIBRATION GATE. Leave 0 until signs, yaw, start offsets,
 * docking, camera correction recovery and swept footprint are field-tested.
 * A graph route is NOT proof that the physical vehicle can safely execute it.
 */
/* User-enabled execution; this does not certify that calibration is complete. */
#define NAV_FIELD_CALIBRATED 1
static const NavPoint nav_node_trims[9] = NAV_TRIM_INITIALIZER;
static const NavPoint nav_start_points[2] = NAV_START_INITIALIZER;
static const float nav_station_yaw[5] = NAV_STATION_YAW_INITIALIZER;
static const float nav_dock_mm[5] = NAV_DOCK_INITIALIZER;
static uint8_t nav_current_node = 2;
static float nav_camera_x = 0, nav_camera_y = 0;
static float nav_heading_target = 0; /* 平移时保持最近一次nav_turn的目标角度。 */
/* Road vectors stay in map coordinates; only chassis commands are reversed. */
static uint8_t nav_road_reversed = 0;
static float nav_road_direction(void) { return nav_road_reversed ? -1.0f:1.0f; }
static float nav_trim_x = 0, nav_trim_y = 0;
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
static float station_heading_error(float measured);
static uint8_t station_heading_ready(void);
static uint8_t station_heading_ready_limit(float tolerance);
#if NAV_POINT_CALIBRATION_MODE
static void nav_point_calibration_pause(uint8_t node);
#endif

/* NAV_TEMP_RAW_DISTANCE_BEGIN */
static uint8_t nav_raw_longitudinal_leg(const NavLeg *leg,Station from,Station to)
{
    uint8_t index;
    if(NAV_POINT_CALIBRATION_MODE) return 0;
    (void)from;
    if(to!=ST_RAW) return 0;
    /* N5 -> N2: apply to this approach regardless of the earlier route. */
    for(index=1;index<leg->count;++index)
        if(leg->nodes[index-1]==4 && leg->nodes[index]==1) return index;
    /* Change only one longitudinal segment even on obstacle detours. */
    for(index=leg->count-1;index>0;--index)
        if(nav_points[leg->nodes[index]].y!=nav_points[leg->nodes[index-1]].y)
            return index;
    return 0;
}

static float nav_raw_longitudinal_extra(Station from,Station to)
{
    if(NAV_POINT_CALIBRATION_MODE || !NAV_RAW_ROUTE_COMP_ENABLED) return 0.0f;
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
        /* Positive extra always points from the junction toward raw,
         * rather than following an arbitrary detour edge's travel sign. */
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
        safe_stop(&match_stats,error==MOTION_IMU_STALE ? "NAV IMU STALE":"NAV POS TIMEOUT");
}

static void nav_world_translate(float x,float y,int speed)
{
    if (x != 0) { PID_car_move_distance(0,-nav_road_direction()*NAV_WORLD_X_SIGN*x,nav_heading_target,speed); nav_require_motion(); }
    if (y != 0) { PID_car_move_distance(-nav_road_direction()*NAV_WORLD_Y_SIGN*y,0,nav_heading_target,speed); nav_require_motion(); }
}

static void nav_start_diagonal(float x,float y)
{
    /* One coordinated two-axis move between the start centre and road node.
     * Heading PID remains active; software startup/braking ramps preserve travel distance. */
    if(x!=0 || y!=0)
        PID_car_move_distance(-nav_road_direction()*NAV_WORLD_Y_SIGN*y,-nav_road_direction()*NAV_WORLD_X_SIGN*x,
                              nav_heading_target,NAV_START_SPEED);
    nav_require_motion();
}

static void nav_compensate_raw_arrival(Station target,float *dx,float *dy)
{
    float length=sqrtf(*dx * *dx + *dy * *dy);
    if(NAV_POINT_CALIBRATION_MODE || !NAV_RAW_ROUTE_COMP_ENABLED || target!=ST_RAW || length<0.01f) return;
    /* Keep the incoming direction even when an obstacle changes the route.
     * This is a terminal distance correction, not a new stop or chassis yaw. */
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
    /* Repeating the target does not prove the chassis stayed at that angle.
     * Check measured yaw before skipping a road departure correction. */
    imu_scan(fAcc, fGyro, fAngle);
    if (fAngle[2] != fAngle[2] || fabsf(fAngle[2])>360.0f)
    { hmi_show_vision_state("IMU INVALID"); return 0; }
    error=station_heading_error(fAngle[2]);
    if (turn_delta > -0.5f && turn_delta < 0.5f) {
        if(fabsf(error)<=tolerance) return 1;
        turn_delta=error;
    }
    /* Visual heading trim can make a nominal half-turn 168..180 degrees.
     * Keep the damped turn profile in that whole range on both visits. */
    /* Framed diagnostic: Jetson logs it without treating it as a command. */
    snprintf(diagnostic,sizeof(diagnostic),"~TURN:%d:%d\n",
             (int)yaw,(int)fAngle[2]);
    Serial_SendString(diagnostic);
    long_turn = fabsf(turn_delta) >= 150.0f;
    mypid.integral = 0;
    if (long_turn)
    {
        /* Seed the half-turn's intended sign before the first IMU sample.
         * At +/-180 the IMU may report either side of the wrap boundary. */
        mypid.error = turn_delta >= 0.0f ?
            (turn_delta < 170.0f ? 170.0f : turn_delta) :
            (turn_delta > -170.0f ? -170.0f : turn_delta);
        mypid.lastError = mypid.error;
        PID_move(0, 0, 0, 2000, yaw, 5);
    }
    else
    {
        /* Seed the new heading error before the first derivative calculation.
         * Carrying the preceding translation's error produces a target-step
         * kick when the chassis switches from travelling to turning. */
        mypid.error = error;
        mypid.lastError = error;
        PID_move(0, 0, 0, 2000, yaw, 0);
    }
    /* Retry only when the measured heading still exceeds the station tolerance. */
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    delay_ms1(50);
    imu_scan(fAcc, fGyro, fAngle);
    error = station_heading_error(fAngle[2]);
    if (fabsf(error) > tolerance)
        PID_move(0, 0, 0, 2000, yaw, long_turn ? 6 : 3);
    return station_heading_ready_limit(tolerance);
}

static void nav_turn(float yaw)
{
    if(!nav_turn_checked(yaw)) safe_stop(&match_stats,"TURN NOT READY");
}

/* Returning to the start zone keeps the road heading and body-frame sign.
 * The final diagonal connector must use that same frame. */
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


static uint8_t nav_camera_adjust(float x, float y, int speed);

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
            if(NAV_STATION_NO_RING_RETREAT_ENABLED && Serial_RxPacket[9]=='N' && !retreated) {
                retreated=1;
                hmi_show_vision_state("NO RING RETREAT");
                if(!nav_camera_adjust(0,-NAV_STATION_NO_RING_RETREAT_MM,NAV_COARSE_ALIGN_SPEED)) return 0;
                continue; /* Fresh observation after movement, never stale alignment. */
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
            continue; /* Re-detect three rings before line/coarse alignment. */
        }
        if (Serial_RxPacket[9] != 'A')
        { hmi_show_vision_state("LINE VIS VERSION"); return 0; }
        /* Three-ring geometry supplies XY only. Keep the nominal IMU
         * heading even when the camera is installed at an angle. */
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
    /* Restore the stable station move: stage four relative step targets,
     * then start them together. Do not overlay road velocity PID on this move.
     * Heading is checked at both ends; the next image measures residual XY. */
    car_move_xy_position(x,y,70,(uint16_t)speed);
    nav_camera_x += x;
    nav_camera_y += y;
    return station_heading_ready();
}

static void nav_leave_station(void)
{
    /* Local camera corrections end at this station. The next graph leg uses
     * its configured distance unchanged, without reversing the correction. */
    nav_camera_x = nav_camera_y = 0;
    nav_road_reversed=NAV_TEMP_REVERSE_DEPARTURE_ENABLED && current_station==ST_TEMP;
#if !NAV_POINT_CALIBRATION_MODE
    PID_car_move_distance(nav_dock_mm[current_station], 0, nav_heading_target, NAV_DOCK_SPEED);
    nav_require_motion();
#endif
    /* Keep the nominal half-turn frame; only correct small visual yaw trim. */
    nav_turn(nav_road_reversed ? nav_station_yaw[ST_TEMP]:0);
    nav_undo_node_trim();
}

/* Only request a colour after preserving the QR task in task_plan. Position
 * replies share the UART packet buffer and must not replace an unread task. */
static float nav_raw_lateral_extra(uint8_t zone,Station from,Station target,uint8_t visits)
{
    if(!NAV_RAW_ROUTE_COMP_ENABLED || !NAV_RAW_LATERAL_COMP_ENABLED || target!=ST_RAW) return 0;
    if(from==ST_TEMP) return NAV_TEMP_TO_RAW_LATERAL_EXTRA_MM;
    if(visits!=0) return 0;
    if(zone==1) return NAV_START1_FIRST_RAW_LATERAL_EXTRA_MM;
    return zone==2 ? NAV_FIRST_RAW_LATERAL_EXTRA_MM:0;
}

static void raw_request_first(uint8_t batch)
{
    if(raw_prefetched_batch==batch) return;
    if(!task_plan_ready) {
        if(!Serial_GetRxMessage(SERIAL_MSG_TASK)) return;
        if(!parse_task_plan(&task_plan)) safe_stop(&match_stats,"TASK INVALID");
        task_plan_ready=1;
        qr_request_inflight=0;
    }
    Serial_ClearRxPacket();
#if RAW_COLOR_FIRST_ENABLED
    raw_pending_request(raw_colour_mask(task_plan.color_order[batch]));
#else
    Serial_SendByte((uint8_t)('j'+3U*batch));
#endif
    raw_prefetched_batch=batch;
    hmi_show_vision_state("RAW LOCATING");
}

static Station nav_arrival_target;
static uint8_t nav_arm_prepared;
static void nav_prepare_arrival(void)
{
#if !BASIC_MOTION_ONLY && !NAV_POINT_CALIBRATION_MODE
    float yaw;
    if(nav_arm_prepared || tray_clearance_pending ||
       (nav_arrival_target!=ST_RAW && nav_arrival_target!=ST_ROUGH &&
        nav_arrival_target!=ST_TEMP)) return;
    yaw=nav_arrival_target==ST_RAW ? YAW_RAW_CENTER_ANGLE_DEG :
                                   YAW_PROCESS_CENTER_ANGLE_DEG;
    set_yuantai_Angle(yaw,900.0f);
    if(nav_arrival_target==ST_RAW) {
        /* Preparation needs no colour/task reply. Keep the lift at zero
         * and extend the slide while the camera/arm turns toward raw. */
        move_all1(40.0f,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,yaw,13);
    }
    if(nav_arrival_target==ST_ROUGH || nav_arrival_target==ST_TEMP)
        move_all1(STATION_DETECT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,
                  ARM_LIFT_SPEED_RPM,200,yaw,13);
    if(nav_arrival_target==ST_RAW || nav_arrival_target==ST_TEMP)
        Serial_SendByte('p');
    nav_arm_prepared=1;
#endif
}

/* Called only after the last workpiece is released and the arm has
 * retracted to slide 10 mm / lift 0. Retreat from the fixture first;
 * the arm's home yaw can finish while the chassis departs. */
static void nav_depart_after_last_piece(void)
{
    uint16_t waited = 0;
    if (tray_clearance_pending) return; /* Departure starts in nav_go_path. */
    set_yuantai_Angle(YAW_HOME_ANGLE_DEG, 900.0f);
    nav_leave_station();
    while (!yuantai_motion_done() && waited < 1500)
    { delay_ms1(20); waited += 20; }
    if (!yuantai_motion_done()) safe_stop(&match_stats, "ARM YAW TIMEOUT");
    nav_departed_early = 1;
}

/* The final grasp must clear the workpieces before yawing toward the tray.
 * In particular, the old all-axis command could start yaw at full extension. */
static void complete_last_tray_transfer(float push,int lift,float yaw)
{
    uint16_t waited = 0;
    int lifted = lift > ARM_YAW_START_LIFT_MM ? ARM_YAW_START_LIFT_MM : lift;
    /* Keep the selected final destination until release. In colour-first
     * mode the third pickup can belong to any of the three tray slots. */
    move_all(push,ARM_PUSH_SPEED_RPM,200,lifted,ARM_LIFT_SPEED_RPM,200,yaw,13);
    arm_retract_begin(push,lifted,yaw,
                            placement_tray.yaw_command_deg,ARM_FINAL_RETRACT_SPEED_RPM,ARM_LIFT_SPEED_RPM);
    /* Release onto the vehicle before any navigation can start. */
    while (!yuantai_motion_done() && waited < 1500)
    { delay_ms1(20); waited += 20; }
    if (!yuantai_motion_done()) safe_stop(&match_stats, "ARM YAW TIMEOUT");
    wait_tray_index();
    move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,
             placement_tray.yaw_command_deg,13);
    move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,TRAY_DROPOFF_LIFT_MM,ARM_LIFT_SPEED_RPM,200,
             placement_tray.yaw_command_deg,13);
    set_zhuashou_kai();
    tray_clearance_pending = 1;
}

/* The block is already on the tray. Finish only empty-gripper motions
 * after the chassis motor timer starts, keeping the last destination until lifted clear. */
static void finish_empty_tray_clearance(void)
{
    if (!tray_clearance_pending) return;
    move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,
             placement_tray.yaw_command_deg,13);
    move_all(ARM_RETRACT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,
             placement_tray.yaw_command_deg,13);
    set_wukuaipingtai_weizhi(1);
    set_yuantai_Angle(YAW_HOME_ANGLE_DEG,900.0f);
    tray_clearance_pending = 0;
}

/* NAV_LATERAL_ROUTE_BEGIN */
/* Offset the last lateral road leg so the following approach stays straight.
 * A route with no lateral leg carries the offset in its final two-axis move. */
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
    /* Shorten only the incoming edge of an actual right-angle turn at N5.
     * The following edge retains its configured vector; do not add it back. */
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

static void nav_go_path(const RouteConfig *config, Station target,
                        uint8_t target_node, const NavLeg *joined,
                        uint8_t consumed_legs)
{
    const NavLeg *leg;
    uint8_t i,j,k,shorten,center_corner=0,qr_vertex=0;
    float longitudinal_extra,lateral_extra=0;
    uint8_t lateral_leg;
    const char *stages[5]={"RETURN","TO QR","TO RAW","TO ROUGH","TO TEMP"};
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
    for(k=1;k+1<leg->count;++k)
        if(leg->nodes[k]==4) { center_corner=k; break; }
    shorten=nav_raw_longitudinal_leg(leg,current_station,target);
    longitudinal_extra=nav_raw_longitudinal_extra(current_station,target);
#if !BASIC_MOTION_ONLY
    lateral_extra=nav_raw_lateral_extra(config->start_zone,current_station,target,raw_visit_count);
#endif
    lateral_leg=nav_raw_lateral_leg(leg,lateral_extra);
    if (tray_clearance_pending) PID_set_overlap_work(finish_empty_tray_clearance);
    nav_arrival_target=target;
    nav_arm_prepared=0;
    nav_road_reversed=NAV_TEMP_REVERSE_DEPARTURE_ENABLED && current_station==ST_TEMP;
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
    /* QR is already docked at road yaw 0 without visual/dock translations.
     * Two redundant nav_turn(0) calls otherwise hold still for about 8 seconds.
     * Translation PID still maintains yaw; other departures keep alignment. */
    if (!(current_station == ST_QR && nav_heading_target == 0 &&
          nav_camera_x == 0 && nav_camera_y == 0 && nav_dock_mm[ST_QR] == 0))
    {
        if (current_station != ST_START && !nav_departed_early)
            nav_leave_station();
        if(!nav_road_reversed) nav_turn(0);
    }
    nav_departed_early = 0;
    if(target==ST_QR || (current_station==ST_START && joined)) {
        for(k=1;k<leg->count;k++) if(leg->nodes[k]==5) { qr_vertex=k;break; }
    }
    if(current_station==ST_QR && target==ST_RAW)
        qr_vertex=NAV_QR_AT_START_VERTEX;
    i = 1;
#if NAV_CURVE_ENABLED && !NAV_POINT_CALIBRATION_MODE
    {
        RoutePathPoint points[ROUTE_PATH_MAX_POINTS];
        uint8_t eligible=leg->count>=2;
        for(k=0;k<leg->count;++k) {
            uint8_t node=leg->nodes[k];
            if(k==0) {
                points[k].x=-nav_road_direction()*NAV_WORLD_Y_SIGN*nav_points[node].y;
                points[k].y=-nav_road_direction()*NAV_WORLD_X_SIGN*nav_points[node].x;
            } else {
                float dx,dy;
                nav_travel_delta(leg,k,shorten,longitudinal_extra,lateral_leg,lateral_extra,&dx,&dy);
                /* Accumulate vectors so shortening Y cannot tilt the next
                 * lateral segment or change its commanded X distance. */
                points[k].x=points[k-1].x-nav_road_direction()*NAV_WORLD_Y_SIGN*dy;
                points[k].y=points[k-1].y-nav_road_direction()*NAV_WORLD_X_SIGN*dx;
            }
            if(nav_node_trims[node].x!=0 || nav_node_trims[node].y!=0)
                eligible=0;
        }
        if(eligible) {
            float dx=points[leg->count-1].x-points[leg->count-2].x;
            float dy=points[leg->count-1].y-points[leg->count-2].y;
            nav_compensate_raw_arrival(target,&dx,&dy);
            points[leg->count-1].x=points[leg->count-2].x+dx;
            points[leg->count-1].y=points[leg->count-2].y+dy;
        }
        /* Oct 3 road geometry and integrated startup/braking ramps.
         * Reversals use the original fallback. */
        if(eligible) PID_set_scan_vertex(qr_vertex);
        if(eligible && PID_car_move_path_with_corner(points,leg->count,
                  NAV_CURVE_RADIUS_MM,nav_heading_target,NAV_ROUTE_SPEED,center_corner,
                  0,
                  nav_prepare_arrival)) {
            for(k=1;k<leg->count;++k) {
                uint8_t edge=nav_edge_index(leg->nodes[k-1],leg->nodes[k]);
                snprintf(tjcstr,sizeof(tjcstr),"b%u.bco=9227",(unsigned)edge+12);
                hmi_command(tjcstr);
            }
            nav_current_node=leg->nodes[leg->count-1];
            i=leg->count;
        }
    }
#endif
    nav_require_motion();
    while (i < leg->count)
    {
        float dx,dy;
        unsigned segment_scan=0;
        float segment_speed=NAV_ROUTE_SPEED;
        /* Incoming QR edge ends at local vertex 1; departing QR starts at 0. */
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
        /* Join only orthogonal, untrimmed road legs. The node remains inside
         * the union of both 400 mm lanes throughout the 80 mm radius bend. */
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
                /* Reserve an interior QR corner for the next curve rather
                 * than using its incoming leg to finish the previous curve. */
                if (!(joined && end + 1 < leg->count && leg->nodes[end] == 5) &&
                    sqrtf(dx*dx + dy*dy) >= 2.0f * NAV_CURVE_RADIUS_MM &&
                    sqrtf(curve_dx*curve_dx + curve_dy*curve_dy) >=
                        2.0f * NAV_CURVE_RADIUS_MM)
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
            snprintf(tjcstr,sizeof(tjcstr),"N%u>N%u",(unsigned)leg->nodes[k-1]+1,(unsigned)leg->nodes[k]+1);
            hmi_set_text("t3",tjcstr);
            snprintf(tjcstr,sizeof(tjcstr),"b%u.bco=1183",(unsigned)edge+12);hmi_command(tjcstr);
        }
        if(j+1==leg->count) {
#if NAV_CURVE_ENABLED && !NAV_POINT_CALIBRATION_MODE
            if(curved) nav_compensate_raw_arrival(target,&curve_dx,&curve_dy);
            else
#endif
                nav_compensate_raw_arrival(target,&dx,&dy);
            PID_set_arrival_work(nav_prepare_arrival,900);
        }
#if NAV_CURVE_ENABLED && !NAV_POINT_CALIBRATION_MODE
        if (curved)
        {
            RoutePathPoint corner_points[3];
            corner_points[0].x=corner_points[0].y=0;
            corner_points[1].x=-nav_road_direction()*NAV_WORLD_Y_SIGN*dy;
            corner_points[1].y=-nav_road_direction()*NAV_WORLD_X_SIGN*dx;
            corner_points[2].x=corner_points[1].x-nav_road_direction()*NAV_WORLD_Y_SIGN*curve_dy;
            corner_points[2].y=corner_points[1].y-nav_road_direction()*NAV_WORLD_X_SIGN*curve_dx;
            PID_set_scan_vertex(segment_scan);
            if (!PID_car_move_path_with_corner(corner_points,3,NAV_CURVE_RADIUS_MM,
                    nav_heading_target,segment_speed,
                    slow_corner,0,
                    j+1==leg->count ? nav_prepare_arrival:0))
                { nav_require_motion(); safe_stop(&match_stats, "CURVE INVALID"); }
        }
        else
#endif
        if (segment_scan && (dx!=0 || dy!=0)) {
            RoutePathPoint scan_points[2];
            scan_points[0].x=scan_points[0].y=0;
            scan_points[1].x=-nav_road_direction()*NAV_WORLD_Y_SIGN*dy;
            scan_points[1].y=-nav_road_direction()*NAV_WORLD_X_SIGN*dx;
            PID_set_scan_vertex(segment_scan);
            if(!PID_car_move_path_with_corner(scan_points,2,0,nav_heading_target,
                    segment_speed,0,0,j+1==leg->count ? nav_prepare_arrival:0))
                { nav_require_motion(); safe_stop(&match_stats,"SCAN PATH INVALID"); }
        }
        else if (dx != 0 || dy != 0)
            PID_car_move_distance_with_work(-nav_road_direction()*NAV_WORLD_Y_SIGN * dy,
                                             -nav_road_direction()*NAV_WORLD_X_SIGN * dx,
                                             nav_heading_target,
                                             segment_speed,
                                             0);
        nav_require_motion();
        for (k = i; k <= j; ++k)
        {
            uint8_t edge=nav_edge_index(leg->nodes[k-1],leg->nodes[k]);
            snprintf(tjcstr,sizeof(tjcstr),"b%u.bco=9227",(unsigned)edge+12);hmi_command(tjcstr);
        }
        nav_current_node = leg->nodes[j];
#if NAV_POINT_CALIBRATION_MODE
        nav_apply_node_trim(nav_current_node);
        nav_point_calibration_pause(nav_current_node);
#endif
        i = j + 1;
    }
    nav_mission.cursor += consumed_legs;
    current_station = target;
#if !NAV_POINT_CALIBRATION_MODE
    nav_apply_node_trim(target_node);
#if !BASIC_MOTION_ONLY
    if (target == ST_RAW || target == ST_ROUGH || target == ST_TEMP)
    {
        /* Every preceding station leaves slide 10/lift 0/home yaw; the first
         * QR-to-raw trip starts at slide/lift 0 and home yaw. Start the folded
         * arm's station yaw before the chassis' final IMU-controlled turn. */
        /* Open/settle the shared camera while the chassis finishes docking.
         * Position requests still wait until both chassis and yaw are still. */
        nav_prepare_arrival();
    }
#endif
#if !BASIC_MOTION_ONLY
    /* A purely lateral approach has no longitudinal edge to extend.
     * Apply its raw offset once here, in the same fixed map direction. */
    if(target==ST_RAW && shorten==0 && longitudinal_extra!=0.0f)
        nav_world_translate(0,nav_points[1].y<nav_points[4].y ?
                               -longitudinal_extra:longitudinal_extra,NAV_TRIM_SPEED);
#endif
    nav_face_arrival(target);
    if (target != ST_START) PID_car_move_distance(-nav_dock_mm[target], 0, nav_heading_target, NAV_DOCK_SPEED);
    nav_require_motion();
#if !BASIC_MOTION_ONLY
    if (target == ST_RAW || target == ST_ROUGH || target == ST_TEMP)
    {
        uint16_t waited = 0;
        /* The camera must finish turning before a raw-area coordinate
         * request; a frame taken during yaw would be geometrically stale. */
        while (!yuantai_motion_done() && waited < 1500)
        {
            delay_ms1(20);
            waited += 20;
        }
        if (!yuantai_motion_done()) safe_stop(&match_stats, "ARM YAW TIMEOUT");
        /* Docking and camera yaw are both complete: request the first image
         * immediately, before the next station routine runs. */
        if (target == ST_RAW)
        {
            uint8_t batch = raw_visit_count++;
            /* Camera is stable: request now, while slide preparation finishes.
             * A completed QR reply is parsed before a position can replace it. */
            raw_request_first(batch);
            arm_wait_push();
        }
        else if (target == ST_TEMP)
        {
            uint8_t command;
            arm_wait_push(); /* New frames require the camera/slide to be still. */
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
    nav_go_path(config,target,target_node,0,1);
}

/* Join approved legs for a straight QR crossing or an enabled 90-degree
 * curve. A reversal still needs a stop. Preserve the planned graph edges. */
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

/* Keep the compact pose until launch; restore while the chassis departs. */
static uint8_t start_projection_pending;


static void start_projection_prepare(void)
{
#if START_PROJECTION_ACTIVE
    hmi_show_stats(&match_stats, "START POSE");
    delay_ms1(START_PROJECTION_PUSH_DELAY_MS);
    move_all(START_PROJECTION_PUSH_MM, ARM_PUSH_SPEED_RPM, 200,
             0, ARM_LIFT_SPEED_RPM, 200, START_PROJECTION_YAW_DEG, 13);
    start_projection_pending = 1;
#endif
}

static void start_projection_restore(void)
{
    if (!start_projection_pending) return;
    /* Retract at the folded angle before swinging back to the legacy home.
     * Lift stays at zero throughout; do not redefine either axis zero. */
    move_all(0, ARM_PUSH_SPEED_RPM, 200, 0, ARM_LIFT_SPEED_RPM, 200,
             START_PROJECTION_YAW_DEG, 13);
    /* Slide is retracted: restore the tray alongside the arm rotation. */
    set_wukuaipingtai_Angle(TRAY_LEGACY_BOOT_ANGLE_DEG, 300);
    move_all(0, ARM_PUSH_SPEED_RPM, 200, 0, ARM_LIFT_SPEED_RPM, 200,
             ARM_LEGACY_BOOT_YAW_DEG, 13);
    while (!wukuaipingtai_motion_done()) delay_ms1(2);
    start_projection_pending = 0;
}


/* START_PROJECTION_TEST_END */

static uint8_t navigate_start_to_qr(const RouteConfig *config)
{
    NavLeg joined;
    /* Nominal start centre (2250,150)/(2250,2250); field calibration required. */
    hmi_show_stats(&match_stats,"TO QR");
    nav_current_node = config->start_zone == 1 ? 2 : 8;
    if (!NAV_FIELD_CALIBRATED) safe_stop(&match_stats, "CAL NEEDED");
    nav_turn(0);
    /* PID starts chassis control before running this foreground arm work. */
    PID_set_overlap_work(start_projection_restore);
    nav_start_diagonal(nav_points[nav_current_node].x-nav_start_points[config->start_zone-1].x,
                       nav_points[nav_current_node].y-nav_start_points[config->start_zone-1].y);
#if NAV_POINT_CALIBRATION_MODE
    nav_apply_node_trim(nav_current_node);
    nav_point_calibration_pause(nav_current_node);
#endif
    /* Scan video throughout the approach to the QR waypoint. */
#if !BASIC_MOTION_ONLY
    Serial_SendByte('q');
#if !NAV_POINT_CALIBRATION_MODE
    if (nav_join_qr_route(config,&joined))
    {
        /* Jetson can decode the video window as the vehicle crosses QR.
         * Request the first valid task before passing the board. */
        Serial_ClearRxPacket();
        Serial_SendByte('1');
        qr_request_inflight = 1;
        hmi_show_stats(&match_stats,"QR SCANNING");
        nav_go_path(config,ST_RAW,1,&joined,2);
        return 1;
    }
#endif
#endif
    nav_go(config, ST_QR, 5);
    return 0;
}
static void raw_prefetch_first(uint8_t batch)
{
    /* Navigation already started the 40 mm approach independently of QR.
     * Finish any pending approach without restarting either moving axis. */
    /* The first visit requests colour after QR is parsed; later visits prefetch. */
    if (raw_prefetched_batch != batch) safe_stop(&match_stats, "RAW PREFETCH");
    move_all(40.0f, ARM_PUSH_SPEED_RPM, 200, 0, ARM_LIFT_SPEED_RPM, 200,
             YAW_RAW_CENTER_ANGLE_DEG, 13);
}
static uint8_t raw_take_prefetched_first(uint8_t batch)
{
    uint8_t ready = raw_prefetched_batch == batch;
    raw_prefetched_batch = 0xff;
    return ready;
}
static void navigate_qr_to_raw(const RouteConfig *config)
{
    nav_go(config, ST_RAW, 1);
#if !BASIC_MOTION_ONLY && !NAV_POINT_CALIBRATION_MODE
    if (task_plan_ready) raw_prefetch_first(0);
#endif
}

static void navigate_raw_to_rough(const RouteConfig *config) { nav_go(config, ST_ROUGH, 7); }
static void navigate_rough_to_temp(const RouteConfig *config) { nav_go(config, ST_TEMP, 3); }
static void navigate_temp_to_raw(const RouteConfig *config)
{
    nav_go(config, ST_RAW, 1);
#if !BASIC_MOTION_ONLY && !NAV_POINT_CALIBRATION_MODE
    raw_prefetch_first(1);
#endif
}
static void navigate_temp_to_start(const RouteConfig *config)
{
    float dx,dy,forward,lateral;
    nav_go(config, ST_START, config->start_zone == 1 ? 2 : 8);
    nav_undo_node_trim();
    dx=nav_start_points[config->start_zone-1].x-nav_points[nav_current_node].x;
    dy=nav_start_points[config->start_zone-1].y-nav_points[nav_current_node].y;
    /* Convert the nominal entry first, then add body-relative corrections.
     * The extra forward/left distances must not flip on reverse departures. */
    forward=-nav_road_direction()*NAV_WORLD_Y_SIGN*dy+NAV_PARK_FORWARD_EXTRA_MM;
    lateral=-nav_road_direction()*NAV_WORLD_X_SIGN*dx-NAV_PARK_LEFT_EXTRA_MM;
    PID_car_move_distance(forward,lateral,nav_heading_target,NAV_START_SPEED);
    nav_require_motion();
    nav_road_reversed=0; /* Clear only after entering the start zone. */
}

static uint8_t align_station_once(uint8_t coarse_command, uint8_t fine_command)
{
    float coarse_x, coarse_y, coarse_move_x, coarse_move_y;
    float fine_x, fine_y, fine_move_x, fine_move_y;
    float gain_x, gain_y;
    float retry_total_x = 0.0f, retry_total_y = 0.0f;
    uint8_t fine_retry = 0,coarse_ready=0;
    float coarse_heading, coarse_camera_x, coarse_camera_y;
    uint8_t coarse_corrections;
    if (!station_acquire_position(coarse_command,&coarse_ready)) return 0;
    /* The Jetson validates two consecutive ring centres per response. */
    if (!coarse_ready && !wait_serial_message(coarse_command, SERIAL_MSG_POSITION, VISION_TIMEOUT_MS)) return 0;
    if (Serial_RxPacket[8] == '4') { hmi_show_vision_state("COARSE FAIL"); return 0; }
    hmi_show_vision_point("C");
    transfer_position_sehuan(0x01, 0x02);
    coarse_x = direct_x; coarse_y = direct_y;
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
    /* Fine positioning uses a fresh native centre after coarse movement.
     * Visual line angles never change the IMU heading target. */
    gain_x=gain_y=STATION_INITIAL_MOTION_GAIN;
    while(1) {
        uint8_t corrections;
        if(!wait_serial_message(fine_command,SERIAL_MSG_POSITION,VISION_TIMEOUT_MS)) return 0;
        if(Serial_RxPacket[8]=='4') {hmi_show_vision_state("FINE CHECK FAIL");return 0;}
        hmi_show_vision_point("F");
        transfer_position_sehuan(0x02,0x02);
        fine_x=station_fine_x_mm(x_origin); fine_y=station_fine_y_mm(y_origin);
        if(fabsf(fine_x)<=STATION_FINE_TOLERANCE_MM &&
           fabsf(fine_y)<=STATION_FINE_TOLERANCE_MM) {
            corrections=station_heading_corrections;
            if(!station_heading_ready()) return 0;
            if(station_heading_corrections==corrections) return 1;
            if(fine_retry>=STATION_FINE_RETRY_MAX) return 0;
            ++fine_retry;continue; /* Gyro trim also requires a fresh fine frame. */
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
static uint8_t align_station(uint8_t coarse_command, uint8_t fine_command)
{
    uint8_t attempt;
    move_all(STATION_DETECT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,
             YAW_PROCESS_CENTER_ANGLE_DEG,13);
    /* One initial round plus one complete retry. Each round reacquires the
     * ring line, coarse centre and fine centre at the car's current pose.
     * Do not restore the old pose or reuse the preceding round's gain. */
    for(attempt=0;attempt<2;++attempt) {
        if(attempt) hmi_show_vision_state("ALIGN RETRY");
        if(align_station_once(coarse_command,fine_command)) return 1;
    }
    /* User-selected continuation: this is a skipped alignment, not proof
     * of alignment success. Caller proceeds with its configured grab/place. */
    hmi_show_vision_state("ALIGN SKIP GO");
    return 1;
}
/* ALIGN_STATION_RETRY_END */

static uint8_t raw_position_failed(void)
{
	uint8_t i;
	/* Green also uses code 4; only the zero-coordinate packet means failure. */
	if (Serial_RxPacket[8] != '4') return 0;
	for (i = 0; i < 8; i ++)
	{
		if (Serial_RxPacket[i] != '0') return 0;
	}
	return 1;
}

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
#define RAW_HEIGHT_WAIT_TRAY() wait_tray_index()
#include "raw_height_grasp.h"
static uint8_t collect_batch(uint8_t batch, const TaskPlan *plan, MatchStats *stats)
{
    return raw_height_collect(batch,plan,stats);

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
    /* Tray interpolation has completed; no extra fixed dwell. */
}

static void place_from_platform(uint8_t platform, uint8_t slot, uint8_t stage,
                                float next_yaw, uint8_t next_platform)
{
	/* The preceding operation must leave the arm raised and retracted. */
	/* After the previous slot was raised and retracted, turn straight to the
	 * tray pickup angle instead of visiting home yaw in between. */
	set_wukuaipingtai_weizhi(platform);
	move_all(ARM_RETRACT_PUSH_MM, ARM_PUSH_SPEED_RPM, 200, 0, ARM_LIFT_SPEED_RPM, 200,
	         placement_tray.yaw_command_deg, 13);
	wait_tray_index(); /* No slide extension until the tray has stopped. */
	move_all(placement_tray.push_mm, ARM_PUSH_SPEED_RPM, 200, 0, ARM_LIFT_SPEED_RPM, 200,
	         placement_tray.yaw_command_deg, 13);
	move_all(placement_tray.push_mm, ARM_PUSH_SPEED_RPM, 200, TRAY_PICKUP_LIFT_MM, ARM_LIFT_SPEED_RPM, 200,
	         placement_tray.yaw_command_deg, 13);
	grip_close_and_wait();
	place_slot(slot, stage, next_yaw, next_platform);
}

static void retrieve_to_platform(uint8_t platform, uint8_t slot, uint8_t last,
                                 float next_yaw)
{
	set_wukuaipingtai_weizhi(platform);
    if (last) na_last(slot);
    else na_impl(slot,0,next_yaw);
}

/* Return to the original colour's tray slot even when pickup order changes. */
static uint8_t tray_platform_for_slot(const uint8_t ground_slots[3], uint8_t slot)
{
    uint8_t i;
    for(i=0;i<3;++i) if(ground_slots[i]==slot) return i+1;
    return 0;
}

static uint8_t process_rough(uint8_t batch, const TaskPlan *plan, MatchStats *stats)
{
	uint8_t i;
	hmi_show_stats(stats, (batch == 0) ? "ROUGH B1" : "ROUGH B2");
	if (align_station('7', '8') == 0) return 0;
	/* Normal navigation already completed the folded-arm turn while docking.
	 * In node calibration mode navigation does not pre-turn the arm. */
#if NAV_POINT_CALIBRATION_MODE
	move_all(ARM_RETRACT_PUSH_MM, 1000, 200, 0, 1000, 200,
	         YAW_PROCESS_CENTER_ANGLE_DEG, 13);
#endif
	rough_first_pickup_slot=station_slot_order[0];
	rough_pickup_prepared_slot=0;
    rough_pickup_transition_pending=0;
	/* Slot poses still require physical confirmation before automatic use. */
	if (!placement_stage_ready(PLACE_STAGE_ROUGH))
	{ hmi_show_vision_state("ROUGH POSE UNSET"); return 0; }
	for (i = 0; i < 3; i ++)
	{
		uint8_t slot=station_slot_order[i];
		uint8_t platform=tray_platform_for_slot(plan->rough_slot[batch],slot);
		float next_yaw = i == 2 ?
			placement_rough_pickup[rough_first_pickup_slot - 1].yaw_command_deg :
			placement_tray.yaw_command_deg;
        uint8_t next_platform = i == 2 ?
            tray_platform_for_slot(plan->rough_slot[batch],rough_first_pickup_slot) :
            tray_platform_for_slot(plan->rough_slot[batch],station_slot_order[i+1]);
        rough_pickup_transition_pending = i == 2;
		place_from_platform(platform, slot,
		                    PLACE_STAGE_ROUGH, next_yaw, next_platform);
		stats->rough_place_ok ++;
		hmi_show_stats(stats, 0);
	}
	for (i = 0; i < 3; i ++)
	{
        uint8_t slot=station_slot_order[i];
        uint8_t platform=tray_platform_for_slot(plan->rough_slot[batch],slot);
		float next_yaw = i < 2 ?
			placement_rough_pickup[station_slot_order[i + 1] - 1].yaw_command_deg :
			placement_tray.yaw_command_deg;
		retrieve_to_platform(platform, slot, i == 2, next_yaw);
		stats->grasp_ok ++;
		hmi_show_stats(stats, 0);
	}
    /* All three blocks are released onto the vehicle before departure. */
    nav_depart_after_last_piece();
	return 1;
}

static uint8_t place_first_batch(const TaskPlan *plan, MatchStats *stats)
{
	uint8_t i;
	if (!placement_stage_ready(PLACE_STAGE_TEMP_FLAT))
	{ hmi_show_vision_state("TEMP POSE UNSET"); return 0; }
	hmi_show_stats(stats, "TEMP FLAT");
	if (align_station('7', '8') == 0) return 0;
	for (i = 0; i < 3; i ++)
	{
		uint8_t slot=station_slot_order[i];
		uint8_t platform=tray_platform_for_slot(plan->temp_slot,slot);
		uint8_t next_platform=i==2 ? 1 :
			tray_platform_for_slot(plan->temp_slot,station_slot_order[i+1]);
		place_from_platform(platform, slot, PLACE_STAGE_TEMP_FLAT,
		                    i == 2 ? YAW_HOME_ANGLE_DEG : placement_tray.yaw_command_deg,
		                    next_platform);
		stats->temp_flat_ok ++;
		hmi_show_stats(stats, 0);
	}
	/* The last placement ended at the safe retracted pose. */
	nav_depart_after_last_piece();
	return 1;
}

static uint8_t stack_second_batch(const TaskPlan *plan, MatchStats *stats)
{
	uint8_t i;
	uint8_t ground_slots[3];
	if (!placement_stage_ready(PLACE_STAGE_TEMP_STACK))
	{ hmi_show_vision_state("STACK POSE UNSET"); return 0; }
	hmi_show_stats(stats, "TEMP STACK");
	if (align_station('9', '0') == 0) return 0;
	/* Each second-batch tray colour stacks over the first batch's same colour. */
	for(i=0;i<3;++i)
		ground_slots[i]=plan->temp_slot_by_color[plan->color_order[1][i]];
	for (i = 0; i < 3; i ++)
	{
		uint8_t slot=station_slot_order[i];
		uint8_t platform=tray_platform_for_slot(ground_slots,slot);
		uint8_t next_platform=i==2 ? 1 :
			tray_platform_for_slot(ground_slots,station_slot_order[i+1]);
		place_from_platform(platform, slot, PLACE_STAGE_TEMP_STACK,
		                    i == 2 ? YAW_HOME_ANGLE_DEG : placement_tray.yaw_command_deg,
		                    next_platform);
		stats->stack_ok ++;
		hmi_show_stats(stats, 0);
	}
	nav_depart_after_last_piece();
	return 1;
}

static void safe_stop(const MatchStats *stats, const char *reason)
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

static void grip_close_and_wait(void)
{
	/* Claw zero degrees maps directly to PWM=500. */
	set_zhuashou_Angle(GRIP_CLOSE_COMMAND_ANGLE, GRIP_CLOSE_TIME_MS);
}

/* Register diagnostics only: never change the PWM or GPIO configuration. */
static const char *grip_pwm_readback(int selector)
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

#if RAW_GRAB_DEBUG_MODE
#include "raw_debug_alignment.h"
#endif
#if VISION_MECHANICAL_CALIBRATION_MODE || RAW_GRAB_DEBUG_MODE
#include "vision_mechanical_calibration.h"
#endif
#if NAV_POINT_CALIBRATION_MODE
#include "nav_point_calibration.h"
#endif

#if NAV_DISTANCE_TEST_MODE
#include "nav_distance_test.h"
#endif

int main(void)
{
	robot_init_2026();
	memset(&task_plan, 0, sizeof(task_plan));
	memset(&match_stats, 0, sizeof(match_stats));

#if NAV_DISTANCE_TEST_MODE
    nav_distance_test_run(); /* Screen start only; no vision or arm workflow. */
#endif

#if VISION_MECHANICAL_CALIBRATION_MODE || RAW_GRAB_DEBUG_MODE
    /* Dedicated calibration images enter the G-protocol loop immediately.
     * Do not wait for route configuration, launch, QR scan or a raw-area stop. */
    vision_mechanical_calibration_run();
#endif

#if IMU_CALIBRATION_MODE
	/* 将车辆水平放置并保持静止，按下启动开关后开始一次性校准。 */
	dianji_move_flag = 0;
	car_move(0, 0, 0);
	hmi_show_stats(&match_stats, "IMU CAL READY");
	if (wait_route_config(&route_config, 0) == 0)
	{
		safe_stop(&match_stats, "IMU START ERR");
	}
	hmi_show_stats(&match_stats, "KEEP STILL 3S");
	delay_ms1(3000);
	if (WitStartAccCali() != WIT_HAL_OK)
	{
		safe_stop(&match_stats, "IMU CAL START ERR");
	}
	hmi_show_stats(&match_stats, "IMU CAL 8S");
	delay_ms1(8000);
	if (WitStopAccCali() != WIT_HAL_OK)
	{
		safe_stop(&match_stats, "IMU CAL SAVE ERR");
	}
	delay_ms1(1000);
	safe_stop(&match_stats, "IMU CAL DONE");
#else
#if WHEEL_CALIBRATION_MODE
	/* 原位置控制标定，不经过按时间运行的PID平移。 */
#if WHEEL_CALIBRATION_AXIS == 1
	hmi_show_stats(&match_stats, "CAL Y 1000MM");
	car_move1(0,
		WHEEL_CALIBRATION_DIRECTION * WHEEL_CALIBRATION_DISTANCE_MM,
		WHEEL_CALIBRATION_ACCELERATION,
		WHEEL_CALIBRATION_SPEED);
	safe_stop(&match_stats, "CAL Y DONE");
#elif WHEEL_CALIBRATION_AXIS == 2
	hmi_show_stats(&match_stats, "CAL X 1000MM");
	car_move2(WHEEL_CALIBRATION_DIRECTION * WHEEL_CALIBRATION_DISTANCE_MM,
		0,
		WHEEL_CALIBRATION_ACCELERATION,
		WHEEL_CALIBRATION_SPEED);
	safe_stop(&match_stats, "CAL X DONE");
#else
#error "WHEEL_CALIBRATION_AXIS must be 1 or 2"
#endif
#else
    start_projection_prepare();

	if (
#if AUTO_START_ZONE2_WHEN_VISION_READY && !BASIC_MOTION_ONLY && !NAV_POINT_CALIBRATION_MODE
		wait_vision_and_start_zone2(&route_config)
#else
		wait_route_config(&route_config, 1)
#endif
		== 0)
	{
		safe_stop(&match_stats, "CONFIG ERR");
	}
#if NAV_POINT_CALIBRATION_MODE
    nav_point_calibration_run(&route_config); /* Dedicated parked/manual node routing loop. */
#elif BASIC_MOTION_ONLY
	hmi_show_stats(&match_stats, "MOTION TEST");
	mypid.integral = 0;
/* Road yaw was verified after route calculation, before start. */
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
	if (
#if AUTO_START_ZONE2_WHEN_VISION_READY
		!vision_online
#else
		!vision_online
#endif
		)
	{
		safe_stop(&match_stats, "VISION OFFLINE");
	}

	mypid.integral = 0;
/* Road yaw was verified after route calculation, before start. */

	if (!navigate_start_to_qr(&route_config))
    {
        /* A reversal or an ineligible corner keeps the QR waypoint stop. */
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
    raw_request_first(0); /* Preserve a position reply already being prefetched. */
    raw_prefetch_first(0);
#if RAW_GRAB_DEBUG_MODE
	/* 正常进站位置作为实物标定起点；调试循环不自动移动车身。 */
	vision_mechanical_calibration_run();
#endif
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
	hmi_command("page 2"); /* Show the end-of-run task and counters. */
	safe_stop(&match_stats, "FINISHED");
#endif
#endif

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
	move_all(ARM_RETRACT_PUSH_MM,1000,200   ,0,2000,200   ,270.1f,13);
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
	move_all1(ARM_RETRACT_PUSH_MM,1000,200   ,0,2000,200   ,270.1f,13);
	set_zhuashou_kai();

	car_move1(0,-1000+90,150,200);
	move_all1(40.0f,1000,200   ,0,2000,200   ,270.1f,13);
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
	move_all(60.0f,1000,200   ,0,2000,200   ,270.1f,13);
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
	move_all1(ARM_RETRACT_PUSH_MM,1000,200   ,0,1000,200   ,270.1f,13);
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
	move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,1000,200   ,127.1f,13);
	set_zhuashou_he();
	//色换放置第一个
	fangzhi(task[0]);
	set_wukuaipingtai_weizhi(0x02);
	delay_ms1((int)shengjiang_control(33,2000,240));
	//物块平台抓物块
	move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,1000,200   ,127.1f,13);
	set_zhuashou_he();

	//色环放置第二个
	fangzhi(task[1]);
	set_wukuaipingtai_weizhi(0x03);
	delay_ms1((int)shengjiang_control(33,2000,240));
	//物块平台抓物块
	move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,2000,200   ,127.1f,13);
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
	move_all1(ARM_RETRACT_PUSH_MM,1000,200   ,0,1000,200   ,270.1f,13);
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
	move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,1000,200   ,127.1f,13);
	set_zhuashou_he();
	//色环放置第一个
	fangzhi(task[0]);
	set_wukuaipingtai_weizhi(0x02);
	delay_ms1((int)shengjiang_control(33,2000,240));

	//物块平台抓物块
	move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,1000,200   ,127.1f,13);
	set_zhuashou_he();
	//色环放置第二个
	fangzhi(task[1]);
	set_wukuaipingtai_weizhi(0x03);
	delay_ms1((int)shengjiang_control(33,2000,240));

	//物块平台抓物块
	move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,2000,200   ,127.1f,13);
	set_zhuashou_he();
	//放置第三个
	fangzhi(task[2]);

	//复位到识别的位置
	set_wukuaipingtai_weizhi(0x01);
	move_all1(ARM_RETRACT_PUSH_MM,1000,200   ,0,1000,200   ,270.1f,13);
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
	move_all1(40.0f,1000,200   ,0,2000,200   ,270.1f,13);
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
	move_all(60.0f,1000,200   ,0,2000,200   ,270.1f,13);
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
	move_all1(ARM_RETRACT_PUSH_MM,1000,200   ,0,1000,200   ,270.1f,13);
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
	move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,1000,200   ,127.1f,13);
	set_zhuashou_he();
	//色环放置第一个
	fangzhi(task[3]);
	set_wukuaipingtai_weizhi(0x02);
	delay_ms1((int)shengjiang_control(33,2000,240));
	move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,1000,200   ,127.1f,13);//物块平台抓物块
	set_zhuashou_he();

	//色环放置第二个
	fangzhi(task[4]);
	set_wukuaipingtai_weizhi(0x03);
	delay_ms1((int)shengjiang_control(33,2000,240));
	move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,2000,200   ,127.1f,13);//物块平台抓物块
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
	move_all1(ARM_RETRACT_PUSH_MM,1000,200   ,0,1000,200   ,270.1f,13);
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
	move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,1000,200   ,127.1f,13);//物块平台抓物块
	set_zhuashou_he();
	//放置第一个
	fangzhi_maduo(task[3]);
	set_wukuaipingtai_weizhi(0x02);
	delay_ms1((int)shengjiang_control(33,2000,240));
	move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,1000,200   ,127.1f,13);//物块平台抓物块
	set_zhuashou_he();

	//放置第二个
	fangzhi_maduo(task[4]);
	set_wukuaipingtai_weizhi(0x03);
	delay_ms1((int)shengjiang_control(33,2000,240));
	move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,2000,200   ,127.1f,13);//物块平台抓物块
	set_zhuashou_he();

	//放置第三个
	fangzhi_maduo(task[5]);
	set_wukuaipingtai_weizhi(0x01);
	//回到启停区
	PID_move(-30,0,0,300,90,1);//回退
	car_move1(140,220+650,180,180);//从绿色出发
	move_all1(0.0f,1000,200   ,0,1000,200   ,56.9f,13);

	mypid.integral = 0;PID_move(0,0,0,1000,0,0);
	PID_move(0,0,0,1000,0,3);

	car_move1(140,2000-150,180,180);
	car_move2(-130,0,150,150);//在粗加工区往前靠

	jixie_reset();
}
#endif

static const PlacementPose *placement_slots(uint8_t stage)
{
	if (stage == PLACE_STAGE_ROUGH) return placement_rough_flat;
	if (stage == PLACE_STAGE_TEMP_FLAT) return placement_temp_flat;
	if (stage == PLACE_STAGE_TEMP_STACK) return placement_temp_stack;
	return 0;
}

static uint8_t placement_pose_ready(const PlacementPose *pose)
{
	return pose && pose->confirmed == 1 &&
	       pose->push_mm >= 1.0f && pose->push_mm <= 190.0f &&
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
	for (slot = 0; slot < 3; ++slot)
	{
		if (!placement_pose_ready(&poses[slot])) return 0;
		if (stage == PLACE_STAGE_ROUGH &&
		    !placement_pose_ready(&placement_rough_pickup[slot])) return 0;
	}
	return 1;
}

static void place_slot(uint8_t slot, uint8_t stage, float next_yaw,
                       uint8_t next_platform)
{
	const PlacementPose *poses = placement_slots(stage);
	const PlacementPose *pose;
	if (!poses || slot < 1 || slot > 3 || !placement_stage_ready(stage))
		safe_stop(&match_stats, "PLACE POSE UNSET");
	pose = &poses[slot - 1];
	/* Rise 8 mm from the tray pickup pose before yaw; the rest of
     * the lift may overlap arm rotation. Completion is timed. */
	move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,TRAY_PICKUP_TURN_LIFT_MM,ARM_LIFT_SPEED_RPM,200,
	         placement_tray.yaw_command_deg,13);
	/* The lifted block still overlaps the next tray block until the arm has
     * swung outward. TIM2 starts indexing only at physical yaw >=120 deg. */
	if (next_platform) set_wukuaipingtai_after_arm_yaw(next_platform,
                                      TRAY_INDEX_ARM_CLEAR_YAW_DEG);
    /* Stay at the tray's 1 mm slide position: do not visit the 10 mm
     * ground-retraction waypoint with a block held over the tray. */
    if (TRAY_PICKUP_TURN_LIFT_MM > ARM_YAW_START_LIFT_MM)
        move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,ARM_YAW_START_LIFT_MM,
                 ARM_LIFT_SPEED_RPM,200,placement_tray.yaw_command_deg,13);
    move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,
             pose->yaw_command_deg,13);
	if (stage == PLACE_STAGE_TEMP_STACK)
		arm_stack_approach_pose(pose->push_mm,pose->lift_mm,pose->yaw_command_deg,
		                        ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
	else
		arm_approach_pose(placement_tray.push_mm,pose->push_mm,pose->lift_mm,
		                  pose->yaw_command_deg,ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
	set_zhuashou_kai();
	/* The last rough placement goes straight to its first ground pickup.
     * All earlier placements and storage releases retain the normal fold. */
    if(stage==PLACE_STAGE_ROUGH && rough_pickup_transition_pending) {
        rough_pickup_transition_pending=0;
        if(rough_first_pickup_slot>=1 && rough_first_pickup_slot<=3 &&
           arm_prepare_rough_pickup(pose,&placement_rough_pickup[rough_first_pickup_slot-1])) {
            rough_pickup_prepared_slot=rough_first_pickup_slot;
            return;
        }
    }
	/* Release interpolation is complete; retract immediately. */
    if (stage == PLACE_STAGE_TEMP_STACK)
        arm_stack_retract_pose(pose->push_mm,pose->yaw_command_deg,next_yaw,
                               ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
    else
        arm_retract_pose_to_yaw(pose->push_mm,pose->lift_mm,
                                pose->yaw_command_deg,next_yaw,
                                ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
}

void fangzhi(uint8_t task) { place_slot(task,PLACE_STAGE_ROUGH,placement_tray.yaw_command_deg,0); }
void fangzhi_maduo(uint8_t task) { place_slot(task,PLACE_STAGE_TEMP_STACK,placement_tray.yaw_command_deg,0); }

static void na_impl(uint8_t task,uint8_t last,float next_yaw)
{
	const PlacementPose *pose;
	if (task < 1 || task > 3 || !placement_stage_ready(PLACE_STAGE_ROUGH))
		safe_stop(&match_stats, "PICK POSE UNSET");
	pose = &placement_rough_pickup[task - 1];
	/* The final rough release may have already positioned the empty claw
     * above this first pickup. Lower directly without replaying lift zero. */
    if(rough_pickup_prepared_slot==task) {
        rough_pickup_prepared_slot=0;
        move_all(pose->push_mm,ARM_PUSH_SPEED_RPM,200,pose->lift_mm,
                 ARM_LIFT_SPEED_RPM,200,pose->yaw_command_deg,13);
    } else {
        rough_pickup_prepared_slot=0;
        move_all(ARM_RETRACT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,pose->yaw_command_deg,13);
        arm_approach_pose(ARM_RETRACT_PUSH_MM,pose->push_mm,pose->lift_mm,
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
	move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,
	         placement_tray.yaw_command_deg,13);
	move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,TRAY_DROPOFF_LIFT_MM,ARM_LIFT_SPEED_RPM,200,
	         placement_tray.yaw_command_deg,13);
	set_zhuashou_kai();
	/* Release interpolation is complete; retract immediately. */
	/* Empty gripper: clear the tray to the yaw gate, then turn to the next
	 * ground pickup while the remaining lift returns to zero. */
	arm_retract_pose_to_yaw(placement_tray.push_mm,TRAY_DROPOFF_LIFT_MM,
	                        placement_tray.yaw_command_deg,next_yaw,
	                        ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
}

void na(uint8_t task) { na_impl(task,0,placement_tray.yaw_command_deg); }
static void na_last(uint8_t task) { na_impl(task,1,placement_tray.yaw_command_deg); }

void yuantai_na(uint8_t task)
{
	if(task == 0x01){
		set_zhuashou_kai();
		move_all(ARM_RETRACT_PUSH_MM,1000,220   ,50,2000,220   ,YAW_RAW_CENTER_ANGLE_DEG,13);
		set_zhuashou_he();
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,10,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		set_zhuashou_kai();
	}else if(task == 0x02){
		set_zhuashou_kai();
		move_all(63.0f,1000,200   ,48,2000,220   ,YAW_RAW_POSITION2_ANGLE_DEG,13);
		set_zhuashou_he();
		move_all(20.0f,1000,200   ,25,2000,220   ,YAW_RAW_POSITION2_ANGLE_DEG,13);//**********多一个回收的动作
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,10,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,25,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		set_zhuashou_kai();
	}else if(task == 0x03){
		set_zhuashou_kai();
		move_all(63.0f,1000,200   ,48,2000,220   ,YAW_RAW_POSITION3_ANGLE_DEG,13);
		set_zhuashou_he();
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,10,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		set_zhuashou_kai();
	}
}

void yuantai_na1(uint8_t task)
{
	if(task == 0x01){
		set_zhuashou_kai();
		move_all(40.0f,1000,200   ,0,2000,200   ,YAW_RAW_CENTER_ANGLE_DEG,13);
	}else if(task == 0x02){
		set_zhuashou_kai();
		move_all(63.0f,1000,200   ,18,2000,220   ,YAW_RAW_POSITION2_ANGLE_DEG,13);
	}else if(task == 0x03){
		set_zhuashou_kai();
		move_all(63.0f,1000,200   ,18,2000,220   ,YAW_RAW_POSITION3_ANGLE_DEG,13);
	}
}

void yuantai_na2(uint8_t task)
{
	if(task == 0x01){
		move_all(ARM_RETRACT_PUSH_MM,1000,220   ,50,2000,220   ,YAW_RAW_CENTER_ANGLE_DEG,13);
		set_zhuashou_he();
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,10,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		set_zhuashou_kai();
	}else if(task == 0x02){
		move_all(63.0f,1000,200   ,48,2000,220   ,YAW_RAW_POSITION2_ANGLE_DEG,13);
		set_zhuashou_he();
		move_all(20.0f,1000,200   ,25,2000,220   ,YAW_RAW_POSITION2_ANGLE_DEG,13);//**********多一个回收的动作
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,10,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,25,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		set_zhuashou_kai();
	}else if(task == 0x03){
		move_all(63.0f,1000,200   ,48,2000,220   ,YAW_RAW_POSITION3_ANGLE_DEG,13);
		set_zhuashou_he();
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,10,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,2000,220   ,YAW_HOME_ANGLE_DEG,13);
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
		bilichi *= 2464.0f/1080.0f; /* Full-sensor working pixels vs old crop. */
		x_origin = x_origin - RAW_IMAGE_CENTER_U;
		y_origin = y_origin - RAW_IMAGE_CENTER_V;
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
	if(raw_position_failed()){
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
	move_all(0.0f,1000,200   ,0,1000,200   ,60.5f,13);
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
