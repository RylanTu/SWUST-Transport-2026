#include "stm32f4xx.h"
#include "usart.h"
#include "delay.h"
#include "board.h"
#include "Emm_V5.h"
#include <math.h>

/* 0=match firmware; 1=parked web placement calibration. */
#define PLACEMENT_CALIBRATION_MODE 0

/* 1=normal run waits for the Jetson vision ready reply, then launches from
 * start zone 2 with no blocked roads; 0=screen/physical start workflow. */
#define AUTO_START_ZONE2_WHEN_VISION_READY 1
#include "raw_grab_config.h"
#include "navigation_config.h"
#include "placement_config.h"
#include "station_fine_geometry.h"
#include "station_one_pass.h"
/* set_yuantai_Angle内部会减7.9°；传入62.8°时实际输出54.9°，
 * 与PWM_Init上电CCR4=805和yuantai初始状态完全一致。 */
#define YAW_HOME_ANGLE_DEG 62.8f
/* 原料抓取中心输出180°；接口会减7.9°，因此命令角为187.9°。 */
#define YAW_RAW_CENTER_ANGLE_DEG (180.0f + 7.9f)
#define YAW_RAW_POSITION2_ANGLE_DEG (YAW_RAW_CENTER_ANGLE_DEG + 17.0f)
#define YAW_RAW_POSITION3_ANGLE_DEG (YAW_RAW_CENTER_ANGLE_DEG - 17.0f)
/* Processing/storage slots are shifted +2 degrees from the old 180/150/210
 * physical yaw references.  Keep the separately measured raw-grasp yaw. */
#define YAW_PROCESS_CENTER_ANGLE_DEG (182.0f + 7.9f)
#define GRIP_CLOSE_COMMAND_ANGLE 1.0f
#define PLACE_STAGE_ROUGH 0
#define PLACE_STAGE_TEMP_FLAT 1
#define PLACE_STAGE_TEMP_STACK 2

#include "uart6_ckp.h"
#include "Serial.h"
#include "yyb_move.h"
#include "imu.h"
#include "PWM.h"
#include "arm_motion_async.h"
#define ARM_RETRACT_ASYNC 1
#include "arm_motion_boundary.h"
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
static void defer_tray_transfer(uint8_t kind,float push,int lift,float yaw);

char message[] = "Hello, BT - 04 from STM32F407!\r\n";

static RouteConfig route_config = {1, 0, 0};
static TaskPlan task_plan;
static MatchStats match_stats;
static Station current_station = ST_START;
static uint8_t vision_online = 0;
static uint8_t qr_request_inflight = 0;
static uint8_t task_plan_ready = 0;
static uint8_t nav_departed_early = 0;
#define PENDING_TRAY_RAW 1
#define PENDING_TRAY_ROUGH 2
static uint8_t pending_tray_load = 0;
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
	hmi_command("click b39,1"); /* Keep all four large code groups on screen during the run. */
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
#include "navigation_graph.h"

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
	uint16_t vision_heartbeat=0;
    memset(&state,0,sizeof(state));
    memset(&calibration,0,sizeof(calibration));
    state.current.start_zone=1;state.valid=1;
	Serial_ClearRxPacket();
	Serial_SendByte('h');
    while(!state.started)
    {
        if(Serial_GetRxMessage(SERIAL_MSG_CALIBRATION))
        {
            uint8_t i;
            for(i=0;i<SERIAL_PAYLOAD_SIZE;++i) payload[i]=Serial_RxPacket[i];
            if(cal_receive(&calibration,payload)) hmi_calibration_reply(&calibration);
        }
        if(cal_tick(&calibration)) hmi_calibration_reply(&calibration);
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
        if(HMI_TakeRoutePacket(&packet))
        {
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
                reply=prestart_receive(&state,&packet);
                if(reply!=255) hmi_prestart_reply(&state);
            }
            heartbeat=0;
        }
        if(state.started) break;
        reply=(calibration.active || screen_imu_hold)?255:prestart_tick(&state,allow_physical_start && !screen_imu_hold && swith_out()==0);
        if(reply!=255) {hmi_prestart_reply(&state);heartbeat=0;}
        if(++heartbeat>=50)
        {
            if(calibration.request.kind==4 && !calibration.pending) hmi_calibration_reply(&calibration);
            else if(!calibration.active && !screen_imu_hold) hmi_prestart_reply(&state);
            heartbeat=0;
        }
        if (!calibration.active && ++vision_heartbeat >= 250)
		{
			Serial_ClearRxPacket();
			Serial_SendByte('h');
			vision_heartbeat = 0;
		}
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

#if AUTO_START_ZONE2_WHEN_VISION_READY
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
    config->start_zone=2;
    config->obstacle_mask=0;
    config->locked=1;
    HMI_LockRouteConfig();
    hmi_show_route_config(config);
    hmi_show_stats(&match_stats,"STARTING");
    return 1;
}
#endif

#include "navigation_route.h"

#include "station_alignment.h"

#include "match_actions.h"

#if PLACEMENT_CALIBRATION_MODE
#include "placement_calibration.h"
#endif

int main(void)
{
	robot_init_2026();
	memset(&task_plan, 0, sizeof(task_plan));
	memset(&match_stats, 0, sizeof(match_stats));

#if PLACEMENT_CALIBRATION_MODE
    /* Dedicated calibration images enter the G-protocol loop immediately.
     * Do not wait for route configuration, launch, QR scan or a raw-area stop. */
    placement_calibration_run();
#endif

	if (
#if AUTO_START_ZONE2_WHEN_VISION_READY
		wait_vision_and_start_zone2(&route_config)
#else
		wait_route_config(&route_config, 1)
#endif
		== 0)
	{
		safe_stop(&match_stats, "CONFIG ERR");
	}
	if (
#if AUTO_START_ZONE2_WHEN_VISION_READY
		!vision_online
#else
		!vision_query(3000U)
#endif
		)
	{
		safe_stop(&match_stats, "VISION OFFLINE");
	}

	mypid.integral = 0;
	WHT101_ANGLEZCali();
	delay_ms1(1000); /* 独立等待IMU零偏写入和首批新角度数据，不能依赖转向动作耗时。 */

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
	hmi_command("click b36,1"); /* Show the end-of-run task and counters. */
	safe_stop(&match_stats, "FINISHED");

	return 0;
}



#include "placement_actions.h"
