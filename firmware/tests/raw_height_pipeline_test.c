#include <assert.h>
#include <stdint.h>
#include <stdio.h>

typedef struct { uint8_t color_order[2][3]; } TaskPlan;
typedef struct { unsigned grasp_ok; } MatchStats;

#define SERIAL_MSG_POSITION ((uint8_t)'P')
#define SERIAL_MSG_ERROR ((uint8_t)'E')
#define VISION_TIMEOUT_MS 20000U
#define YAW_RAW_CENTER_ANGLE_DEG 180.0f
#define YAW_HOME_ANGLE_DEG 135.0f
#define PLACEMENT_TRAY_CONFIRMED 1
#include "../app/robot_config.h"
/* 仅管线仿真夹具：旧固定相机映射不允许作为新硬件标定发布。 */
#undef RAW_HEIGHT_CALIBRATED
#define RAW_HEIGHT_CALIBRATED 1
static const PlacementPose pipeline_tray={40,35,52.9f,1};
#define placement_tray pipeline_tray

static volatile uint8_t Serial_RxFlag, Serial_RxType;
static uint8_t Serial_RxPacket[16];
static unsigned request_count, ready_count, request_ready_counts[3], raw_center_moves;
static unsigned platform_positions[4], platform_count;
static unsigned error_on_request, vision_errors;
static unsigned delayed_position_ticks, delayed_position_on_request;
static float last_push, minimum_push=1000.0f;
static uint8_t prefetched_batch=0xff;
static uint8_t defer_last;
static unsigned deferred_count;

static void Serial_ClearRxPacket(void)
{
    unsigned i;
    Serial_RxFlag=0;
    Serial_RxType=0;
    for(i=0;i<sizeof(Serial_RxPacket);i++) Serial_RxPacket[i]=0;
}

static void Serial_SendByte(uint8_t command)
{
    static const uint8_t position[8]={'0','3','9','9','0','1','6','2'};
    static uint8_t request[4];static unsigned bytes;
    request[bytes++]=command;if(command!='\n')return;
    assert(bytes==4 && request[0]=='&' && request[1]=='0');
    assert(request[2]==(uint8_t)('0'+(1U<<request_count)));bytes=0;
    assert(request_count<3);
    request_ready_counts[request_count]=ready_count;
    for(unsigned i=0;i<8;i++) Serial_RxPacket[i]=position[i];
    Serial_RxPacket[8]=(uint8_t)('1'+request_count);Serial_RxPacket[9]='F';
    Serial_RxType=request_count+1==error_on_request ? SERIAL_MSG_ERROR : SERIAL_MSG_POSITION;
    Serial_RxFlag=request_count+1==delayed_position_on_request ? 0 : 1;
    request_count++;
}

static uint8_t Serial_GetRxMessage(uint8_t expected)
{
    if(!Serial_RxFlag||Serial_RxType!=expected) return 0;
    Serial_RxFlag=0;
    return 1;
}

static uint8_t Serial_GetRxFlag(void)
{
    uint8_t flag=Serial_RxFlag;
    Serial_RxFlag=0;
    return flag;
}

static void delay_ms1(int ms)
{
    (void)ms;
    if(delayed_position_on_request==request_count && !Serial_RxFlag &&
       ++delayed_position_ticks>=2100) Serial_RxFlag=1;
}
static void hmi_show_vision_state(const char *message)
{
    (void)message;
    vision_errors++;
}
static void hmi_show_stats(const MatchStats *stats,int unused)
{
    (void)stats;(void)unused;
}
static uint8_t raw_position_failed(void) { return 0; }
static void set_zhuashou_kai(void) {}
static void grip_close_and_wait(void) {}
static void set_wukuaipingtai_weizhi(int pos)
{
    assert(platform_count<4);
    platform_positions[platform_count++]=(unsigned)pos;
}
static int move_all(float push,uint16_t speed,uint8_t accel,float lift,
                    uint16_t lift_speed,uint8_t lift_accel,float yaw,float yaw_speed)
{
    (void)speed;(void)accel;(void)lift_speed;(void)lift_accel;(void)yaw_speed;
    last_push=push;
    if(push<minimum_push) minimum_push=push;
    if(push==40 && lift==0 && yaw==YAW_RAW_CENTER_ANGLE_DEG) ready_count++;
    if((push==40 || push==ARM_RETRACT_PUSH_MM) && lift==0 &&
       yaw==YAW_RAW_CENTER_ANGLE_DEG) raw_center_moves++;
    return 0;
}

static uint8_t take_first_prefetch(uint8_t batch)
{
    uint8_t ready=prefetched_batch==batch;
    prefetched_batch=0xff;
    return ready;
}
#define RAW_HEIGHT_FIRST_POSITION_READY(batch) take_first_prefetch(batch)
static uint8_t mock_defer_last(uint8_t batch,uint8_t slot,MatchStats *stats,
                               float push,float lift,float yaw)
{
    (void)batch;(void)push;(void)lift;(void)yaw;
    if (!defer_last || slot != 2) return 0;
    ++deferred_count;
    ++stats->grasp_ok;
    return 1;
}
#define RAW_HEIGHT_LAST_GRASP_COMPLETE(batch,slot,stats,push,lift,yaw) \
    mock_defer_last(batch,slot,stats,push,lift,yaw)
/* 当前流程先转到准备位再请求；动作桩验证下降/前推及收回接口。 */
static void arm_approach_pose(float start,float push,int lift,float yaw,uint16_t ps,uint16_t ls) {
    assert(start==40 && lift>=0 && lift<=135);
    move_all(push,ps,200,lift,ls,200,yaw,13);
}
static void arm_retract_pose_to_yaw(float push,int lift,float yaw,float next,uint16_t ps,uint16_t ls) {
    (void)push;(void)lift;(void)yaw;move_all(ARM_RETRACT_PUSH_MM,ps,200,0,ls,200,next,13);
}
static unsigned tray_waits;
#define RAW_HEIGHT_WAIT_TRAY() (++tray_waits)
#include "../../tmp/firmware-test-headers/raw_color_first.h"
#include "../../tmp/firmware-test-headers/raw_height_grasp.h"

int main(void)
{
    TaskPlan plan={{{1,2,3},{1,2,3}}};
    MatchStats stats={0};
    delayed_position_on_request=2;
    assert(raw_height_collect(0,&plan,&stats));
    assert(delayed_position_ticks>=2100);
    assert(stats.grasp_ok==3 && request_count==3);
    assert(raw_center_moves==3); /* initial ready + two next-pickup turns */
    assert(request_ready_counts[0]==1); /* 请求必须在摄像头准备位之后，避免运动模糊坐标。 */
    assert(request_ready_counts[1]==2);
    assert(request_ready_counts[2]==3);
    assert(platform_count==4 && platform_positions[0]==1 &&
           platform_positions[1]==2 && platform_positions[2]==3 &&
           platform_positions[3]==1);
    assert(last_push==ARM_RETRACT_PUSH_MM && minimum_push>=0.0f);
    request_count=ready_count=platform_count=vision_errors=0;
    delayed_position_on_request=delayed_position_ticks=0;
    error_on_request=2;
    stats.grasp_ok=0;
    assert(!raw_height_collect(0,&plan,&stats));
    assert(request_count==2 && stats.grasp_ok==1 && vision_errors==1);
    assert(ready_count==2 && platform_count==1);
    request_count=ready_count=platform_count=vision_errors=raw_center_moves=0;
    error_on_request=delayed_position_on_request=delayed_position_ticks=0;
    stats.grasp_ok=0;
    Serial_ClearRxPacket();
    move_all(40,1120,200,0,2200,200,YAW_RAW_CENTER_ANGLE_DEG,13);
    raw_pending_request(1);
    prefetched_batch=0;
    assert(raw_height_collect(0,&plan,&stats));
    assert(request_count==3 && stats.grasp_ok==3);
    assert(request_ready_counts[0]==1 && raw_center_moves==3);
    request_count=ready_count=platform_count=vision_errors=raw_center_moves=0;
    stats.grasp_ok=0;
    defer_last=1;
    Serial_ClearRxPacket();
    assert(raw_height_collect(0,&plan,&stats));
    assert(request_count==3 && stats.grasp_ok==3 && deferred_count==1);
    assert(platform_count==3 && platform_positions[2]==3);
    assert(tray_waits==9);
    puts("raw pipeline: ordered colour requests after settling, delayed reply, error, prefetch and final completion passed");
    return 0;
}
