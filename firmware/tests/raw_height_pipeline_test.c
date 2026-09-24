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

static volatile uint8_t Serial_RxFlag, Serial_RxType;
static uint8_t Serial_RxPacket[9];
static unsigned request_count, ready_count, request_ready_counts[3];
static unsigned platform_positions[4], platform_count;
static unsigned error_on_request, vision_errors;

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
    unsigned i;
    assert(command==(uint8_t)('j'+request_count));
    assert(request_count<3);
    request_ready_counts[request_count]=ready_count;
    for(i=0;i<8;i++) Serial_RxPacket[i]=position[i];
    Serial_RxPacket[8]=(uint8_t)('1'+request_count);
    Serial_RxType=request_count+1==error_on_request ? SERIAL_MSG_ERROR : SERIAL_MSG_POSITION;
    Serial_RxFlag=1;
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

static uint8_t wait_serial_message(uint8_t command,uint8_t expected,uint32_t timeout)
{
    (void)timeout;
    Serial_ClearRxPacket();
    Serial_SendByte(command);
    return Serial_GetRxMessage(expected);
}

static void delay_ms1(int ms) { (void)ms; }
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
    if(push==40 && lift==0 && yaw==YAW_RAW_CENTER_ANGLE_DEG) ready_count++;
    return 0;
}

#include "../app/raw_height_grasp.h"

int main(void)
{
    TaskPlan plan={{{1,2,3},{1,2,3}}};
    MatchStats stats={0};
    assert(raw_height_collect(0,&plan,&stats));
    assert(stats.grasp_ok==3 && request_count==3);
    assert(request_ready_counts[0]==1);
    assert(request_ready_counts[1]==1);
    assert(request_ready_counts[2]==2);
    assert(platform_count==4 && platform_positions[0]==1 &&
           platform_positions[1]==2 && platform_positions[2]==3 &&
           platform_positions[3]==1);
    request_count=ready_count=platform_count=vision_errors=0;
    error_on_request=2;
    stats.grasp_ok=0;
    assert(!raw_height_collect(0,&plan,&stats));
    assert(request_count==2 && stats.grasp_ok==1 && vision_errors==1);
    assert(ready_count==2 && platform_count==2);
    puts("raw pipeline: next targets requested during arm return");
    return 0;
}
