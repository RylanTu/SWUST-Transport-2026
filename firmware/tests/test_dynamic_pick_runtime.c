/* 编译真正的在线运行头文件，模拟CAN、UART和时间；不替代电机实测。 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>
#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#define DYNAMIC_GRASP_TIMEOUT_MS 20000U
#define DYNAMIC_GRASP_FEEDBACK_MS 120U
#define DYNAMIC_GRASP_COMMAND_MS 160U
#define DYNAMIC_GRASP_ENCODER_PULSES_PER_REV 3200.0f
#define ARM_PUSH_SPEED_RPM 600
#define ARM_LIFT_SPEED_RPM 600
#define YAW_RAW_CENTER_ANGLE_DEG 180
#define TRAY_DROPOFF_LIFT_MM 35
#define ARM_RETRACT_PUSH_MM 10
#define ARM_FORWARD_YAW_DEG 180
#define S_CPOS 10
typedef struct {uint8_t color_order[2][3];} TaskPlan;
typedef struct {unsigned grasp_ok;} MatchStats;
typedef struct {float push_mm,yaw_command_deg;int confirmed;} Placement;
static Placement placement_tray={1,52.9,1};
static uint32_t clock_ms,encoder_seq[7];
static uint32_t encoder_ms[7];
static int32_t encoder[7];
static float pending[7],command_push=40,command_lift,yaw=180;
static uint8_t mailbox[15],ready;
static unsigned mode,closed,stops,sends;
static unsigned close_duration=60,used_duration,accepted_ack;
static uint32_t close_started;
static unsigned cancelled,follow_updates;
static uint32_t pwm_sample_millis(void){return clock_ms;}
static uint32_t failed_batch;
uint32_t can_motion_failure_count(void){return failed_batch;}
static void delay_ms1(unsigned ms){clock_ms+=ms;}
uint32_t arm_position_snapshot(uint8_t addr,int32_t *p){*p=encoder[addr];return encoder_seq[addr];}
uint32_t arm_position_timed_snapshot(uint8_t addr,int32_t *p,uint32_t *ms){*ms=encoder_ms[addr];return arm_position_snapshot(addr,p);}
float arm_yaw_estimated_deg(void){return yaw;}
void arm_yaw_track_target(float a){yaw=a;}
void arm_adopt_feedback_position(float p,float l){command_push=p;command_lift=l;}
static float arm_push_command_position(void){return command_push;}
static float arm_lift_command_position(void){return command_lift;}
static void set_yuantai_Angle(float a,float t){(void)t;yaw=a;}
static void Emm_V5_Stop_Now(uint8_t a,bool s){(void)a;(void)s;stops++;}
static void Emm_V5_Read_Sys_Params(uint8_t a,int p){(void)p;if(mode!=2) {encoder_seq[a]++;encoder_ms[a]=clock_ms;}}
static void Emm_V5_Pos_Control(uint8_t a,uint8_t d,uint16_t s,uint8_t ac,uint32_t p,bool absolute,bool sync){
    (void)s;(void)ac;assert(absolute&&sync);pending[a]=(d?-1.f:1.f)*p;
}
static void Emm_V5_Synchronous_motion(int a){(void)a;if(mode==4){failed_batch++;return;}encoder[5]=(int32_t)roundf(pending[5]*65536/3200);encoder[6]=(int32_t)roundf(pending[6]*65536/3200);}
static uint8_t Serial_TakeDynamic(uint8_t *p){uint8_t r=ready;if(r)memcpy(p,mailbox,15);ready=0;return r;}
static void put(unsigned offset,unsigned value){mailbox[offset]=value&255;mailbox[offset+1]=value>>8;}
static void Serial_Printf(char *fmt,...){
    va_list args;unsigned session,seq;
    if(!strncmp(fmt,"#A",2)){accepted_ack++;return;}
    if(strncmp(fmt,"#D",2))return;
    va_start(args,fmt);session=va_arg(args,int);seq=va_arg(args,int);va_end(args);
    sends++;memset(mailbox,0,15);
    if(mode==7 && closed)return;
    put(0,session+(mode==1));put(2,seq);
    mailbox[4]=mode==3?3:(sends<2?1:2);
    put(5,440);put(7,20);put(9,1800);put(11,20);put(13,close_duration);ready=1;
    if(closed && mode==5){mailbox[4]=1;put(5,450);follow_updates++;}
    if(closed && mode==6)mailbox[4]=3;
    if(closed && mode==9 && sends==3)put(2,2); /* 原编号重试，不重启计时 */
    if(closed && mode==11)mailbox[4]=0;
    if(mode==13 && sends>3 && closed==1) {
        mailbox[4]=clock_ms-close_started<used_duration+100 ? 1:2;
    }
    if((mode==13 || mode==14) && sends==3) {
        mailbox[4]=5;put(7,0);
        if(mode==14)put(7,1500); /* 恢复高度超出硬限位必须拒绝。 */
    }
    /* V4视觉在闭合结束后发完成包；模式12故意一直跟随，不能自动成功。 */
    if(closed && clock_ms-close_started>=used_duration &&
       mode!=6 && mode!=8 && mode!=11 && mode!=12 && !(mode==13 && closed==1) && !((mode==13 || mode==14) && sends==3)) mailbox[4]=4;
    if(closed && mode==12)mailbox[4]=1;
}
void grip_close_start(unsigned ms){closed++;used_duration=ms;close_started=clock_ms;}
int grip_close_done(void){return mode!=8 && (uint32_t)(clock_ms-close_started)>=used_duration;}
void grip_close_cancel(void){cancelled++;}
void grip_open_start(void){}
static void hmi_show_vision_state(const char *s){(void)s;}
static void move_all(float p,int a,int b,int l,int c,int d,float y,int e){(void)a;(void)b;(void)c;(void)d;(void)e;command_push=p;command_lift=l;yaw=y;}
static void set_zhuashou_kai(void){}
static void set_wukuaipingtai_weizhi(int p){(void)p;}
static void arm_retract_pose_to_yaw(float p,int l,float y,float ty,int a,int b){(void)p;(void)l;(void)y;(void)ty;(void)a;(void)b;}
static void wait_tray_index(void){}
static void hmi_show_stats(MatchStats *s,int a){(void)s;(void)a;}
#include "../app/dynamic_pick_runtime.h"
static void reset(unsigned m){
    mode=m;clock_ms=10000;closed=stops=sends=0;ready=0;command_push=40;command_lift=0;yaw=180;
    memset(encoder,0,sizeof encoder);memset(encoder_seq,0,sizeof encoder_seq);
    memset(encoder_ms,0,sizeof encoder_ms);accepted_ack=used_duration=0;
    cancelled=follow_updates=0;failed_batch=0;
}
int main(void){
    float p,l,y;reset(0);assert(dynamic_pick_one(1,&p,&l,&y)==1);
    assert(closed==1);assert(fabsf(p-44)<.05f&&fabsf(l-2)<.05f);assert(stops>=2);
    reset(1);assert(dynamic_pick_one(1,&p,&l,&y)==0);assert(closed==0);
    reset(2);assert(dynamic_pick_one(1,&p,&l,&y)==0);assert(closed==0);
    reset(3);assert(dynamic_pick_one(1,&p,&l,&y)==0);assert(closed==0);
    reset(4);assert(dynamic_pick_one(1,&p,&l,&y)==0);assert(closed==0 && !accepted_ack);
    close_duration=40;reset(0);assert(dynamic_pick_one(1,&p,&l,&y));assert(used_duration==40&&accepted_ack==1);
    unsigned fast_time=clock_ms;
    close_duration=250;reset(0);assert(dynamic_pick_one(1,&p,&l,&y));assert(used_duration==250&&accepted_ack==1);
    assert(clock_ms-fast_time>=210 && clock_ms-fast_time<=250);
    reset(5);assert(dynamic_pick_one(1,&p,&l,&y));assert(follow_updates>0 && fabsf(p-45)<.05f && closed==1);
    reset(6);assert(!dynamic_pick_one(1,&p,&l,&y));assert(closed==1 && cancelled==1);
    reset(7);assert(!dynamic_pick_one(1,&p,&l,&y));assert(cancelled==1);
    reset(8);assert(!dynamic_pick_one(1,&p,&l,&y));assert(cancelled==1);
    reset(9);assert(dynamic_pick_one(1,&p,&l,&y));assert(closed==1 && accepted_ack==2);
    reset(11);assert(!dynamic_pick_one(1,&p,&l,&y));assert(cancelled==1);
    reset(12);assert(!dynamic_pick_one(1,&p,&l,&y));assert(closed==1 && cancelled==1);
    reset(13);assert(dynamic_pick_one(1,&p,&l,&y));assert(cancelled==1 && closed==2);
    reset(14);assert(!dynamic_pick_one(1,&p,&l,&y));assert(closed==1);
    reset(5);clock_ms=0xfffffff0U;assert(dynamic_pick_one(1,&p,&l,&y));assert(closed==1);
    puts("dynamic runtime: capture, stale session, missing encoder, abort passed");return 0;
}
