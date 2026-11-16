#define RAW_TARGET_APPROACH_PUSH_RPM 2000U
#define RAW_TARGET_APPROACH_YAW_RATE_DEG_S 240.0f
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
#define DYNAMIC_GRASP_COMMAND_MS 600U
#define DYNAMIC_GRASP_IMAGE_AGE_MS 500U
#define DYNAMIC_GRASP_REPLY_RTT_MS 500U
#define DYNAMIC_GRASP_ENCODER_PULSES_PER_REV 3200.0f
#define ARM_PUSH_SPEED_RPM 600
#define ARM_LIFT_SPEED_RPM 600
#define RAW_PICK_LIFT_UP_ACCEL 240U
#define YAW_RAW_CENTER_ANGLE_DEG 180
#define RAW_PICK_OBSERVE_PUSH_MM 118.8f
#define RAW_PICK_OBSERVE_YAW_DEG 284.4f
#define TRAY_DROPOFF_LIFT_MM 35
#define ARM_TRANSFER_AXIS_ACCEL 255U
#define ARM_LIFT_TRANSFER_ACCEL 200U
#define RAW_PICK_PUSH_TRAVEL_RPM 2000U
#define RAW_PICK_PUSH_SCAN_RPM 800U
#define RAW_PICK_PUSH_ALIGN_RPM RAW_PICK_PUSH_TRACK_RPM
#define RAW_PICK_PUSH_COMMAND_EPS_MM .2f
#define RAW_OBSERVE_TRANSFER_YAW_RATE_DEG_S 200.f
#define RAW_OBSERVE_TRANSFER_PUSH_RPM 2000U
#define RAW_SCAN_YAW_RATE_DEG_S 60.f
#define RAW_RETURN_YAW_RATE_DEG_S 320.f
#define RH_REACH_OFFSET_MM 115.74828255f
#define RH_REACH_PER_PUSH 1.059669354f
#define RH_YAW_SIGN -1.f
#define RH_PUSH_MIN_MM 1.f
#define RH_PUSH_MAX_MM 200.f
#define RH_YAW_MIN_DEG 0.f
#define RH_YAW_MAX_DEG 360.f
/* 批次模拟使用真实近侧轨道点，不能以盘心当作抓取点。 */
#define RAW_RETURN_DISK_CENTER_X_MM 242.6227512f
#define RAW_RETURN_DISK_CENTER_Y_MM 0.f
#define RAW_RETURN_CLEARANCE_MM 60.f
#define RAW_RETURN_PHASE_ERROR_DEG 3.f
#define RAW_RETURN_DISK_SPEED_BOUND_DEG_S 0.f
#define RAW_RETURN_PUSH_RATE_MM_S 600.f
#define RAW_RETURN_PLAN_BUDGET_MS 250U
#define RAW_PICK_PUSH_TRACK_RPM 1800U
#define RAW_LOADED_YAW_RATE_DEG_S 120.f
#define RAW_TRAY_BYPASS_EXTRA_MM 0.f
#define RAW_SIDE_MIN_PUSH_MM 120.f
#define RAW_SIDE_CROSS_PUSH_MM 125.f
#define RAW_SIDE_EXIT_OFFSET_DEG 35.f
#define RAW_TRAY_BLEND_YAW_DEG 6.f
#define TRAY_INDEX_ARM_CLEAR_YAW_DEG 223.5f
#define ARM_RETRACT_PUSH_MM 10
#define S_CPOS 10
typedef struct {uint8_t color_order[2][3];} TaskPlan;
typedef struct {unsigned grasp_ok;} MatchStats;
typedef struct {float push_mm,yaw_command_deg;int confirmed;} Placement;
static Placement placement_tray={55,155.2f,1};
static uint32_t clock_ms,encoder_seq[7];
static uint32_t encoder_ms[7];
static int32_t encoder[7];
static float pending[7],command_push=40,command_lift,yaw=180;
static float ARM_FORWARD_YAW_DEG=180;
static uint8_t mailbox[15],ready;
static unsigned mode,closed,stops,sends;
static unsigned fallback_warnings;
static unsigned close_duration=60,used_duration,accepted_ack;
static uint32_t close_started;
static unsigned cancelled,follow_updates;
static unsigned snapshot_interrupt_injected;
static unsigned batch_tray_requests,batch_retracts,batch_outer_turns;
static unsigned direct_lift_commands,direct_push_commands;
static unsigned lift_target_commands;
static unsigned loaded_blend_pending;
static uint32_t pwm_sample_millis(void){return clock_ms;}
static uint32_t failed_batch;
static unsigned staged_mask;
uint32_t can_motion_failure_count(void){return failed_batch;}
void arm_can_diagnostic(uint8_t a,uint32_t *q,uint32_t *r,uint32_t *id,uint8_t *d,uint8_t *b){(void)a;*q=*r=*id=0;*d=0;memset(b,0,8);}
static void delay_ms1(unsigned ms){clock_ms+=ms;}
uint32_t arm_position_snapshot(uint8_t addr,int32_t *p){*p=encoder[addr];return encoder_seq[addr];}
static unsigned carry_lift_pending,feedback_during_lift;
uint32_t arm_position_timed_snapshot(uint8_t addr,int32_t *p,uint32_t *ms){
    if(addr==6 && carry_lift_pending)feedback_during_lift++;
    /* 模拟取本轮now之后、读CAN快照之前，中断带来晚1ms的新反馈。 */
    if(mode==15 && sends && addr==5 && !snapshot_interrupt_injected){
        snapshot_interrupt_injected=1;clock_ms++;encoder_ms[addr]=clock_ms;encoder_seq[addr]++;
    }
    *ms=encoder_ms[addr];return arm_position_snapshot(addr,p);
}
float arm_yaw_estimated_deg(void){return yaw;}
void arm_yaw_track_target(float a){yaw=a;}
static void set_yuantai_rate(float a,float rate){
    assert(rate==RAW_TARGET_APPROACH_YAW_RATE_DEG_S || rate==RAW_SCAN_YAW_RATE_DEG_S || (batch_tray_requests && rate==RAW_OBSERVE_TRANSFER_YAW_RATE_DEG_S));
    yaw=a;
}
static uint8_t tray_clearance_pending;
static unsigned carry_samples,carry_freeze,travel_commands,parallel_plan_checks;
void arm_yaw_path_sample(float a){assert(!carry_lift_pending);yaw=a;carry_samples++;}
void arm_yaw_loaded_target(float target){
    if(batch_tray_requests>1 && target==placement_tray.yaw_command_deg) {
        assert(yaw==TRAY_INDEX_ARM_CLEAR_YAW_DEG);
        assert(command_push==placement_tray.push_mm+RAW_TRAY_BYPASS_EXTRA_MM && command_lift==0);
        yaw=target+5.f;
        loaded_blend_pending=1;
    } else yaw=target;
}
static int yuantai_motion_done(void){return !loaded_blend_pending;}
void arm_adopt_feedback_position(float p,float l){command_push=p;command_lift=l;}
static float arm_push_command_position(void){return command_push;}
static float arm_lift_command_position(void){return command_lift;}
static void set_yuantai_Angle(float a,float t){(void)t;yaw=a;}
static void Emm_V5_Stop_Now(uint8_t a,bool s){(void)a;(void)s;stops++;}
static void Emm_V5_Read_Sys_Params(uint8_t a,int p){(void)p;if(mode!=2 && !(mode==16 && clock_ms<10180)) {encoder_seq[a]++;encoder_ms[a]=clock_ms;}}
static void Emm_V5_Pos_Control(uint8_t a,uint8_t d,uint16_t s,uint8_t ac,uint32_t p,bool absolute,bool sync){
    (void)ac;assert(absolute);pending[a]=(d?-1.f:1.f)*p;
    if(a==5) lift_target_commands++;
    if(a==6 && mode==31) assert(s==RAW_PICK_PUSH_ALIGN_RPM);
    if(a==6 && mode==21 && sync)
        assert(s==(sends==1 ? RAW_TARGET_APPROACH_PUSH_RPM : ARM_PUSH_SPEED_RPM));
    if(a==6 && !sync)
        assert(s==RAW_PICK_PUSH_TRACK_RPM || s==RAW_PICK_PUSH_TRAVEL_RPM || s==RAW_PICK_PUSH_SCAN_RPM || s==RAW_TARGET_APPROACH_PUSH_RPM);
    if(sync){staged_mask|=1U<<(a-1);return;}
    if(a==5) direct_lift_commands++;
    else if(a==6) direct_push_commands++;
    else assert(0);
    if(a==6 && (s==RAW_PICK_PUSH_SCAN_RPM || s==RAW_TARGET_APPROACH_PUSH_RPM || s==RAW_PICK_PUSH_ALIGN_RPM)) travel_commands++;
    if(!carry_freeze) encoder[a]=(int32_t)roundf(pending[a]*65536/3200);
}
static unsigned recovery_batches;
static void Emm_V5_Synchronous_motion(int a){(void)a;/* 与生产队列一致：广播只接受完整机械臂组。 */
    if(staged_mask!=0x30U){failed_batch++;staged_mask=0;return;}staged_mask=0;
    if(mode==26) recovery_batches++;
    if(mode==4){failed_batch++;return;}encoder[5]=(int32_t)roundf(pending[5]*65536/3200);encoder[6]=(int32_t)roundf(pending[6]*65536/3200);}
static uint8_t Serial_TakeDynamic(uint8_t *p){uint8_t r=ready;if(r)memcpy(p,mailbox,15);ready=0;return r;}
static void put(unsigned offset,unsigned value){mailbox[offset]=value&255;mailbox[offset+1]=value>>8;}
static void Serial_Printf(char *fmt,...){
    va_list args;unsigned session,seq;
    if(!strncmp(fmt,"~CARRY:FIXED:",13)){assert(carry_lift_pending);parallel_plan_checks++;}
    if(!strncmp(fmt,"~CARRY:STATIC_FALLBACK",22))fallback_warnings++;
    if(!strncmp(fmt,"~CARRY",6) || (batch_tray_requests && !strncmp(fmt,"~DYN",4))){va_start(args,fmt);vfprintf(stderr,fmt,args);va_end(args);return;}
    if(!strncmp(fmt,"#A",2)){accepted_ack++;return;}
    if(strncmp(fmt,"#D",2))return;
    va_start(args,fmt);session=va_arg(args,int);seq=va_arg(args,int);va_end(args);
    sends++;memset(mailbox,0,15);
    if(mode==7 && closed)return;
    /* 560ms断流不提前停轴；超过600ms仍保留失联保护。 */
    if(mode==45 || mode==46) {
        if(sends==15) assert(stops==0);
        if(mode==46 && sends==18) assert(stops>0);
        if(sends>1 && sends<(mode==45 ? 15U:18U)) return;
    }
    put(0,session+(mode==1));put(2,seq);
    mailbox[4]=mode==3?3:(sends<2?1:2);
    put(5,440);put(7,20);put(9,1800);put(11,20);put(13,close_duration);ready=1;
    if(mode==33) mailbox[4]=9;
    if(mode==45 || mode==46) {mailbox[4]=sends==1 ? 1:3;put(7,0);}
    if(mode==31) {
        mailbox[4]=sends<5?1:3;put(7,0);
        put(5,sends==1?440:(sends<4?441:443));
    }
    if(mode==32) {
        mailbox[4]=sends<=3?6:(closed?1:2);
        put(5,sends%2?440:441);put(7,closed?(sends%2?379:381):380);
    }
    if(batch_tray_requests){put(5,254);put(9,2835);if(sends==1){mailbox[4]=7;put(7,0);}else if(sends==2)mailbox[4]=1;}
    if(mode==22 || mode==23) {mailbox[4]=sends<=3 ? 7:3;put(5,1400);put(7,mode==23?30:0);put(9,1900);}
    if(mode==17)put(11,500); /* 图像年龄边界接受。 */
    if(mode==21)put(7,0); /* 高位搜索，随后在同一高度闭爪。 */
    if(mode==24 || mode==25) {
        put(5,mode==24 ? 672:2010);put(7,0);
        if(sends<=2) mailbox[4]=1;
    }
    if(mode==26) {
        /* 先完整下降38mm，再一次上抬；重复恢复包不能重复发电机目标。 */
        mailbox[4]=sends==1 ? 6 : (sends<=3 ? 5 : 3);
        put(7,sends==1 ? 380 : 0);
    }
    if(mode==27) {
        mailbox[4]=sends<=2 ? 7 : (sends<=4 ? 1 : 3);
        put(5,sends==4 ? 540 : 440);put(7,0);
    }
    if(mode>=28 && mode<=30) {
        put(7,380);
        if(sends<=20) {
            mailbox[4]=8;
            put(13,mode==29 ? ((15U<<8)|1U) : (mode==30 && sends==1 ? ((3U<<8)|4U):((15U<<8)|30U)));
        } else {mailbox[4]=2;put(13,100);}
        if(mode==29 && sends>22)mailbox[4]=3;
    }
    if(mode==18)put(11,501); /* 超出一毫秒仍拒绝。 */
    if(mode==19 || mode==20) {
        put(7,mode==20?460:380);
        if(sends<=3) mailbox[4]=6;
        if(sends>=3) put(5,450);
    }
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
    if(mode==35 || mode==38 || (mode>=40 && mode<=42 && batch_tray_requests==mode-39)) {
        mailbox[4]=(sends==1 || mode==38) ? 10:0;put(13,1);
    }
    if(mode==36) {
        mailbox[4]=sends==1 ? 10:(sends==2 ? 1:(sends==3 ? 2:1));
        put(13,sends==1 ? 1:60);
    }
    if(mode==41 && batch_tray_requests==2 && sends>1) {
        put(5,1188);put(9,2844);put(7,380);put(13,60);
        mailbox[4]=sends==2 ? 6:(closed ? 1:2);
    }
    if(mode==43 && sends<=2) {mailbox[4]=sends==1 ? 10:1;put(13,301);}
    if(mode==44) {mailbox[4]=10;put(13,300);}
    if(mode==39 && sends<=2)mailbox[4]=sends==1 ? 11:1; /* 未启用预算时不能提前跳过。 */
}
void grip_close_start(unsigned ms){closed++;used_duration=ms;close_started=clock_ms;}
int grip_close_done(void){return mode!=8 && (uint32_t)(clock_ms-close_started)>=used_duration;}
void grip_close_cancel(void){cancelled++;}
void grip_open_start(void){}
static void hmi_show_vision_state(const char *s){if(batch_tray_requests || !strncmp(s,"CARRY",5))fprintf(stderr,"%s\n",s);}
static void move_all(float p,int a,int b,int l,int c,int d,float y,int e){
    (void)b;(void)c;(void)d;(void)e;
    if(batch_tray_requests && mode<40) assert(a==(y==RAW_PICK_OBSERVE_YAW_DEG && p==RAW_PICK_OBSERVE_PUSH_MM ? RAW_OBSERVE_TRANSFER_PUSH_RPM : RAW_PICK_PUSH_TRAVEL_RPM));
    if(loaded_blend_pending) {
        assert(yaw==placement_tray.yaw_command_deg+5.f && y==placement_tray.yaw_command_deg);
        assert(p==placement_tray.push_mm && command_push==p+RAW_TRAY_BYPASS_EXTRA_MM && l==0);
        loaded_blend_pending=0;
        batch_outer_turns++;
    }
    if(batch_tray_requests && l==TRAY_DROPOFF_LIFT_MM)
        assert(p==placement_tray.push_mm && fabsf(command_push-p)<=1.0f && y==placement_tray.yaw_command_deg && fabsf(yaw-y)<.01f); /* Match production encoder arrival tolerance. */
    command_push=p;command_lift=l;yaw=y;
}
static void move_all1(float p,int a,int b,int l,int c,int d,float y,int e){
    move_all(p,a,b,l,c,d,y,e);carry_lift_pending=1;
}
static void arm_wait_lift(void){carry_lift_pending=0;}
static int arm_lift_release_ready(void) { return 1; }
void set_zhuashou_kai(void){
    if(batch_tray_requests && yaw==RAW_PICK_OBSERVE_YAW_DEG){closed=0;sends=0;}
}
static void set_wukuaipingtai_weizhi(int p){(void)p;}
static void set_wukuaipingtai_after_arm_yaw(int slot,float clear_yaw){
    assert(slot==(int)batch_tray_requests+1 && clear_yaw==TRAY_INDEX_ARM_CLEAR_YAW_DEG);
    batch_tray_requests++;
}
static void arm_retract_pose_to_yaw(float p,int l,float y,float ty,int a,int b){
    (void)b;
    assert(a==RAW_PICK_PUSH_TRAVEL_RPM || (mode>=40 && a==ARM_PUSH_SPEED_RPM));
    assert((closed || mode>=40) && l==0 && command_lift==0 && command_push==p && yaw==y);
    batch_retracts++;
    command_push=ARM_RETRACT_PUSH_MM;yaw=ty;
}
static void wait_tray_index(void){}
static void hmi_show_stats(MatchStats *s,int a){(void)s;(void)a;}
#include "../app/dynamic_pick_runtime.h"
static void reset(unsigned m){
    raw_pick_slot_active=raw_pick_slot_budget_set=0;
    mode=m;clock_ms=10000;closed=stops=sends=0;ready=0;command_push=40;command_lift=0;yaw=180;
    memset(encoder,0,sizeof encoder);memset(encoder_seq,0,sizeof encoder_seq);
    memset(encoder_ms,0,sizeof encoder_ms);accepted_ack=used_duration=0;
    cancelled=follow_updates=0;failed_batch=0;
    snapshot_interrupt_injected=0;staged_mask=0;
    direct_lift_commands=direct_push_commands=0;
    lift_target_commands=0;
}
int main(void){
    float probe_p,probe_l,probe_y;
    reset(45);assert(!dynamic_pick_one(1,&probe_p,&probe_l,&probe_y));assert(sends==15);
    reset(46);assert(!dynamic_pick_one(1,&probe_p,&probe_l,&probe_y));assert(sends==18);
    reset(35);assert(dynamic_pick_one(1,&probe_p,&probe_l,&probe_y));
    assert(raw_pick_skipped && !closed && clock_ms<11500);
    reset(36);assert(dynamic_pick_one(4,&probe_p,&probe_l,&probe_y));
    assert(raw_pick_skipped && closed==1 && cancelled==1 && clock_ms<11500);
    reset(38);assert(dynamic_pick_one(2,&probe_p,&probe_l,&probe_y));
    assert(raw_pick_skipped && clock_ms<11500); /* 重复配置不续期。 */
    reset(0);raw_pick_slot_active=raw_pick_slot_budget_set=1;
    raw_pick_slot_start=clock_ms-1500;raw_pick_slot_budget=1000;
    assert(dynamic_pick_one(3,&probe_p,&probe_l,&probe_y));
    assert(raw_pick_skipped && !closed && clock_ms<10500); /* 同槽新会话沿用截止时间。 */
    reset(43);assert(dynamic_pick_one(1,&probe_p,&probe_l,&probe_y));assert(!raw_pick_skipped);
    reset(44);assert(dynamic_pick_one(1,&probe_p,&probe_l,&probe_y));
    assert(raw_pick_skipped && clock_ms>=310000 && clock_ms<310500);
    reset(39);assert(dynamic_pick_one(1,&probe_p,&probe_l,&probe_y));
    assert(!raw_pick_skipped && closed==1);

    reset(33);assert(dynamic_pick_one(5,&probe_p,&probe_l,&probe_y));assert(raw_pick_skipped && closed==0);
    reset(33);assert(!dynamic_pick_one(1,&probe_p,&probe_l,&probe_y));assert(!raw_pick_skipped && closed==0);
    reset(31);assert(!dynamic_pick_one(1,&probe_p,&probe_l,&probe_y));
    assert(direct_push_commands==2 && lift_target_commands==0);
    reset(32);assert(dynamic_pick_one(1,&probe_p,&probe_l,&probe_y));
    assert(closed==1 && lift_target_commands==1 && direct_push_commands==1);
    float cp,cl,cy;
    reset(28);assert(dynamic_pick_one(1,&cp,&cl,&cy));assert(closed==1 && direct_lift_commands==1);
    reset(29);assert(!dynamic_pick_one(1,&cp,&cl,&cy));assert(closed==0 && direct_lift_commands==0);
    reset(30);assert(!dynamic_pick_one(1,&cp,&cl,&cy));assert(closed==0 && direct_lift_commands==1);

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
    reset(15);assert(dynamic_pick_one(1,&p,&l,&y));assert(closed==1);
    reset(16);assert(dynamic_pick_one(1,&p,&l,&y));assert(closed==1);
    reset(17);assert(dynamic_pick_one(1,&p,&l,&y));assert(closed==1);
    reset(18);assert(!dynamic_pick_one(1,&p,&l,&y));assert(closed==0);
    reset(22);travel_commands=0;assert(!dynamic_pick_one(1,&p,&l,&y));assert(travel_commands==1);
    reset(23);travel_commands=0;assert(!dynamic_pick_one(1,&p,&l,&y));assert(travel_commands==0);
    reset(24);assert(dynamic_pick_one(1,&p,&l,&y));assert(fabsf(p-67.2f)<.05f && closed==1);
    reset(25);assert(!dynamic_pick_one(1,&p,&l,&y));assert(closed==0);
    reset(26);recovery_batches=0;
    assert(!dynamic_pick_one(1,&p,&l,&y));
    assert(sends==4 && recovery_batches==1 && closed==0);
    assert(fabsf(pending[5])<.05f);
    reset(27);travel_commands=0;
    assert(!dynamic_pick_one(1,&p,&l,&y));
    assert(sends==5 && travel_commands==2 && direct_lift_commands==0 && closed==0);
    reset(21);assert(dynamic_pick_one(1,&p,&l,&y));
    reset(19);assert(dynamic_pick_one(1,&p,&l,&y));
    assert(fabsf(l-38)<.05f && direct_lift_commands==1 && direct_push_commands==2);
    reset(20);assert(!dynamic_pick_one(1,&p,&l,&y));
    assert(direct_lift_commands==0 && closed==0);
    reset(0);
    ARM_FORWARD_YAW_DEG=283.5f;
    TaskPlan plan={{{1,2,3},{1,2,3}}};MatchStats stats={0};
    assert(dynamic_collect_batch(0,&plan,&stats));
    assert(batch_tray_requests==3 && batch_retracts==0 && batch_outer_turns==0 && carry_samples>10 && stats.grasp_ok==3);
    assert(parallel_plan_checks==3 && feedback_during_lift>0);
    assert(tray_clearance_pending && command_push==placement_tray.push_mm && command_lift==TRAY_DROPOFF_LIFT_MM);
    reset(0);yaw=283.5f;fallback_warnings=0;carry_samples=0;
    assert(raw_carry_to_tray(25.4f,283.5f,clock_ms-10000U,2));
    assert(carry_samples>0 && fallback_warnings==0); /* 静盘模式不因过去时间扩大障碍。 */
    for(unsigned skip_mode=40;skip_mode<=42;skip_mode++) {
        reset(skip_mode);batch_tray_requests=batch_retracts=0;stats.grasp_ok=0;
        assert(dynamic_collect_batch(0,&plan,&stats));
        assert(batch_tray_requests==3 && stats.grasp_ok==2 && tray_clearance_pending==1);
    }
    batch_tray_requests=0;
    reset(0);carry_freeze=1;
    assert(!raw_carry_to_tray(25.4f,283.5f,clock_ms,2));assert(closed==0);carry_freeze=0;
    reset(2);assert(!raw_carry_to_tray(25.4f,283.5f,clock_ms,2));
    puts("dynamic runtime: capture, stale session, missing encoder, abort passed");return 0;
}
