/* 真实位置流 + 限速执行器。人工注入误差，不把模型当作实车精度预测。 */
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#define __CAN_H
#include "../app/robot_config.h"
#ifdef POSITION_FINISH_TEST_FLOW
#undef NAV_OPTICAL_FLOW_MODE
#define NAV_OPTICAL_FLOW_MODE 2
#endif
#include "../drivers/board/route_curve_profile.h"
#include "../drivers/hmi_uart/optical_flow.h"
#define S_CPOS 10

static double plant[4];
static int32_t target[4],actual[4];
static uint16_t speed[4];
static uint32_t sequence[4],received[4],clock_ms;
static unsigned commands,syncs,query_cost,send_cost,reply_limit,stuck_mask;
static unsigned queries,move_target_at,heading_calls,creep;
static float flow_bias_y;

static void delay_ms(unsigned ms)
{
    for(unsigned i=0;i<4;i++) {
        double step=speed[i]*NAV_POSITION_PULSES_PER_REV*ms/60000.0;
        if(!(stuck_mask&(1U<<i)))
            plant[i]+=fmax(-step,fmin(step,target[i]-plant[i]));
    }
    clock_ms+=ms;
}
static uint32_t chassis_position_snapshot(uint8_t addr,int32_t *position)
{ *position=actual[addr-1];return sequence[addr-1]; }
static void Emm_V5_Read_Sys_Params(uint8_t addr,int param)
{
    assert(param==S_CPOS && addr>=1 && addr<=4);
    delay_ms(query_cost);
    if(queries++>=reply_limit) return;
    actual[addr-1]=creep ? ((clock_ms/25)%2 ? 100:-100):
        (int32_t)round(plant[addr-1]*65536.0/NAV_POSITION_PULSES_PER_REV);
    received[addr-1]=clock_ms; ++sequence[addr-1];
}
static void Emm_V5_Pos_Control(uint8_t addr,uint8_t dir,uint16_t rpm,uint8_t accel,
                              uint32_t pulses,bool absolute,bool sync)
{
    assert(absolute && sync && accel==0 && rpm>=1);
    target[addr-1]=dir ? -(int32_t)pulses:(int32_t)pulses;
    speed[addr-1]=rpm;
    ++commands;
}
static void Emm_V5_Synchronous_motion(unsigned addr)
{
    assert(addr==0 && commands==4*(syncs+1));
    ++syncs;delay_ms(send_cost);
}
static uint32_t pwm_sample_millis(void) {return clock_ms;}
static void imu_yaw_sample(float *angle,uint32_t *seq,uint32_t *stamp)
{ *angle=0;*seq=clock_ms+1;*stamp=clock_ms; }
void optical_flow_snapshot(FlowSample *s)
{
    memset(s,0,sizeof(*s));
#ifdef POSITION_FINISH_TEST_FLOW
    s->sequence=clock_ms+1;s->valid=1;s->stamp_ms=s->valid_stamp_ms=clock_ms;
    s->world_y_mm=(plant[1]-plant[0]+plant[2]-plant[3])/(4*CAR_Y_PULSES_PER_MM)+flow_bias_y;
    /* 这里单独测试位置外环与收尾的连接，速度停稳另有执行器速度回归。 */
    s->vx_mm_s=s->vy_mm_s=0;
#endif
}
#include "../drivers/motor/can_position_trace.h"
uint32_t chassis_position_timed_snapshot(uint8_t addr,int32_t *position,uint32_t *stamp)
{ *stamp=received[addr-1];return chassis_position_snapshot(addr,position); }
void chassis_position_tx_snapshot(uint8_t addr,CanPositionTrace *out)
{ memset(out,0,sizeof(*out));out->target=target[addr-1];out->rpm=speed[addr-1];out->batch=syncs;out->sent_ms=pwm_sample_millis(); }
static unsigned brakes;
static uint32_t zero_batch;
uint32_t chassis_zero_speed_tx_snapshot(void){return zero_batch;}
static void car_move(int x,int y,int w){assert(!x && !y && !w);++zero_batch;++brakes; memset(speed,0,sizeof(speed));}
#include "../drivers/board/chassis_position_stream.h"

static int hold_heading(void)
{
    ++heading_calls;
#ifdef POSITION_FINISH_TEST_FLOW
    chassis_stream_output(0,0,0,0,NAV_HEADING_CONTROL_PERIOD_MS,0,0,0);
#endif
    if(move_target_at && clock_ms>=move_target_at) {
        /* 真实收尾回调：航向目标更新，但只能由收尾阶段发一批四轮命令。 */
        unsigned before=commands;
        chassis_stream_output(0,0,3,0,NAV_HEADING_CONTROL_PERIOD_MS,0,0,0);
        assert(commands==before);
        move_target_at=0;
    }
    return 1;
}
static void reset(void)
{
    memset(plant,0,sizeof(plant));memset(actual,0,sizeof(actual));
    memset(target,0,sizeof(target));memset(speed,0,sizeof(speed));
    memset(sequence,0,sizeof(sequence));
    clock_ms=commands=syncs=queries=query_cost=send_cost=stuck_mask=0;
    heading_calls=move_target_at=creep=0;reply_limit=UINT32_MAX;flow_bias_y=0;
    stream_hold_heading=hold_heading;
    assert(chassis_stream_begin());
}
static void exercise_profile(float distance,int direction,int lateral,float injected_mm)
{
    reset();
    unsigned base=(unsigned)(distance*NAV_FORWARD_DISTANCE_SCALE*80.0/NAV_ROUTE_SPEED);
    unsigned up=base/2<NAV_ROUTE_RAMP_MS ? base/2:NAV_ROUTE_RAMP_MS;
    unsigned down=base/2<NAV_ROUTE_BRAKE_MS ? base/2:NAV_ROUTE_BRAKE_MS;
    unsigned total=base+(up+down)/2;
    for(unsigned t=0;t<=total;t+=NAV_HEADING_CONTROL_PERIOD_MS) {
        float end=fminf(t+NAV_HEADING_CONTROL_PERIOD_MS,total),dt=end-t;
        float before=route_stop_progress_ms(t,total,up,down);
        float after=route_stop_progress_ms(end,total,up,down);
        float preview=route_stop_progress_ms(fminf(t+NAV_POSITION_LOOKAHEAD_MS,total),total,up,down)-after;
        float command=dt>0 ? direction*NAV_ROUTE_SPEED*(after-before)/dt:0;
        float future=direction*NAV_ROUTE_SPEED*preview/200;
        chassis_stream_output(lateral?command:0,lateral?0:command,0,t,total,
                               lateral?0:future,lateral?future:0,0);
        delay_ms(NAV_HEADING_CONTROL_PERIOD_MS);
    }
    int32_t saved_target[4];memcpy(saved_target,target,sizeof(target));
    for(unsigned i=0;i<4;i++) {
        unsigned wheel=stream_address[i]-1;
        if(injected_mm!=0)
            plant[wheel]=target[wheel]-stream_motion_direction[i]*injected_mm*CAR_Y_PULSES_PER_MM;
    }
    unsigned tail=speed[1],start=clock_ms,previous_brakes=brakes;
    int finished=chassis_stream_finish();
    assert(finished==(injected_mm>=0)); /* 超调不再反追，返回未到位诊断。 */
    assert(stream_stop_verified);
    assert(brakes==previous_brakes+1);
    assert(!stream_active && !stream_finishing);
    assert(memcmp(saved_target,target,sizeof(target))==0); /* 终点不能被补偿挪走。 */
    double maximum=0;
    for(unsigned i=0;i<4;i++) {
        maximum=fmax(maximum,fabs(target[i]-plant[i])/CAR_Y_PULSES_PER_MM);
        if(finished) assert(fabs(stream_finish_error[i])<=NAV_POSITION_TOLERANCE_PULSES);
        assert(fabs(stream_finish_speed[i])<=NAV_POSITION_SETTLE_PULSES_PER_S);
    }
    printf("%.0f,%d,%d,%.1f,%u,%u,%.4f\n",distance,direction,lateral,injected_mm,
           tail,clock_ms-start,maximum);
}
static void receive_time_regression(void)
{
    reset();StreamFinishState state={0};
    for(unsigned i=0;i<4;i++) {actual[i]=0;sequence[i]=10;received[i]=100;}
    clock_ms=100;stream_finish_read_feedback(&state,100);
    for(unsigned i=0;i<4;i++) {actual[i]=100;sequence[i]=11;received[i]=101;}
    clock_ms=200;stream_finish_read_feedback(&state,200);
    assert(stream_finish_quiet_mask==0);
    for(unsigned i=0;i<4;i++) sequence[i]++;
    stream_finish_read_feedback(&state,201);assert(stream_finish_quiet_mask==0);
    stream_finish_read_feedback(&state,202);assert(stream_finish_quiet_mask==0);
    /* 迟到的旧接收快照不得因刚被前台读到就重新变新鲜。 */
    clock_ms=1000;stream_finish_read_feedback(&state,1000);
    assert(stream_finish_feedback_mask==0 && stream_finish_quiet_mask==0);
    /* 大幅位置跳变不能被判成低速或到位；不假定跳变来自滑移还是坏包。 */
    for(unsigned i=0;i<4;i++) {actual[i]=1000000;sequence[i]++;received[i]=1001;}
    clock_ms=1001;stream_finish_read_feedback(&state,1001);
    assert(stream_finish_quiet_mask==0 && stream_finish_ready_mask==0);
    /* 中断后的首个速度跨度超出有效窗口，需要后续新反馈重新证明低速。 */
    for(unsigned i=0;i<4;i++) {actual[i]=0;sequence[i]++;received[i]=2001;}
    clock_ms=2001;stream_finish_read_feedback(&state,2001);
    assert(stream_finish_quiet_mask==0);

}
/* 突跳不是自动改零点的理由：异常后必须重新累计完整稳定窗口。 */
static void jump_and_recovery_regression(void)
{
    reset();StreamFinishState state={0};
    stream_finish_heading_ready=stream_finish_flow_ready=1;
    for(unsigned tick=100;tick<=200;tick+=25) {
        clock_ms=tick;
        for(unsigned i=0;i<4;i++) {actual[i]=0;received[i]=tick;sequence[i]++;}
        stream_finish_read_feedback(&state,tick);
        assert(!stream_finish_is_stable(&state,tick));
    }
    clock_ms=225;
    actual[0]=1000000;received[0]=225;sequence[0]++;
    stream_finish_read_feedback(&state,225);
    assert(!stream_finish_is_stable(&state,225) && !state.stable);
    clock_ms=250;
    for(unsigned i=0;i<4;i++) {actual[i]=0;received[i]=250;sequence[i]++;}
    stream_finish_read_feedback(&state,250);
    assert(!stream_finish_is_stable(&state,250));
    /* 返回原位仍是一次高速跳变，下一次真正低速样本才允许开启新窗口。 */
    for(unsigned tick=275;tick<=275+NAV_POSITION_SETTLE_MS;tick+=25) {
        clock_ms=tick;
        for(unsigned i=0;i<4;i++) {received[i]=tick;sequence[i]++;}
        stream_finish_read_feedback(&state,tick);
        int ready=stream_finish_is_stable(&state,tick);
        assert(ready==(tick-275>=NAV_POSITION_SETTLE_MS));
    }
    /* 单轮缓存冻结，即使其他三轮不断更新也不能维持停稳验收。 */
    clock_ms+=NAV_POSITION_FINISH_FEEDBACK_MAX_AGE_MS+1;
    for(unsigned i=1;i<4;i++) {received[i]=clock_ms;sequence[i]++;}
    stream_finish_read_feedback(&state,clock_ms);
    assert(!stream_finish_is_stable(&state,clock_ms));
}

static void coordination_and_faults(void)
{
    /* 不等幅、相反方向、单轮已到位：都向各自原终点收敛。 */
    const double errors[]={400,-200,100,0};
    reset();
    for(unsigned i=0;i<4;i++) plant[i]=-errors[i];
    assert(chassis_stream_finish());
    for(unsigned i=0;i<4;i++) assert(fabs(plant[i])<=NAV_POSITION_TOLERANCE_PULSES);
    assert(plant[3]==0);

    /* 两轮以上剩余误差的速度应按比例分配，允许整数RPM取整。 */
    ChassisPositionSettle state={0};uint16_t rpm[4];
    for(unsigned i=0;i<10;i++) chassis_settle_speeds(&state,errors,25,rpm);
    assert(rpm[0]<=NAV_POSITION_FINISH_MAX_RPM);
    assert(abs(2*rpm[1]-rpm[0])<=1 && abs(4*rpm[2]-rpm[0])<=3 && rpm[3]==1);

    /* 零速切换后漂出窗口：保持停止，不补位置，不把越界当作成功。 */
    {
        StreamFinishState stop={0};
        reset();
        stream_finish_ready_mask=15;
        unsigned before=brakes,fd=commands;
        stream_finish_drive(&stop,25,1,1);
        assert(brakes==before+1 && commands==fd);
        stream_finish_ready_mask=14;
        stream_finish_error[0]=-12;
        stream_finish_drive(&stop,25,1,1);
        assert(brakes==before+1 && commands==fd && !stream_finish_is_stable(&stop,200));
        stream_last[0]+=40;
        stream_finish_drive(&stop,25,0,1);
        assert(commands==fd && stop.zero_speed_sent); /* 制动后目标变化也不重开位置控制。 */
    }

    /* 反馈先正常后冻结：即使目标误差为零也不能用重复旧样本完成稳定验收。 */
    reset();reply_limit=queries+8;
    assert(!chassis_stream_finish());
    assert(!stream_finish_feedback_mask);

    /* 一轮卡住，其余轮到位不能掩盖故障。 */
    reset();plant[0]=-400;stuck_mask=1;
    assert(!chassis_stream_finish());
    assert(stream_finish_feedback_mask==15 && stream_finish_ready_mask!=15);

    /* 在新的位置容差内反复移动，仍不能被判为停稳。 */
    reset();creep=1;
    assert(!chassis_stream_finish());
    assert(stream_finish_grace && stream_finish_ready_mask==15 && !stream_finish_quiet_mask);

    /* 收尾目标改变后必须重新经历完整稳定窗口。 */
    reset();move_target_at=clock_ms+175;
    assert(chassis_stream_finish());
    assert(clock_ms>=NAV_POSITION_SETTLE_MS && heading_calls>1);

    /* 真实发送/读取耗时、系统毫秒计数回绕不会造成假超时或无限等待。 */
    reset();clock_ms=UINT32_MAX-30U;plant[0]=-100;send_cost=9;query_cost=3;
    assert(chassis_stream_finish());
    reset();reply_limit=queries;query_cost=12;send_cost=9;
    unsigned start=clock_ms;
    assert(!chassis_stream_finish());
    assert(clock_ms-start<1900); /* 有界制动宽限也计入总耗时。 */
}
int main(void)
{
    setbuf(stdout,NULL);
#ifdef POSITION_FINISH_TEST_FLOW
    reset();
    assert(stream_flow_enabled);
    flow_bias_y=-10; /* 编码器在原点，光流测出地面位置仍欠10mm。 */
    assert(chassis_stream_finish());
    FlowSample sample;optical_flow_snapshot(&sample);
    assert(fabs(sample.world_y_mm)<=FLOW_POSITION_TOLERANCE_MM);
    assert(stream_flow_fix_y>=10-FLOW_POSITION_TOLERANCE_MM && stream_flow_fix_y<=12);
    assert(stream_finish_flow_ready && !stream_flow_degraded);
    puts("PASS: flow correction still updates final targets and participates in settle acceptance");
#else
    puts("distance_mm,direction,lateral,injected_error_mm,previous_tail_rpm,finish_ms,max_error_mm");
    const float distances[]={1600,1602,1610};
    const float errors[]={0,2,10,40,-10,-40};
    for(unsigned d=0;d<3;d++)
        for(int direction=-1;direction<=1;direction+=2)
            for(int lateral=0;lateral<=1;lateral++)
                for(unsigned e=0;e<6;e++) exercise_profile(distances[d],direction,lateral,errors[e]);
    receive_time_regression();
    jump_and_recovery_regression();
    coordination_and_faults();
    puts("PASS: 72 profiles, coordinated residuals, stale/stuck/moving feedback, target change and clock wrap");
#endif
}
