#ifndef CHASSIS_POSITION_STREAM_H
#define CHASSIS_POSITION_STREAM_H
#include <stdint.h>
#include <math.h>
#include "../motor/can.h"
#include "../hmi_uart/optical_flow.h"

/* 连续更新四轮绝对目标并预览未来路径；原点只读取不重置，航向PID合入位置目标，不再竞争速度指令。 */
static const uint8_t stream_address[4]={2,1,3,4};
static const int stream_sign[4]={1,-1,1,-1};
static double stream_origin[4],stream_travel[4];
static double stream_preview_rotation; /* 只预览规划航向，不外推 PID 纠偏，防止放大反馈。 */
static int32_t stream_last[4];
static uint16_t stream_speed[4];
static uint8_t stream_active;
static int (*stream_hold_heading)(void);
static volatile unsigned stream_feedback_start_timeouts,stream_finish_timeouts;
static uint32_t stream_sequence[4],stream_sample_tick[4];
static double stream_requested_position[4],stream_follow_error[4];
static unsigned stream_poll_wheel;
static volatile unsigned stream_feedback_stale;
static unsigned stream_finish_feedback_mask,stream_finish_ready_mask;
static int stream_finish_heading_ready;
static double stream_finish_error[4];
/* 停稳诊断：速度由相邻有效编码器回复估算，单位为脉冲/秒。 */
static double stream_finish_speed[4];
static unsigned stream_finish_quiet_mask,stream_finish_wait_ms,stream_finish_stable_ms;
static int stream_finish_grace,stream_finish_flow_ready;
#if FLOW_TEST_MODE
#define STOP_TRACE_CAPACITY (NAV_CURVE_DEBUG_MODE ? 384:128)
/* Bounded capture, no print or bus queries in control interrupt. */
typedef struct {
    uint32_t ms,sequence[4]; int32_t target[4],actual[4];
    uint16_t rpm[4]; float yaw,target_yaw,correction;
    uint8_t phase;
} StopTrace;
static StopTrace stop_trace[STOP_TRACE_CAPACITY];
static unsigned stop_trace_count,stop_trace_dropped;
static uint32_t stop_trace_begin;
static uint16_t stop_trace_rpm[4];
static float stop_trace_target,stop_trace_correction;
static void stop_trace_capture(uint8_t phase)
{
    unsigned i; uint32_t seq,stamp; StopTrace *r;
    if(stop_trace_count>=STOP_TRACE_CAPACITY) {++stop_trace_dropped;return;}
    r=&stop_trace[stop_trace_count++];r->ms=pwm_sample_millis()-stop_trace_begin;
    r->phase=phase;r->target_yaw=stop_trace_target;r->correction=stop_trace_correction;
    imu_yaw_sample(&r->yaw,&seq,&stamp);
    for(i=0;i<4;i++) {
        r->target[i]=stream_last[i];r->rpm[i]=stop_trace_rpm[i];
        r->sequence[i]=chassis_position_snapshot(stream_address[i],&r->actual[i]);
    }
}
#endif

/* 光流只修正本段位置目标，不反写下一段路线长度。 */
static FlowSample stream_flow_origin;
static FlowCorrection stream_flow_velocity;
static float stream_flow_plan_x,stream_flow_plan_y;
static float stream_flow_fix_x,stream_flow_fix_y,stream_flow_error_mm;
static uint32_t stream_flow_tick,stream_flow_stable_tick,stream_flow_used_sequence;
static uint8_t stream_flow_enabled,stream_flow_degraded;
static double stream_flow_last_wheel[4];
static void stream_flow_begin(void)
{
    optical_flow_snapshot(&stream_flow_origin);
    stream_flow_tick=pwm_sample_millis(); stream_flow_stable_tick=0;
    stream_flow_used_sequence=stream_flow_origin.sequence;
    stream_flow_plan_x=stream_flow_plan_y=0;
    stream_flow_fix_x=stream_flow_fix_y=stream_flow_error_mm=0;
    stream_flow_velocity.vx=stream_flow_velocity.vy=0;
    memset(stream_flow_last_wheel,0,sizeof(stream_flow_last_wheel));
    stream_flow_enabled=NAV_OPTICAL_FLOW_MODE==2 &&
        flow_sample_fresh(&stream_flow_origin,stream_flow_tick,FLOW_MAX_AGE_MS);
    stream_flow_degraded=NAV_OPTICAL_FLOW_MODE==2 && !stream_flow_enabled;
}
static void stream_flow_update(float forward_mm,float lateral_mm,float path_heading,
                                float *fix_forward,float *fix_lateral)
{
    FlowSample s; int feedback; uint32_t now=pwm_sample_millis();
    float angle=path_heading*FLOW_YAW_SIGN*.01745329252f,co=cosf(angle),si=sinf(angle);
    float dt=(now-stream_flow_tick)*.001f,ex,ey,dx,dy;
    stream_flow_tick=now;
    stream_flow_plan_x+=lateral_mm*co-forward_mm*si;
    stream_flow_plan_y+=lateral_mm*si+forward_mm*co;
    if(stream_flow_enabled) {
        optical_flow_snapshot(&s);
        feedback=flow_feedback_state(&s,now,FLOW_MAX_AGE_MS,stream_flow_used_sequence);
        if(feedback<0 || dt>.1f) {
            /* 缺失反馈时本段冻结修正，仍执行位置模式，并记录退化。 */
            stream_flow_enabled=0; stream_flow_degraded=1;
            stream_flow_velocity.vx=stream_flow_velocity.vy=0;
        } else if(feedback==0) {
            /* Brief invalid/duplicate sample: keep accumulated fix, add no motion. */
            stream_flow_velocity.vx=stream_flow_velocity.vy=0;
            stream_flow_stable_tick=0;
        } else if(dt>0) {
            stream_flow_used_sequence=s.sequence;
            ex=stream_flow_plan_x-(s.world_x_mm-stream_flow_origin.world_x_mm);
            ey=stream_flow_plan_y-(s.world_y_mm-stream_flow_origin.world_y_mm);
            stream_flow_error_mm=sqrtf(ex*ex+ey*ey);
            flow_correction_step(&stream_flow_velocity,ex,ey,dt,FLOW_POSITION_KP,
                FLOW_CORRECTION_SPEED_MM_S,FLOW_CORRECTION_ACCEL_MM_S2,
                FLOW_POSITION_DEADBAND_MM,&dx,&dy);
            stream_flow_fix_x+=dx; stream_flow_fix_y+=dy;
            if(stream_flow_error_mm<=FLOW_POSITION_TOLERANCE_MM &&
               sqrtf(s.vx_mm_s*s.vx_mm_s+s.vy_mm_s*s.vy_mm_s)<=FLOW_SETTLE_SPEED_MM_S) {
                if(!stream_flow_stable_tick) stream_flow_stable_tick=now;
            } else stream_flow_stable_tick=0;
        }
    }
    *fix_lateral=stream_flow_fix_x*co+stream_flow_fix_y*si;
    *fix_forward=-stream_flow_fix_x*si+stream_flow_fix_y*co;
}
static int stream_flow_ready(void)
{
    FlowSample s;
    if(!stream_flow_enabled) return 1;
    optical_flow_snapshot(&s);
    return s.valid && flow_sample_fresh(&s,pwm_sample_millis(),FLOW_MAX_AGE_MS) &&
           stream_flow_stable_tick && pwm_sample_millis()-stream_flow_stable_tick>=100U;
}

/* 反馈与请求时刻的计划位置比较，不与未来预览位置比较，避免把正常预览误当永久落后。 */
static void stream_update_feedback(uint32_t now)
{
    unsigned i;
    for(i=0;i<4;i++) {
        int32_t position;
        uint32_t sequence=chassis_position_snapshot(stream_address[i],&position);
        if(sequence!=stream_sequence[i]) {
            stream_follow_error[i]=stream_requested_position[i]-
                (double)position*NAV_POSITION_PULSES_PER_REV/65536.0;
            stream_sequence[i]=sequence;
            stream_sample_tick[i]=now;
        }
    }
}

static int chassis_stream_begin(void)
{
    uint32_t before[4];
    int32_t position[4];
    unsigned i,wait;
    stream_active=0;stream_preview_rotation=0;
#if FLOW_TEST_MODE
    stop_trace_count=stop_trace_dropped=0;stop_trace_begin=pwm_sample_millis();
#endif
    for(i=0;i<4;i++) {
        before[i]=chassis_position_snapshot(stream_address[i],&position[i]);
        Emm_V5_Read_Sys_Params(stream_address[i],S_CPOS);
        delay_ms(1);
    }
    for(wait=0;wait<NAV_POSITION_START_TIMEOUT_MS;wait++) {
        unsigned fresh=0;
        for(i=0;i<4;i++)
            if(chassis_position_snapshot(stream_address[i],&position[i])!=before[i]) ++fresh;
        if(fresh==4) {
            for(i=0;i<4;i++) {
                stream_origin[i]=(double)position[i]*NAV_POSITION_PULSES_PER_REV/65536.0;
                stream_travel[i]=0;
                stream_speed[i]=10;
                stream_sequence[i]=chassis_position_snapshot(stream_address[i],&position[i]);
                stream_requested_position[i]=stream_origin[i];
                stream_follow_error[i]=0;
                stream_sample_tick[i]=pwm_sample_millis();
            }
            stream_active=1;
            stream_flow_begin();
            stream_poll_wheel=0;
            return 1;
        }
        delay_ms(1);
    }
    ++stream_feedback_start_timeouts;
    return 0;
}

static void chassis_stream_output(float lateral_rpm,float forward_rpm,float yaw_rpm,
                                 uint32_t elapsed,uint32_t total,
                                 float preview_forward_mm,float preview_lateral_mm,float path_heading)
{
    double dt=elapsed<total ? fmin((double)NAV_HEADING_CONTROL_PERIOD_MS,(double)(total-elapsed)):0;
    /* 路线已应用轴倍率，只按基准脉冲比例积分，避免重复乘系数。 */
    double forward=forward_rpm*dt/200.0*CAR_Y_PULSES_PER_MM;
    double lateral=lateral_rpm*dt/200.0*CAR_X_PULSES_PER_MM;
    double rotation=yaw_rpm*NAV_POSITION_PULSES_PER_REV*dt/60000.0;
    double step[4]={forward+lateral-rotation,forward-lateral+rotation,
                    forward-lateral-rotation,forward+lateral+rotation};
    double pf=preview_forward_mm*NAV_POSITION_FORWARD_PULSES_PER_MM;
    double pl=preview_lateral_mm*NAV_POSITION_LATERAL_PULSES_PER_MM;
    double pr=stream_preview_rotation;
    double preview[4]={pf+pl-pr,pf-pl+pr,pf-pl-pr,pf+pl+pr};
    float ff=0,fl=0;
    double flow_wheel[4]={0,0,0,0};
    unsigned i;
    /* 反馈年龄使用系统时钟，不能使用路线时间 elapsed：停车纠偏会把
       路线时间重新传为0，导致减法下溢并误报另外三个轮子反馈过期。 */
    uint32_t feedback_now=pwm_sample_millis();
    stream_update_feedback(feedback_now);
    if(NAV_OPTICAL_FLOW_MODE==2) {
        stream_flow_update((float)(forward/CAR_Y_PULSES_PER_MM),
                           (float)(lateral/CAR_X_PULSES_PER_MM),path_heading,&ff,&fl);
        pf=ff*CAR_Y_PULSES_PER_MM; pl=fl*CAR_X_PULSES_PER_MM;
        flow_wheel[0]=pf+pl; flow_wheel[1]=pf-pl;
        flow_wheel[2]=pf-pl; flow_wheel[3]=pf+pl;
        for(i=0;i<4;i++) preview[i]+=flow_wheel[i];
    }
    /* 预览取实际未来路径位移，不用当前速度外推制动或弯道，也不预测未测得的航向修正。 */
    for(i=0;i<4;i++) {
        double target;
        int32_t value;
        uint16_t speed;
        stream_travel[i]+=step[i];
        target=stream_origin[i]+stream_sign[i]*(stream_travel[i]+preview[i]);
        value=(int32_t)round(target);
        /* 转速根据脉冲需求计算，不使用时间标定倍率。 */
        speed=(uint16_t)fmin(1000.0,fmax(1.0,ceil(fabs(step[i]+flow_wheel[i]-stream_flow_last_wheel[i])*60000.0/(dt>0?dt:NAV_HEADING_CONTROL_PERIOD_MS)/NAV_POSITION_PULSES_PER_REV)));
        if(fabs(step[i]+flow_wheel[i]-stream_flow_last_wheel[i])>.001) stream_speed[i]=speed;
        else speed=stream_speed[i];
        stream_flow_last_wheel[i]=flow_wheel[i];
        if((uint32_t)(feedback_now-stream_sample_tick[i])<=NAV_POSITION_FEEDBACK_STALE_MS) {
            double direction=stream_sign[i]*step[i];
            double lag=direction>=0 ? stream_follow_error[i]:-stream_follow_error[i];
            double extra=fmax(0.0,lag-NAV_POSITION_TOLERANCE_PULSES)*60000.0 /
                         (NAV_POSITION_PULSES_PER_REV*NAV_POSITION_CATCHUP_MS);
            /* 只调整速度，落后量不能叠加到绝对距离目标。 */
            if(NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED && fabs(direction)>.001)
                speed=(uint16_t)fmin(1000.0,speed+fmin(extra,
                    fmin(NAV_POSITION_CATCHUP_MAX_RPM,speed*0.3)));
        } else ++stream_feedback_stale;
        stream_last[i]=value;
#if FLOW_TEST_MODE
        stop_trace_rpm[i]=speed;
#endif
        Emm_V5_Pos_Control(stream_address[i],value<0,speed,0,
                          value<0 ? (uint32_t)(-(int64_t)value):(uint32_t)value,true,true);
        /* Deferred CAN batch: no waits in the control interrupt. */
    }
    Emm_V5_Synchronous_motion(0);
#if FLOW_TEST_MODE
    stop_trace_target=path_heading;stop_trace_correction=yaw_rpm;
    if(total>NAV_HEADING_CONTROL_PERIOD_MS &&
       (NAV_CURVE_DEBUG_MODE || elapsed<250U || elapsed+1000U>=total)) stop_trace_capture(0);
#endif
    /* 每周期查询一个车轮，四周期覆盖四轮；保持合并版总线负载。 */
    i=stream_poll_wheel;
    stream_requested_position[i]=stream_origin[i]+stream_sign[i]*(stream_travel[i]-step[i]);
    Emm_V5_Read_Sys_Params(stream_address[i],S_CPOS);
    stream_poll_wheel=(stream_poll_wheel+1)%4;
}

static int chassis_stream_finish(void)
{
    unsigned i,wait;
    uint32_t finish_start=pwm_sample_millis();
    uint32_t observed[4],last_seen[4]={0};
    int32_t position;
    unsigned seen=0,quiet_mask=0,stable_since=0;
    int stable=0;
    double previous_actual[4]={0};
    int heading_ready=1;
    unsigned deadline=NAV_POSITION_FINISH_TIMEOUT_MS*(1+NAV_POSITION_FINISH_RETRIES);
    uint32_t heading_stamp=finish_start-NAV_HEADING_CONTROL_PERIOD_MS;
    if(!stream_active) return 1;
    stream_finish_feedback_mask=stream_finish_ready_mask=0;
    stream_finish_heading_ready=1;
    stream_finish_grace=0;
    stream_finish_quiet_mask=stream_finish_wait_ms=stream_finish_stable_ms=0;
    stream_finish_flow_ready=0;
    for(i=0;i<4;i++) stream_finish_speed[i]=0;
    for(i=0;i<4;i++)
        observed[i]=chassis_position_snapshot(stream_address[i],&position);
    for(wait=0;wait<deadline;) {
        uint32_t poll_start=pwm_sample_millis(),spent;
        unsigned ready=0,fresh_mask=0,ready_mask=0;
        if(stream_hold_heading && (uint32_t)(poll_start-heading_stamp)>=NAV_HEADING_CONTROL_PERIOD_MS) {
            heading_stamp=poll_start;
            heading_ready=stream_hold_heading();
        }
        if(!stream_active) return 0;
        for(i=0;i<4;i++) {
            Emm_V5_Read_Sys_Params(stream_address[i],S_CPOS);
            delay_ms(1);
        }
        /* Query/heading CAN work is part of the polling interval, not free time. */
        spent=pwm_sample_millis()-poll_start;
        if(spent<25U) delay_ms(25U-spent);
        wait=pwm_sample_millis()-finish_start;
        for(i=0;i<4;i++) {
            uint32_t sequence=chassis_position_snapshot(stream_address[i],&position);
            double actual=(double)position*NAV_POSITION_PULSES_PER_REV/65536.0;
            /* 回复可能跨查询周期到达，每次请求前不能重置基准而丢弃迟到回复。 */
            if(sequence!=observed[i]) {
                unsigned dt=wait-last_seen[i];
                quiet_mask&=~(1U<<i);
                if((seen&(1U<<i)) && dt>0)
                    stream_finish_speed[i]=(actual-previous_actual[i])*1000.0/dt;
                if((seen&(1U<<i)) && dt>0 && dt<=NAV_POSITION_FEEDBACK_STALE_MS &&
                   fabs(actual-previous_actual[i])*1000.0<=NAV_POSITION_SETTLE_PULSES_PER_S*dt)
                    quiet_mask|=1U<<i;
                previous_actual[i]=actual;
                observed[i]=sequence;
                last_seen[i]=wait;
                seen|=1U<<i;
            }
            stream_finish_error[i]=stream_last[i]-actual;
            if((seen&(1U<<i)) && wait-last_seen[i]<=NAV_POSITION_FEEDBACK_STALE_MS) {
                fresh_mask|=1U<<i;
                if(fabs(stream_finish_error[i])<=NAV_POSITION_TOLERANCE_PULSES) {
                    ready_mask|=1U<<i;
                    ++ready;
                }
            }
        }
#if FLOW_TEST_MODE
        stop_trace_capture(1);
#endif
        stream_finish_feedback_mask=fresh_mask;
        stream_finish_ready_mask=ready_mask;
        stream_finish_heading_ready=heading_ready;
        stream_finish_quiet_mask=quiet_mask&fresh_mask;
        stream_finish_wait_ms=wait;
        stream_finish_flow_ready=stream_flow_ready();
        if(ready==4 && quiet_mask==0x0f && heading_ready && stream_finish_flow_ready) {
            if(!stable) { stable=1;stable_since=wait; }
            stream_finish_stable_ms=wait-stable_since;
            if(wait-stable_since>=NAV_POSITION_SETTLE_MS) {stream_active=0;return 1;}
        } else {stable=0;stream_finish_stable_ms=0;}
        /* 只给已到位车辆一次额外停稳机会，绝不放宽位置/航向/光流验收。
           追加期限从原期限计算，不能因循环耗时或反复抖动无限延期。 */
        if(wait>=deadline && !stream_finish_grace && ready==4 && heading_ready) {
            stream_finish_grace=1;
            deadline+=NAV_POSITION_SETTLE_GRACE_MS;
        }
    }
    ++stream_finish_timeouts;
    stream_active=0;
    return 0;
}

#endif
