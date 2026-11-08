#ifndef CHASSIS_POSITION_STREAM_H
#define CHASSIS_POSITION_STREAM_H
#include <stdint.h>
#include <math.h>
#include <string.h>
#include "../motor/can.h"
#include "../motor/can_position_trace.h"
#include "../hmi_uart/optical_flow.h"
#include "chassis_position_settle.h"
#include "wheel_preview.h"
#include "wheel_feedback_history.h"

/* 连续更新四轮绝对目标并预览未来路径；原点只读取不重置，航向PID合入位置目标，不再竞争速度指令。 */
#ifndef MOTION_RAW_STREAM
#define MOTION_RAW_STREAM(phase) ((void)0)
#endif
static const uint8_t stream_address[4]={2,1,3,4};
static const int stream_sign[4]={1,-1,1,-1};
static double stream_origin[4],stream_travel[4];
static double stream_preview_rotation; /* 只预览规划航向，不外推 PID 纠偏，防止放大反馈。 */
static WheelPreview stream_wheel_preview;
static uint8_t stream_wheel_preview_valid;
static double stream_actual_position[4];
static double stream_nominal_position[4];
static unsigned stream_preview_guard_mask,stream_preview_feedback_mask;
static int32_t stream_last[4];
/* 只承接通过严格停稳验收的小残差。下一段从实际位置起步，逐渐恢复
 * 上一段规划终点；不把实际停车位置永久当作新的路线零点。单位为脉冲。 */
static uint8_t stream_carry_valid;
static double stream_carry_endpoint[4],stream_carry_stopped[4];
static double stream_start_residual[4];
static double stream_carry_elapsed_ms;
static double stream_carry_progress(double elapsed,double total)
{
    double duration=fmin(total,(double)NAV_ROUTE_RAMP_MS);
    double u=duration>0 ? fmin(1.0,fmax(0.0,elapsed/duration)):1.0;
    return u*u*(3.0-2.0*u);
}
static uint16_t stream_speed[4];
static uint8_t stream_active;
/* 收尾时航向/光流只更新目标，由前台统一发送一组四轮位置命令。 */
static uint8_t stream_finishing;
static uint8_t stream_braking; /* 本段单向进入制动，禁止航向回调重开位置控制。 */
static int stream_motion_direction[4];
/* 超调判定只取本周期计划位移的方向，包含规划转向前馈，排除PID和残差。
 * 零位移保留上次方向；未来预览不能提前改变当前行驶方向。 */
static void stream_record_planned_direction(const double planned[4])
{
    unsigned i;
    if(stream_finishing || stream_braking) return;
    for(i=0;i<4;i++) {
        int direction=wheel_preview_direction(stream_sign[i]*planned[i]);
        if(direction) stream_motion_direction[i]=direction;
    }
}
static unsigned stream_stop_verified;
static double stream_unsettled_error[4]; /* 超时残差只记录，不静默当作零误差。 */
static uint32_t stream_finish_heading_elapsed_ms; /* 前台两次纠偏回调之间的真实时间。 */
static int (*stream_hold_heading)(void);
static volatile unsigned stream_feedback_start_timeouts,stream_finish_timeouts;
static uint32_t stream_sequence[4],stream_sample_tick[4];
static double stream_follow_error[4];
static WheelFeedbackHistory stream_history;
static unsigned stream_follow_valid_mask;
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

#if NAV_WHEEL_TRACE_ENABLED
#define WHEEL_TRACE_CAPACITY 256U
typedef struct {
    uint32_t ms,received[4],sequence[4];
    int32_t cpos[4],requested[4];
    float nominal[4],horizon[4],yaw;
    CanPositionTrace sent[4];
    uint16_t rpm[4];
    uint8_t phase,guard,fresh;
} WheelMotionTrace;
static WheelMotionTrace wheel_trace[WHEEL_TRACE_CAPACITY];
static unsigned wheel_trace_count;
static uint32_t wheel_trace_begin_ms;
/* 仅复制定长快照，不打印、不查总线。容量用尽保留最新记录并报告覆盖数量。 */
static void wheel_motion_trace_capture(unsigned phase)
{
    unsigned i;uint32_t seq,stamp;
    WheelMotionTrace *r=&wheel_trace[wheel_trace_count++%WHEEL_TRACE_CAPACITY];
    r->ms=pwm_sample_millis();r->phase=(uint8_t)phase;
    r->guard=(uint8_t)stream_preview_guard_mask;r->fresh=(uint8_t)stream_preview_feedback_mask;
    imu_yaw_sample(&r->yaw,&seq,&stamp);
    for(i=0;i<4;i++) {
        r->sequence[i]=chassis_position_timed_snapshot(stream_address[i],&r->cpos[i],&r->received[i]);
        r->nominal[i]=(float)stream_nominal_position[i];r->requested[i]=stream_last[i];
        r->horizon[i]=stream_wheel_preview.horizon_ms[i];r->rpm[i]=stream_speed[i];
        chassis_position_tx_snapshot(stream_address[i],&r->sent[i]);
    }
}
#endif

/* 按接收时间查找名义轨迹，消除前台读取延迟和后续查询覆盖参考位置的影响。
 * 这是接收时刻对齐的诊断估计，不是精确的设备采样误差；无协议请求ID，
 * 无法排除驱动器/总线中的迟包。默认不启用独立追赶和共同进度闭环。 */
static void stream_update_feedback(void)
{
    unsigned i;
    stream_follow_valid_mask=0;
    for(i=0;i<4;i++) {
        int32_t position;
        uint32_t received;
        uint32_t sequence=chassis_position_timed_snapshot(stream_address[i],&position,&received);
        if(sequence!=stream_sequence[i]) {
            stream_actual_position[i]=(double)position*NAV_POSITION_PULSES_PER_REV/65536.0;
            stream_sequence[i]=sequence;
            stream_sample_tick[i]=received;
        }
        {
            double reference;
            stream_follow_error[i]=NAN;
            if(sequence && wheel_history_at(&stream_history,received,i,&reference)) {
                stream_follow_error[i]=reference-stream_actual_position[i];
                stream_follow_valid_mask|=1U<<i;
            }
        }
    }
}

static int chassis_stream_begin(void)
{
    uint32_t before[4],sequence[4],received[4];
    int32_t position[4];
    unsigned i,wait;
    stream_active=0;stream_finishing=0;stream_preview_rotation=0;
    stream_braking=0;stream_stop_verified=0;
    memset(stream_motion_direction,0,sizeof(stream_motion_direction));
    memset(stream_start_residual,0,sizeof(stream_start_residual));
    stream_carry_elapsed_ms=0;
    stream_wheel_preview_valid=0;stream_preview_guard_mask=stream_preview_feedback_mask=0;
    memset(&stream_history,0,sizeof(stream_history));stream_follow_valid_mask=0;
#if NAV_WHEEL_TRACE_ENABLED
    wheel_trace_count=0;wheel_trace_begin_ms=pwm_sample_millis();
#endif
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
        for(i=0;i<4;i++) {
            /* 原点、序号和时间必须来自同一条反馈，禁止读取原点后再换一条序号。 */
            sequence[i]=chassis_position_timed_snapshot(stream_address[i],&position[i],&received[i]);
            if(sequence[i]!=before[i] &&
               (uint32_t)(pwm_sample_millis()-received[i])<=NAV_POSITION_FINISH_FEEDBACK_MAX_AGE_MS) ++fresh;
        }
        if(fresh==4) {
            /* 等待期间被推车、编码器复位或出现大偏差时，四轮共同废弃旧锚点。
             * 此检查只能限制误补，不能检测轮子不转的地面滑移。 */
            for(i=0;i<4;i++) {
                double actual=(double)position[i]*NAV_POSITION_PULSES_PER_REV/65536.0;
                if(fabs(actual-stream_carry_stopped[i])>NAV_POSITION_TOLERANCE_PULSES ||
                   fabs(stream_carry_endpoint[i]-actual)>NAV_POSITION_TOLERANCE_PULSES)
                    stream_carry_valid=0;
            }
            for(i=0;i<4;i++) {
                stream_origin[i]=(double)position[i]*NAV_POSITION_PULSES_PER_REV/65536.0;
                if(stream_carry_valid)
                    stream_start_residual[i]=stream_carry_endpoint[i]-stream_origin[i];
                /* 尚未输出第一个轨迹点时，收尾也只能保持本段原点。 */
                stream_last[i]=(int32_t)round(stream_origin[i]);
                stream_travel[i]=0;
                stream_actual_position[i]=stream_nominal_position[i]=stream_origin[i];
                stream_speed[i]=10;
                stream_sequence[i]=sequence[i];
                stream_follow_error[i]=NAN;
                stream_sample_tick[i]=received[i];
            }
            wheel_history_push(&stream_history,pwm_sample_millis(),stream_nominal_position);
            stream_carry_valid=0; /* 一次消费；失败的本段不得继续传递旧锚点。 */
            stream_active=1;
            stream_flow_begin();
            stream_poll_wheel=0;
            return 1;
        }
        delay_ms(1);
    }
    ++stream_feedback_start_timeouts;
    stream_carry_valid=0;
    return 0;
}

static double stream_control_dt_ms; /* 共同进度启用时的真实积分周期。 */
static void chassis_stream_output(float lateral_rpm,float forward_rpm,float yaw_rpm,
                                 uint32_t elapsed,uint32_t total,
                                 float preview_forward_mm,float preview_lateral_mm,float path_heading)
{
    double dt=elapsed<total ? fmin((double)NAV_HEADING_CONTROL_PERIOD_MS,(double)(total-elapsed)):0;
    if(stream_control_dt_ms>0 && !stream_finishing) dt=stream_control_dt_ms;
    /* 行驶按规划周期积分；停车回调受CAN等待影响，不能再假定20ms。
     * 严重调度间断不补发积压纠偏量，由后续新鲜反馈重新接管。 */
    if(stream_finishing) dt=stream_finish_heading_elapsed_ms<=250U ?
                              stream_finish_heading_elapsed_ms:0;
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
    if(stream_braking) return;
    /* 反馈年龄使用系统时钟，不能使用路线时间 elapsed：停车纠偏会把
       路线时间重新传为0，导致减法下溢并误报另外三个轮子反馈过期。 */
    uint32_t feedback_now=pwm_sample_millis();
    /* 此时nominal是上一周期末/本周期起点；不能记录本周期未来终点到当前时刻。 */
    wheel_history_push(&stream_history,feedback_now,stream_nominal_position);
    stream_update_feedback();
    if(!stream_wheel_preview_valid && !stream_finishing && dt>0) {
        /* 没有规划预览的直线调用仅使用平移分量，不能猜测yaw中的前馈占比。 */
        double planned[4]={forward+lateral,forward-lateral,
                           forward-lateral,forward+lateral};
        stream_record_planned_direction(planned);
    }
    if(!stream_finishing && dt>0) {
        /* 四轮使用同一进度；补量计入本周期位移、限速及换向保护，
         * 不加到预览末端造成起步阶跃，也不在停车阶段重新追赶。 */
        double weight=stream_carry_progress(stream_carry_elapsed_ms+dt,total)-
                      stream_carry_progress(stream_carry_elapsed_ms,total);
        for(i=0;i<4;i++) step[i]+=stream_sign[i]*stream_start_residual[i]*weight;
        stream_carry_elapsed_ms+=dt;
    }
    stream_preview_guard_mask=stream_preview_feedback_mask=0;
    if(stream_wheel_preview_valid && !stream_finishing) {
        wheel_preview_guard_heading(&stream_wheel_preview,step,(float)dt);
        for(i=0;i<4;i++) preview[i]=stream_wheel_preview.offset[i];
    }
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
        stream_nominal_position[i]=stream_origin[i]+stream_sign[i]*stream_travel[i];
        target=stream_origin[i]+stream_sign[i]*(stream_travel[i]+preview[i]);
        value=(int32_t)round(target);
        stream_last[i]=value;
        if(stream_finishing) {
            stream_flow_last_wheel[i]=flow_wheel[i];
            continue; /* 收尾限速不再取航向修正量或轨迹末周期的速度。 */
        }
        /* 转速根据脉冲需求计算，不使用时间标定倍率。 */
        speed=(uint16_t)fmin(1000.0,fmax(1.0,ceil(fabs(step[i]+flow_wheel[i]-stream_flow_last_wheel[i])*60000.0/(dt>0?dt:NAV_HEADING_CONTROL_PERIOD_MS)/NAV_POSITION_PULSES_PER_REV)));
        if(fabs(step[i]+flow_wheel[i]-stream_flow_last_wheel[i])>.001) stream_speed[i]=speed;
        else speed=stream_speed[i];
        stream_flow_last_wheel[i]=flow_wheel[i];
        if(stream_wheel_preview_valid && !stream_finishing &&
           ((stream_wheel_preview.clipped&(1U<<i)) ||
            (stream_sign[i]*step[i]*(target-stream_actual_position[i])< -0.0001))) {
            int fresh=(uint32_t)(feedback_now-stream_sample_tick[i])<=NAV_POSITION_FINISH_FEEDBACK_MAX_AGE_MS;
            /* 最后一个预览窗口必须服从当前规划制动限速。
             * 换向/航向冲突时，旧逻辑用残差追赶可把末段4RPM抬到60RPM，
             * 随后收尾又降到1RPM，破坏缓停止并激励回摆。
             * 此处仅限制追赶上限：共同预览截止、实际反馈方向和终点均不改。
             * 非末段仍保留原换向追赶，未全局禁用预览。 */
            double catchup_cap=(elapsed>=total ||
                total-elapsed<=(uint32_t)NAV_POSITION_LOOKAHEAD_MS) ?
                    (double)speed:NAV_POSITION_CATCHUP_MAX_RPM;
            stream_preview_guard_mask|=1U<<i;
            if(fresh) stream_preview_feedback_mask|=1U<<i;
            else ++stream_feedback_stale;
            speed=(uint16_t)wheel_preview_limit(target,stream_actual_position[i],
                stream_nominal_position[i]-stream_sign[i]*step[i],
                stream_wheel_preview.horizon_ms[i],speed,fresh,
                NAV_POSITION_PULSES_PER_REV,catchup_cap);
        } else if((uint32_t)(feedback_now-stream_sample_tick[i])<=NAV_POSITION_FEEDBACK_STALE_MS) {
            double direction=stream_sign[i]*step[i];
            double lag=direction>=0 ? stream_follow_error[i]:-stream_follow_error[i];
            double extra=fmax(0.0,lag-NAV_POSITION_TOLERANCE_PULSES)*60000.0 /
                         (NAV_POSITION_PULSES_PER_REV*NAV_POSITION_CATCHUP_MS);
            /* 保持原路线进度，只给落后轮速度余量，不增加绝对距离。
             * 末段预览窗口内平滑撤掉追赶量，不能在制动末尾重新加速。
             * FD字段是限速，不是驱动器的速度前馈；实际跟随仍看编码器。 */
            double tail=(total>elapsed && NAV_POSITION_LOOKAHEAD_MS>0) ?
                fmin(1.0,(double)(total-elapsed)/NAV_POSITION_LOOKAHEAD_MS):0;
            tail=tail*tail*(3.0-2.0*tail);
            if(NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED &&
               (stream_follow_valid_mask&(1U<<i)) && fabs(direction)>.001)
                speed=(uint16_t)fmin(1000.0,speed+fmin(extra,
                    fmin(NAV_POSITION_CATCHUP_MAX_RPM,speed*0.3))*tail);
        } else ++stream_feedback_stale;
#if FLOW_TEST_MODE
        stop_trace_rpm[i]=speed;
#endif
        stream_speed[i]=speed;
        Emm_V5_Pos_Control(stream_address[i],value<0,speed,0,
                          value<0 ? (uint32_t)(-(int64_t)value):(uint32_t)value,true,true);
        /* Deferred CAN batch: no waits in the control interrupt. */
    }
    stream_wheel_preview_valid=0; /* 不让收尾或其它调用复用上周期预览。 */
    if(stream_finishing) return;
    Emm_V5_Synchronous_motion(0);
#if NAV_WHEEL_TRACE_ENABLED
    wheel_motion_trace_capture(0);
#endif
    MOTION_RAW_STREAM(0);
#if FLOW_TEST_MODE
    stop_trace_target=path_heading;stop_trace_correction=yaw_rpm;
    if(total>NAV_HEADING_CONTROL_PERIOD_MS &&
       (NAV_CURVE_DEBUG_MODE || elapsed<250U || elapsed+1000U>=total)) stop_trace_capture(0);
#endif
    /* 每周期查询一个车轮，四周期覆盖四轮；保持合并版总线负载。 */
    i=stream_poll_wheel;
    Emm_V5_Read_Sys_Params(stream_address[i],S_CPOS);
    stream_poll_wheel=(stream_poll_wheel+1)%4;
}

/* 收尾反馈与轨迹积分分开保存，计划时间归零不影响反馈的新鲜度判断。 */
typedef struct {
    uint32_t observed[4], last_seen[4], received[4];
    double previous_actual[4];
    int32_t checked_target[4];
    unsigned seen, quiet_mask, stable_since;
    int stable;
    ChassisPositionSettle control;
    unsigned velocity_valid_mask,control_target_valid;
    int32_t control_target[4];
    /* 本段至少发一次收尾命令；只有新的完整同步批次确认后才允许去重。 */
    uint32_t sent_before_batch[4];
    unsigned sent_once;
    unsigned zero_speed_sent;
    uint32_t brake_before_batch,brake_retry_ms;
    unsigned brake_confirmed,stop_window;
    uint32_t stop_since;
    int32_t brake_target[4]; /* 记录制动时的规划终点，用于识别后续真实目标变化。 */
    uint16_t requested_rpm[4]; /* 同一终点重试时保持同一限速。 */
} StreamFinishState;

static void stream_finish_read_feedback(StreamFinishState *state,unsigned wait)
{
    unsigned i,fresh_mask=0,ready_mask=0;
    int32_t position;
    for(i=0;i<4;i++) {
        uint32_t received;
        uint32_t sequence=chassis_position_timed_snapshot(stream_address[i],&position,&received);
        double actual=(double)position*NAV_POSITION_PULSES_PER_REV/65536.0;
        if(sequence!=state->observed[i]) {
            /* 使用同一原子快照的CAN接收时间；它不是驱动器采样时间。 */
            uint32_t dt=received-state->received[i];
            stream_finish_speed[i]=NAN;
            state->velocity_valid_mask&=~(1U<<i);
            state->quiet_mask&=~(1U<<i);
            if((state->seen&(1U<<i)) && dt>0 && dt<=NAV_POSITION_FINISH_FEEDBACK_MAX_AGE_MS) {
                stream_finish_speed[i]=(actual-state->previous_actual[i])*1000.0/dt;
                state->velocity_valid_mask|=1U<<i;
                if(fabs(stream_finish_speed[i])<=NAV_POSITION_SETTLE_PULSES_PER_S)
                    state->quiet_mask|=1U<<i;
            }
            state->previous_actual[i]=actual;
            state->observed[i]=sequence;
            state->last_seen[i]=wait;
            state->received[i]=received;
            state->seen|=1U<<i;
        }
        stream_finish_error[i]=stream_last[i]-actual;
        if((state->seen&(1U<<i)) && (uint32_t)(pwm_sample_millis()-state->received[i])<=NAV_POSITION_FINISH_FEEDBACK_MAX_AGE_MS) {
            fresh_mask|=1U<<i;
            if(fabs(stream_finish_error[i])<=NAV_POSITION_TOLERANCE_PULSES)
                ready_mask|=1U<<i;
        }
        if(state->checked_target[i]!=stream_last[i]) state->stable=0;
        state->checked_target[i]=stream_last[i];
    }
    stream_finish_feedback_mask=fresh_mask;
    state->velocity_valid_mask&=fresh_mask;
    stream_finish_ready_mask=ready_mask;
    stream_finish_quiet_mask=state->quiet_mask&fresh_mask;
}

static void stream_finish_send_targets(StreamFinishState *state,uint32_t elapsed_ms)
{
    unsigned i;
    uint16_t rpm[4];
    CanPositionTrace sent[4];
    unsigned unchanged=state->sent_once,repeat=state->sent_once;
    for(i=0;i<4;i++) chassis_position_tx_snapshot(stream_address[i],&sent[i]);
    /* 收尾只发布终点变化：已完成同一四轮同步批次则不再干预。
     * 判定放在限速计算之前，避免CPOS波动或捕获状态改变触发重发。
     * 这里的完成仅指CAN发送，不代替编码器/速度/新鲜度的停稳验收。 */
    for(i=0;i<4;i++) {
        if(!state->control_target_valid || state->control_target[i]!=stream_last[i]) repeat=0;
        if(!sent[i].batch || sent[i].batch==state->sent_before_batch[i] ||
           sent[i].batch!=sent[0].batch || sent[i].target!=stream_last[i] ||
           sent[i].rpm!=state->requested_rpm[i]) unchanged=0;
    }
    if(repeat && unchanged) return;
    if(repeat) {
        /* 部分发送失败/未确认：整组重试原目标与原限速，不追加补偿。 */
        for(i=0;i<4;i++) rpm[i]=state->requested_rpm[i];
    } else {
        state->control.captured=0;
        /* 每个新终点只定一次限速：按原150ms响应时间折算残差，受原30RPM上限
         * 约束。不继承上一试验“末周期较高限速取最大值”，也不把速度反馈
         * 当加速依据。它只是驱动器位置命令上限，不保证实际150ms收敛。
         * 这里不运行连续限速斜坡，因为相同终点不再重复发布命令。 */
        (void)elapsed_ms;
        for(i=0;i<4;i++) {
            double desired;
            /* 同步批次必须携带四轮。只有本轮终点改变才重新定限速，
             * 其余轮沿用已发布的命令，不因别的轮子纠偏而二次追赶。 */
            if(state->control_target_valid && state->control_target[i]==stream_last[i]) {
                rpm[i]=state->requested_rpm[i];
                continue;
            }
            state->control_target[i]=stream_last[i];
            desired=fabs(stream_finish_error[i])*60000.0/
                (NAV_POSITION_PULSES_PER_REV*NAV_POSITION_FINISH_RESPONSE_MS);
            rpm[i]=(uint16_t)fmax(1.0,ceil(fmin(NAV_POSITION_FINISH_MAX_RPM,desired)));
        }
    }
    state->control_target_valid=1;
    for(i=0;i<4;i++) state->requested_rpm[i]=rpm[i];
    for(i=0;i<4;i++) state->sent_before_batch[i]=sent[i].batch;
    state->sent_once=1;
    for(i=0;i<4;i++) {
        int32_t target=stream_last[i];
        stream_speed[i]=rpm[i];
#if FLOW_TEST_MODE
        stop_trace_rpm[i]=rpm[i];
#endif
        Emm_V5_Pos_Control(stream_address[i],target<0,rpm[i],0,
            target<0 ? (uint32_t)(-(int64_t)target):(uint32_t)target,true,true);
    }
    Emm_V5_Synchronous_motion(0);
}

/* 四轮统一进入不可逆的本段制动阶段。误差仍相对规划终点计算，
 * 航向偏差、目标变化及制动后的漂移都不能重新开启原地位置追赶。 */
static void stream_finish_drive(StreamFinishState *state, unsigned dt, int heading_ready, int flow_ready)
{
    unsigned i;
    (void)heading_ready;(void)flow_ready;
    /* 有轮已经越过沿行驶方向的终点时，全车一起制动，禁止单轮回拉。
     * 方向未知时不猜测；反馈缺失也不继续发布位置追赶。 */
    for(i=0;i<4;i++)
        if(stream_motion_direction[i]*stream_finish_error[i]<-NAV_POSITION_TOLERANCE_PULSES) break;
    if(!state->zero_speed_sent && (stream_braking || i<4 ||
       (stream_finish_ready_mask==15U && flow_ready) || stream_finish_feedback_mask!=15U)) {
        state->brake_before_batch=chassis_zero_speed_tx_snapshot();
        state->brake_retry_ms=pwm_sample_millis();
        car_move(0,0,0);
        for(i=0;i<4;i++) state->brake_target[i]=stream_last[i];
        state->zero_speed_sent=1;
        stream_braking=1;
        state->stable=0;
    }
    if(state->zero_speed_sent) {
        uint32_t batch=chassis_zero_speed_tx_snapshot();
        state->brake_confirmed=batch && batch!=state->brake_before_batch;
        if(!state->brake_confirmed &&
           (uint32_t)(pwm_sample_millis()-state->brake_retry_ms)>=NAV_POSITION_FINISH_FEEDBACK_MAX_AGE_MS) {
            car_move(0,0,0); /* 有界节流重试同一零速命令，不发送反向位置命令。 */
            state->brake_retry_ms=pwm_sample_millis();
        }
        return;
    }
    stream_finish_send_targets(state,dt);
}

/* 停稳事实与到位事实分开。即便残差较大，也可以确认已经停止并返回失败诊断，
 * 由调用者按“异常继续”策略推进；不能把允许继续伪装成精准到位。 */
static int stream_finish_stopped(StreamFinishState *state,unsigned wait)
{
    unsigned i;
    if(!state->brake_confirmed || stream_finish_feedback_mask!=15U || stream_finish_quiet_mask!=15U) {
        state->stop_window=0;return 0;
    }
    if(!state->stop_window) {state->stop_window=1;state->stop_since=wait;}
    if(wait-state->stop_since<NAV_POSITION_SETTLE_MS) return 0;
    for(i=0;i<4;i++)
        if((uint32_t)(pwm_sample_millis()-state->received[i])>
            wait-state->stop_since-NAV_POSITION_SETTLE_MS) return 0;
    return 1;
}

static int stream_finish_is_stable(StreamFinishState *state,unsigned wait)
{
    unsigned i;
    if(stream_finish_ready_mask!=0x0f || stream_finish_quiet_mask!=0x0f ||
       !stream_finish_heading_ready || !stream_finish_flow_ready) {
        state->stable=0;stream_finish_stable_ms=0;
        return 0;
    }
    if(!state->stable) {state->stable=1;state->stable_since=wait;}
    stream_finish_stable_ms=wait-state->stable_since;
    if(stream_finish_stable_ms<NAV_POSITION_SETTLE_MS) return 0;
    /* 每个轮子都必须有覆盖完整停稳窗口的新回复；重复读取旧值不能完成验收。 */
    for(i=0;i<4;i++)
        /* 最后一条接收必须覆盖稳定窗口，而非仅前台读取跨过窗口。
         * 先比较年龄再相减，避免回绕或旧样本导致无符号下溢。 */
        if((uint32_t)(pwm_sample_millis()-state->received[i])>
               stream_finish_stable_ms-NAV_POSITION_SETTLE_MS) return 0;
    return 1;
}

/* 指定动作结束即零速，不追赶、不等待停稳；返回2区别于验收成功1。 */
static unsigned stream_finish_zero_only;
static int chassis_stream_finish(void)
{
    StreamFinishState state;
    unsigned i,wait=0;
    int32_t position;
    uint32_t finish_start=pwm_sample_millis(),command_stamp=finish_start;
    int heading_ready=1;
    unsigned deadline=NAV_POSITION_FINISH_TIMEOUT_MS*(1+NAV_POSITION_FINISH_RETRIES);
    uint32_t heading_stamp=finish_start;
    if(!stream_active) return 1;
    stream_stop_verified=0;
    memset(&state,0,sizeof(state));
    if(stream_finish_zero_only) {
        stream_finish_zero_only=0;
        stream_braking=1;
        stream_hold_heading=0;
        stream_carry_valid=0;
        car_move(0,0,0);
        stream_active=stream_finishing=0;
        stream_finish_feedback_mask=stream_finish_ready_mask=stream_finish_quiet_mask=0;
        stream_finish_wait_ms=stream_finish_stable_ms=0;
        stream_finish_heading_ready=stream_finish_flow_ready=0;
        return 2; /* 用户指定立即返回，不代表位置/速度/航向通过验收。 */
    }
    stream_finishing=1;stream_preview_rotation=0;
    stream_finish_heading_elapsed_ms=0;
    stream_finish_feedback_mask=stream_finish_ready_mask=0;
    stream_finish_heading_ready=1;
    stream_finish_grace=0;
    stream_finish_quiet_mask=stream_finish_wait_ms=stream_finish_stable_ms=0;
    stream_finish_flow_ready=0;
    for(i=0;i<4;i++) stream_finish_speed[i]=0;
    for(i=0;i<4;i++) {
        state.observed[i]=chassis_position_timed_snapshot(stream_address[i],&position,&state.received[i]);
        if(state.observed[i] && (uint32_t)(finish_start-state.received[i])<=NAV_POSITION_FINISH_FEEDBACK_MAX_AGE_MS) {
            state.previous_actual[i]=(double)position*NAV_POSITION_PULSES_PER_REV/65536.0;
            state.seen|=1U<<i;
        }
        state.checked_target[i]=stream_last[i];
    }
    for(wait=0;wait<deadline;) {
        uint32_t poll_start=pwm_sample_millis(),spent;
        if(stream_hold_heading && (uint32_t)(poll_start-heading_stamp)>=NAV_HEADING_CONTROL_PERIOD_MS) {
            stream_finish_heading_elapsed_ms=poll_start-heading_stamp;
            heading_stamp=poll_start;
            heading_ready=stream_hold_heading();
        }
        if(!stream_active) {stream_finishing=0;return 0;}
        for(i=0;i<4;i++) {
            Emm_V5_Read_Sys_Params(stream_address[i],S_CPOS);
            delay_ms(1);
        }
        /* 收尾反馈查询独立保持25ms，不随运动规划周期提频。
         * 查询和发送都计入真实耗时，避免总线忙时收尾期限被拉长。 */
        spent=pwm_sample_millis()-poll_start;
        if(spent<25U) delay_ms(25U-spent);
        wait=pwm_sample_millis()-finish_start;
        stream_finish_read_feedback(&state,wait);
        stream_finish_flow_ready=stream_flow_ready();
        {
            uint32_t now=pwm_sample_millis();
            stream_finish_drive(&state,now-command_stamp,heading_ready,stream_finish_flow_ready);
            command_stamp=now;
        }
        stream_stop_verified=stream_finish_stopped(&state,wait);
#if FLOW_TEST_MODE
        stop_trace_capture(1);
#endif
#if NAV_WHEEL_TRACE_ENABLED
        wheel_motion_trace_capture(1);
#endif
        stream_finish_heading_ready=heading_ready;
        stream_finish_wait_ms=wait;
        MOTION_RAW_STREAM(1);
        if(stream_finish_is_stable(&state,wait) && stream_stop_verified) {
            for(i=0;i<4;i++) {
                stream_carry_endpoint[i]=stream_last[i];
                stream_carry_stopped[i]=stream_last[i]-stream_finish_error[i];
            }
            stream_carry_valid=1;
            stream_active=stream_finishing=0;
            return 1; /* 四轮在零转速下通过停稳验收。 */
        }
        if(stream_stop_verified && (stream_finish_ready_mask!=15U || !heading_ready || !stream_finish_flow_ready))
            break; /* 已停稳但未到位，不在原地追赶；交给上层记录并继续。 */
        /* 超时只追加一次有限制动窗口，不放宽到位验收。
           追加期限从原期限计算，不能因循环耗时或反复抖动无限延期。 */
        if(wait>=deadline && !stream_finish_grace) {
            stream_finish_grace=1;
            stream_braking=1; /* 超时也必须先进入统一制动，再给有限停稳窗口。 */
            stream_finish_drive(&state,0,heading_ready,stream_finish_flow_ready);
            deadline+=NAV_POSITION_SETTLE_GRACE_MS;
        }
    }
    ++stream_finish_timeouts;
    for(i=0;i<4;i++) stream_unsettled_error[i]=stream_finish_error[i];
    stream_carry_valid=0;
    stream_active=stream_finishing=0;
    return 0;
}

#endif
