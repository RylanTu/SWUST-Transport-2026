/* 运动执行层：路径采样、航向反馈和四轮目标输出在此汇合。
 * 路径规划回答“去哪”，本模块回答“当前控制周期给四轮什么目标”。
 * 平移与原地转向使用各自的反馈状态；复用状态会把上段误差带进下一段。
 * 控制周期内避免串口日志、忙等和整段阻塞发送；诊断信息交给前台输出。 */
#include <stdarg.h>
#include "stm32f4xx.h"                  // 设备寄存器头文件。
#include "yyb_move.h"
#include "OLED.h"
#include "delay.h"
#include <math.h>
#include "swith.h"
#include "wit_c_sdk.h"
#include "PWM.h"
#include <stdio.h>
#include <math.h>
#include "LED.h"
#include "imu.h"
#include "pid_angle_error.h"
#include "heading_pd.h"
#include "route_curve_profile.h"
#include "translation_profile.h"
#include "route_path_profile.h"
#include "route_measured_adjustment.h"
#include "route_feed_profile.h"
#include "route_facing_profile.h"
#include "turn_settle.h"
#include "turn_pd.h"
#include "motion_status.h"
#include "Serial.h"
#include "robot_config.h"
#include "motion_raw_log.h"
#if MOTION_RAW_LOG_ACTIVE
static void motion_raw_stream(unsigned phase);
#define MOTION_RAW_STREAM(phase) motion_raw_stream(phase)
#endif

#if NAV_TRANSLATION_CONTROL_MODE == 1
#include "chassis_position_stream.h"
#include "chassis_progress.h"
#endif

#define pi  3.1415926/180

/* 只改变指定动作的收尾，行驶中航向控制不变。 */
void PID_set_finish_zero_only(unsigned enabled)
{
    stream_finish_zero_only=enabled ? 1U:0U;
}

float feedbackValue = 0; //这里获取到被控对象的反馈值
float feedbackValue_pre = 0;
volatile float targetValue = 0; //这里获取到目标值
float fAcc[3], fGyro[3], fAngle[3];
volatile float vx,vy;
volatile int omiga,flag;
volatile uint32_t delay_time = 0;
volatile uint32_t real_time = 0;
volatile uint8_t dianji_move_flag = 0;
volatile uint8_t PID_control_flag = 0;
/* 所有普通定距平移共用缓启停，包括短段、低速到站与标定微调。 */
static volatile uint16_t route_ramp_ms = 0;
static volatile uint16_t route_brake_ms = 0;
static volatile uint32_t motion_tick_ms = 50;
/* 真实控制周期不变；plan_tick_ms只决定本周期共同路线进度。 */
static uint32_t plan_tick_ms=50;
static unsigned common_active;
#if NAV_TRANSLATION_CONTROL_MODE == 1
static ChassisProgress common_progress;
static float common_preview_end;
static double common_fraction;

static void navigation_common_step(void)
{
    unsigned i,valid;double error[4],direction[4],allow[4];
    uint32_t now=pwm_sample_millis();
    const ChassisProgressConfig config={NAV_COMMON_MIN_RATE,NAV_COMMON_DECEL_PER_S,
        NAV_COMMON_RECOVERY_PER_S,2*NAV_POSITION_FINISH_FEEDBACK_MAX_AGE_MS,
        NAV_POSITION_FINISH_FEEDBACK_MAX_AGE_MS};
    common_active=NAV_ENCODER_COMMON_PROGRESS && stream_active && real_time<delay_time && (vx!=0 || vy!=0);
    plan_tick_ms=motion_tick_ms;stream_control_dt_ms=0;
    if(!common_active) return;
    wheel_history_push(&stream_history,now,stream_nominal_position);
    stream_update_feedback();valid=stream_follow_valid_mask;
    for(i=0;i<4;i++) {
        double a,b;
        error[i]=stream_follow_error[i];direction[i]=0;allow[i]=NAV_POSITION_TOLERANCE_PULSES;
        /* 方向和允许滞后取同一历史窗口，不使用未来预览目标。 */
        if(wheel_history_at(&stream_history,stream_sample_tick[i],i,&b) &&
           wheel_history_at(&stream_history,stream_sample_tick[i]-motion_tick_ms,i,&a)) {
            direction[i]=b-a;
            allow[i]+=fabs(direction[i])*NAV_POSITION_FINISH_FEEDBACK_MAX_AGE_MS/motion_tick_ms;
        } else valid&=~(1U<<i);
    }
    chassis_progress_update(&common_progress,&config,now,motion_tick_ms,error,direction,
        allow,stream_sequence,stream_sample_tick,valid);
    common_fraction+=motion_tick_ms*common_progress.rate;
    plan_tick_ms=(uint32_t)common_fraction;common_fraction-=plan_tick_ms;
    stream_control_dt_ms=motion_tick_ms;
#if MOTION_RAW_LOG_ACTIVE
    { /* 类型9：共同倍率、虚拟步长、真实周期、路线时刻，不在中断格式化。 */
        float trace[4]={(float)common_progress.rate,(float)plan_tick_ms,
                        (float)motion_tick_ms,(float)real_time};
        motion_raw_push(9,trace,sizeof(trace));
    }
#endif
}
#endif

/* 一次只执行一个阻塞道路动作，TIM4读取其速度曲线。 */
static volatile uint8_t route_curve_active = 0;
static unsigned scan_vertex=0;
static int next_path_calibration_direction=0;
static unsigned next_path_cancel_forward_right_exit=0;
static float next_path_entry_adjust=0,next_path_exit_adjust=0;
void PID_set_path_distance_adjustment(float entry_mm,float exit_mm)
{ next_path_entry_adjust=entry_mm;next_path_exit_adjust=exit_mm; }
void PID_set_path_cancel_forward_right_exit(unsigned cancel)
{ next_path_cancel_forward_right_exit=cancel!=0; }
void PID_set_path_calibration_direction(int direction)
{ next_path_calibration_direction=(direction==1 || direction==-1)?direction:0; }

void PID_set_scan_vertex(unsigned vertex) { scan_vertex=vertex; }
static void (*pid_overlap_work)(void) = 0;
/* 仅发车入口设置，下一段动作消费，不影响后续道路互锁。 */
static uint8_t pid_departure_parallel;
void PID_set_departure_parallel(void) { pid_departure_parallel=1; }
/* 前台轮询异步准备；返回1后自动撤销，禁止中断内发机构指令。 */
static int (*pid_prepare_poll)(void) = 0;
void PID_set_prepare_poll(int (*poll)(void)) { pid_prepare_poll=poll; }
void PID_set_overlap_work(void (*work)(void)) { pid_overlap_work=work; }
static void (*pid_arrival_work)(void) = 0;
static uint32_t pid_arrival_lead_ms;
static volatile uint8_t route_path_active=0,route_path_face_heading=0,turn_early_finish=0;
static volatile int route_path_drive_direction=1;
/* The original diagonal start connector keeps its fixed yaw inside the
 * continuous road path; tangent-facing motion starts at the road node. */
static volatile float route_path_fixed_start_mm=0,route_path_fixed_heading=0;
static volatile float route_yaw_ff_peak,route_yaw_error_peak;
void PID_test_log(const char *format,...);
static void motion_transport_report(void);
#if NAV_WHEEL_TRACE_ENABLED && NAV_TRANSLATION_CONTROL_MODE == 1
static void wheel_motion_trace_dump(unsigned reason);
#endif
static volatile uint8_t center_cross_heading=0;
void PID_set_center_cross_heading(uint8_t enabled) { center_cross_heading=enabled ? 1:0; }
static RoutePathProfile route_path;
static RouteFeedProfile route_feed;
/* 只在静止或路径最后直线允许发起回转，前面的直线也可能随后入弯。 */
static uint8_t arm_body_motion_active,arm_body_linear;
int PID_arrival_straight_ready(void)
{
    if(!arm_body_motion_active) return 1;
    if(real_time<(uint32_t)NAV_ROUTE_RAMP_MS || real_time>delay_time) return 0;
    if(route_path_active) {
        unsigned i;
        float end=0, distance, future;
        uint32_t until=real_time+1500U;
        if(!route_path.count) return 0;
        if(until>delay_time) until=delay_time;
        distance=route_feed_distance(&route_feed,(float)real_time);
        future=route_feed_distance(&route_feed,(float)until);
        /* 180度/s下最大210.4度回转含斜坡约1.38秒，预留1.5秒。
         * 出库直线也可转臂，但这段时间的底盘轨迹不得进入下一弯道。 */
        for(i=0;i<route_path.count;++i) {
            const RoutePathPart *part=&route_path.parts[i];
            end+=part->length;
            if(distance<end || i+1==route_path.count)
                return part->radius==0 && future<=end;
        }
        return 0;
    }
    return arm_body_linear && !route_curve_active;
}

/* 原料前推只允许最后一个直线子段，不能借用转臂的1.5秒局部窗口。
 * 先前直线即便足够长，后面还有弯时也不能提前伸出。 */
int PID_arrival_push_ready(void)
{
    float start=0,distance;
    unsigned i;
    if(!PID_arrival_straight_ready()) return 0;
    if(!arm_body_motion_active || !route_path_active) return 1;
    if(!route_path.count || route_path.parts[route_path.count-1].radius!=0) return 0;
    for(i=0;i+1<route_path.count;i++) start+=route_path.parts[i].length;
    distance=route_feed_distance(&route_feed,(float)real_time);
    return distance>=start;
}

static int pid_arm_wait_before_body(int rotating, float w)
{
    if(pid_departure_parallel) return 0;
    if(rotating || w!=0 || route_curve_active) return 1;
    if(!route_path_active) return 0;
    return !route_path.count || route_path.parts[0].radius!=0 ||
           route_feed_distance(&route_feed,1500.0f)>route_path.parts[0].length;
}

static TurnSettle turn_settle;
static float turn_finish_tolerance;
static volatile float curve_first_mm, curve_second_mm, curve_radius_mm;
static volatile float curve_first_x, curve_first_y, curve_second_x, curve_second_y;
static volatile float curve_total_mm;
static volatile uint32_t curve_total_ms, curve_ramp_ms;
#if NAV_TRANSLATION_CONTROL_MODE == 1
static void navigation_route_step(float from,float to,float *forward,float *lateral)
{
    float x0,y0,x1,y1,split;
    *forward=*lateral=0;
    if(to<=from) return;
    if(route_path_fixed_start_mm>0 && from<route_path_fixed_start_mm) {
        split=fminf(to,route_path_fixed_start_mm);
        /* 出库路径坐标已在 nav_path_axes 中乘过行驶方向，倒车时须还原。
         * 此段保持发车0度航向，两轴同步出库；道路段在下方单独应用方向。
         * 漏乘会让一号倒车出库的前后、横移同时反向，二号正向不受影响。 */
        route_path_position_adjusted(&route_path,from,0,&x0,&y0);
        route_path_position_adjusted(&route_path,split,0,&x1,&y1);
        *forward+=route_path_drive_direction*(x1-x0);
        *lateral+=route_path_drive_direction*(y1-y0);
        from=split;
    }
    if(to<=from) return;
    if(route_path_face_heading) {
        float f,l;
        /* Isolated smooth test: forward distance and yaw share arc length;
         * do not chase heading lag by commanding sideways motion. */
f=route_path_drive_direction*(to-from); l=0;
        *forward+=f; *lateral+=l;
    } else {
        route_path_position_adjusted(&route_path,from,NAV_CURVE_TRACK_OFFSET_MM,&x0,&y0);
        route_path_position_adjusted(&route_path,to,NAV_CURVE_TRACK_OFFSET_MM,&x1,&y1);
        *forward+=x1-x0;
        *lateral+=y1-y0;
    }
}

/* 预览当前周期之后的计划位移，并截断到路线终点。 */
static void navigation_preview(float *forward,float *lateral)
{
    float a=fminf(real_time+plan_tick_ms,delay_time);
    float b=wheel_preview_end(real_time,delay_time,plan_tick_ms,NAV_POSITION_LOOKAHEAD_MS,
        route_path_active ? NAV_ROUTE_BRAKE_MS:(route_curve_active ? curve_ramp_ms:route_brake_ms));
    *forward=*lateral=0;
    if(b<=a) return;
    if(route_path_active) {
        navigation_route_step(route_feed_distance(&route_feed,a),
                              route_feed_distance(&route_feed,b),forward,lateral);
    } else if(route_curve_active) {
        float x0,y0,x1,y1;
        float scale=curve_total_mm/(curve_total_ms-curve_ramp_ms);
        route_curve_position(scale*route_curve_progress_ms(a,curve_total_ms,curve_ramp_ms),
            curve_first_mm,curve_second_mm,curve_radius_mm,curve_first_x,curve_first_y,
            curve_second_x,curve_second_y,&x0,&y0);
        route_curve_position(scale*route_curve_progress_ms(b,curve_total_ms,curve_ramp_ms),
            curve_first_mm,curve_second_mm,curve_radius_mm,curve_first_x,curve_first_y,
            curve_second_x,curve_second_y,&x1,&y1);
        *forward=x1-x0; *lateral=(y1-y0);
    } else {
        float ms=b-a;
        if(route_ramp_ms) ms=route_stop_progress_ms(b,delay_time,route_ramp_ms,route_brake_ms)-
                             route_stop_progress_ms(a,delay_time,route_ramp_ms,route_brake_ms);
        *forward=vy*ms/200*2.5f/NAV_FORWARD_DISTANCE_SCALE;
        *lateral=vx*ms/200*2.5f/NAV_LATERAL_DISTANCE_SCALE;
    }
}
/* 任意时间区间的计划轮增量。使用与当前周期相同的位移比例、航向前馈、
 * 转向提前量及平滑宽度；未知的未来航向PID不外推。 */
static void navigation_planned_wheel_step(float a,float b,double wheel[4])
{
    float f=0,l=0,r=0;
    if(route_path_active) {
        navigation_route_step(route_feed_distance(&route_feed,a),route_feed_distance(&route_feed,b),&f,&l);
#if NAV_OUTER_PATH_HEADING_ENABLED
        if(route_path_face_heading && (!route_path_fixed_start_mm ||
            route_feed_distance(&route_feed,a)>=route_path_fixed_start_mm)) {
            r=route_facing_yaw_feedforward(&route_path,
                route_feed_distance(&route_feed,a)+NAV_CURVE_TURN_LEAD_MM,
                route_feed_distance(&route_feed,b)+NAV_CURVE_TURN_LEAD_MM,
                NAV_CURVE_HEADING_BLEND_MM,b-a,NAV_CURVE_YAW_FF_RPM_PER_DEG_S);
            r=fmaxf(-NAV_TURN_MAX_OUTPUT,fminf(NAV_TURN_MAX_OUTPUT,r));
        }
#endif
    } else if(route_curve_active) {
        float x0,y0,x1,y1;
        float scale=curve_total_mm/(curve_total_ms-curve_ramp_ms);
        route_curve_position(scale*route_curve_progress_ms(a,curve_total_ms,curve_ramp_ms),
            curve_first_mm,curve_second_mm,curve_radius_mm,curve_first_x,curve_first_y,curve_second_x,curve_second_y,&x0,&y0);
        route_curve_position(scale*route_curve_progress_ms(b,curve_total_ms,curve_ramp_ms),
            curve_first_mm,curve_second_mm,curve_radius_mm,curve_first_x,curve_first_y,curve_second_x,curve_second_y,&x1,&y1);
        f=x1-x0;l=y1-y0;
    } else {
        float ms=b-a;
        if(route_ramp_ms) ms=route_stop_progress_ms(b,delay_time,route_ramp_ms,route_brake_ms)-
                             route_stop_progress_ms(a,delay_time,route_ramp_ms,route_brake_ms);
        f=vy*ms/200*2.5f/NAV_FORWARD_DISTANCE_SCALE;
        l=vx*ms/200*2.5f/NAV_LATERAL_DISTANCE_SCALE;
    }
    {
        double pf=f*NAV_POSITION_FORWARD_PULSES_PER_MM;
        double pl=l*NAV_POSITION_LATERAL_PULSES_PER_MM;
        double pr=(double)r*NAV_POSITION_PULSES_PER_REV*(b-a)/60000.0;
        wheel[0]=pf+pl-pr;wheel[1]=pf-pl+pr;
        wheel[2]=pf-pl-pr;wheel[3]=pf+pl+pr;
    }
}
/* 只为非单调轮轨迹裁剪预览，四轮共用首次换向前的截止时刻。
 * 最多25个5ms小段，次数固定有界；无总线查询、打印或等待。 */
static void navigation_wheel_preview(void)
{
    float a=fminf(real_time+plan_tick_ms,delay_time);
    float end=wheel_preview_end(real_time,delay_time,plan_tick_ms,NAV_POSITION_LOOKAHEAD_MS,
        route_path_active ? NAV_ROUTE_BRAKE_MS:(route_curve_active ? curve_ramp_ms:route_brake_ms)),t;
    if(common_active) end=fminf(delay_time,fmaxf(end,common_preview_end));
    double step[4];
    navigation_planned_wheel_step((float)real_time,a,step);
    stream_record_planned_direction(step);
    wheel_preview_begin(&stream_wheel_preview,step,a-real_time);
    if(!route_path_active && !route_curve_active) {
        /* 普通直线加减速不改变轮方向，直接保留完整预览，省去重复采样。 */
        navigation_planned_wheel_step(a,end,step);
        wheel_preview_append(&stream_wheel_preview,step,end-real_time);
        if(common_active) common_preview_end=real_time+stream_wheel_preview.horizon_ms[0];
        stream_wheel_preview_valid=1;
        return;
    }
    for(t=a;t<end;t+=5.0f) {
        float b=fminf(t+5.0f,end);
        navigation_planned_wheel_step(t,b,step);
        wheel_preview_append(&stream_wheel_preview,step,b-real_time);
    }
    if(common_active) common_preview_end=real_time+stream_wheel_preview.horizon_ms[0];
    stream_wheel_preview_valid=1;
}

#endif
/* 平移只使用一种指令类型；纯原地转向保留原速度PID。 */
static volatile unsigned motion_error;
static void navigation_wheel_output(float lateral,float forward,float yaw)
{
#if NAV_TRANSLATION_CONTROL_MODE == 1
#if NAV_CURVE_VELOCITY_TEST && NAV_CURVE_DEBUG_MODE
    if(route_path_active && route_path_face_heading) {
        /* Existing path commands are mm/ms * 200. Convert each translation
         * axis through its calibrated pulses/mm into physical wheel rpm. */
        int l=(int)roundf(lateral*300.0f*CAR_X_PULSES_PER_MM/NAV_POSITION_PULSES_PER_REV);
        int f=(int)roundf(forward*300.0f*CAR_Y_PULSES_PER_MM/NAV_POSITION_PULSES_PER_REV);
        int w=(int)roundf(yaw);
        int wheel[4]={f+l-w,f-l+w,f-l-w,f+l+w};
        unsigned i;
        car_move(l,f,w); /* Four velocity commands, then one synchronous trigger. */
#if FLOW_TEST_MODE
        for(i=0;i<4;i++) {
            stream_travel[i]+=wheel[i]*NAV_POSITION_PULSES_PER_REV*motion_tick_ms/60000.0;
            stream_last[i]=(int32_t)round(stream_origin[i]+stream_sign[i]*stream_travel[i]);
            stop_trace_rpm[i]=(uint16_t)(wheel[i]<0 ? -wheel[i]:wheel[i]);
        }
        stop_trace_target=targetValue; stop_trace_correction=yaw;
        stop_trace_capture(0);
#endif
        i=stream_poll_wheel;
        Emm_V5_Read_Sys_Params(stream_address[i],S_CPOS);
        stream_poll_wheel=(stream_poll_wheel+1)%4;
        return;
    }
#endif
    if(stream_active) {
        float pf,pl;
        navigation_preview(&pf,&pl);
        stream_preview_rotation=0;
        navigation_wheel_preview();
        /* 预览保存的是虚拟轨迹区间，限速使用真实执行时间。 */
        if(common_active && plan_tick_ms) {
            unsigned j;
            for(j=0;j<4;j++) stream_wheel_preview.horizon_ms[j]*=(float)motion_tick_ms/plan_tick_ms;
        }
        chassis_stream_output(lateral,forward,yaw,real_time,delay_time,pf,pl,targetValue);
        return;
    }
    /* 位置流未启动时禁止下发速度平移指令。 */
    if(lateral != 0 || forward != 0) {
        motion_error=MOTION_POSITION_FEEDBACK;
        return;
    }
#endif
    car_move(lateral,forward,yaw);
}

uint8_t circle = 0;
float same_time = 0;   //测量PID计算中角度坐标的信息是否重复，也即PID计算的内容是否有效

typedef struct
{
	float kp, ki, kd; //三个系数
    float error, lastError; //误差、上次误差
    float integral, maxIntegral; //积分、积分限幅
    float output, maxOutput; //输出、输出限幅
}PID;
PID mypid = {0}; // 旋转PID，转向前由导航模块指定旋转方向。
static PID heading_pid = {0}; // 平移状态不覆盖旋转状态。
static PID * volatile motion_pid = &mypid;

void Time_Init();
void Clear_Init();

void PID_Init(PID *pid, float p, float i, float d, float maxI, float maxOut)
{
    pid->kp = p;
    pid->ki = i;
    pid->kd = d;
    pid->maxIntegral = maxI;
    pid->maxOutput = maxOut;
}


/**
  * @brief  进行一次pid计算
  *         参数为(pid结构体,目标值,反馈值)
  *
  * @param  pid
  * @param  reference: target_of_value
  * @param  feedback
  * @retval None
  */
void PID_Calc(PID *pid, float reference, float feedback)
{
	//更新数据
    pid->lastError = pid->error; //将旧error存起来
    //计算新误差
    pid->error = pid_angle_error(reference, feedback, pid->lastError);
    //计算微分
    float dout = (pid->error - pid->lastError) * pid->kd;
    //计算比例
    float pout = pid->error * pid->kp;
    //计算积分
    if(pid->ki==0) pid->integral=0;
    else {
        /* 末段小积分只消除残余偏角：大误差、越过目标或进入控制死区后清零。
         * 当前旋转周期为50 ms；系数按每周期定义，不用于平移积分。 */
        if(fabsf(pid->error)>NAV_TURN_I_ACTIVE_DEG || fabsf(pid->error)<=NAV_TURN_CONTROL_DEADBAND_DEG ||
           pid->error*pid->lastError<0) pid->integral=0;
        if(fabsf(pid->error)>NAV_TURN_CONTROL_DEADBAND_DEG && fabsf(pid->error)<=NAV_TURN_I_ACTIVE_DEG)
            pid->integral += pid->error * pid->ki;
    }
    //积分限幅
    if(pid->integral > pid->maxIntegral) pid->integral = pid->maxIntegral;
    else if(pid->integral < -pid->maxIntegral) pid->integral = -pid->maxIntegral;
    //计算输出
    pid->output = pout+dout + pid->integral;
    //输出限幅
    if(pid->output > pid->maxOutput) pid->output =   pid->maxOutput;
    else if(pid->output < -pid->maxOutput) pid->output = -pid->maxOutput;
}

void PIDInit(void)
{
	Time_Init();
    PID_Init(&heading_pid, NAV_HEADING_KP, 0, NAV_HEADING_KD, 0, NAV_HEADING_MAX_OUTPUT);
    PID_Init(&mypid, 1.5, 0, 2, 7, 180); //初始化PID参数
}

void PID_DIL(float v_x,float v_y,int w,uint32_t time,float target)
{
    motion_tick_ms=(motion_pid==&heading_pid && (v_x!=0 || v_y!=0))
        ? NAV_HEADING_CONTROL_PERIOD_MS:50;
    /* TIM4时钟100kHz，调用者修改前必须停止定时器。 */
    TIM_SetAutoreload(TIM4,motion_tick_ms*100U-1U);
	vx = v_x;
	vy = v_y;
	omiga = w;
	delay_time = time;
	real_time = 0;
    plan_tick_ms=motion_tick_ms;
#if NAV_TRANSLATION_CONTROL_MODE == 1
    chassis_progress_reset(&common_progress);common_fraction=0;common_preview_end=0;
    common_active=0;stream_control_dt_ms=0;
#endif
	targetValue = target;
}

static uint32_t translation_imu_sequence,translation_imu_stamp;
static uint32_t heading_sample_elapsed_ms;
static TurnPD rotation_pd;
static uint8_t rotation_pd_active;
static uint32_t rotation_sample_stamp;
static HeadingPD translation_pd;
static float translation_pd_target;
static float translation_heading_integral;
static volatile unsigned motion_imu_degraded;
static volatile uint32_t motion_irq_max_cycles,motion_irq_overruns;
unsigned PID_motion_feedback_degraded(void) { return motion_imu_degraded; }
static volatile unsigned translation_imu_stale_ticks;
static volatile unsigned rotation_imu_stale_ticks;
static unsigned translation_imu_recover,rotation_imu_recover;
static uint32_t heading_pid_sequence;
unsigned PID_motion_error(void) { return motion_error; }

/* 整段纯横移使用独立P配置；曲线、斜移和前后运动保持原增益。
 * vx为车身横向，vy为车身前后方向，不是场地X/Y。横移仍共用原D滤波，I保持配置值。
 * 收尾沿用本段方向；圆角不根据瞬时速度切换增益，以免弯内出现输出跳变。 */
static float translation_heading_output(float error,uint32_t elapsed_ms)
{
    float kp=center_cross_heading ? NAV_CENTER_HEADING_KP:heading_pid.kp;
    unsigned i;
    int lateral_only=!route_curve_active && !route_path_active && vx!=0.0f && vy==0.0f;
    if(route_path_active && !route_path_face_heading && !route_curve_active && route_path.count) {
        /* 路径入口用vx/vy非零占位，不能用占位值判断横移。
         * 按整段几何选择增益，避免圆角内随瞬时速度切换P。 */
        lateral_only=1;
        for(i=0;i<route_path.count;i++)
            if(route_path.parts[i].radius!=0 ||
               fabsf(route_path.parts[i].bx-route_path.parts[i].ax)>.0001f)
                lateral_only=0;
    }
    if(lateral_only)
        kp=NAV_LATERAL_HEADING_KP;
    float ki=center_cross_heading ? NAV_CENTER_HEADING_KI:NAV_HEADING_KI;
    float integral_limit=center_cross_heading ? NAV_CENTER_HEADING_I_MAX_OUTPUT:
                                                NAV_HEADING_I_MAX_OUTPUT;
    float output_limit=center_cross_heading ? NAV_CENTER_HEADING_MAX_OUTPUT:
                                              heading_pid.maxOutput;
    float target_delta=route_path_face_heading ? (targetValue-translation_pd_target):0;
#if NAV_OUTER_PATH_HEADING_ENABLED
    /* Smooth target already has continuous rate. D damps tracking error,
     * not the commanded turn rate supplied by feedforward. */
    if(route_path_face_heading) target_delta=0;
#endif
    float output;
    if(target_delta>180) target_delta-=360;
    else if(target_delta< -180) target_delta+=360;
    output=heading_pd_output_target_timed(&translation_pd,error,target_delta,
        kp,heading_pid.kd,output_limit,elapsed_ms);
    translation_pd_target=targetValue;
    if(route_path_face_heading || ki==0) {
        translation_heading_integral=0;
    } else if(elapsed_ms && elapsed_ms<=250) {
        translation_heading_integral=heading_integral_step(translation_heading_integral,
            error,ki,NAV_HEADING_I_ACTIVE_DEG,integral_limit,elapsed_ms);
        output=fmaxf(-output_limit,
            fminf(output_limit,output+translation_heading_integral));
    }
    return output;
}
static int translation_heading_valid(void)
{
    uint32_t sequence,stamp;
    imu_yaw_sample(&fAngle[2],&sequence,&stamp);
    if(sequence!=translation_imu_sequence) {
        heading_sample_elapsed_ms=translation_imu_sequence ? stamp-translation_imu_stamp:50;
        translation_imu_sequence=sequence;
        translation_imu_stamp=stamp;
    }
    if(sequence==0 || (uint32_t)(pwm_sample_millis()-translation_imu_stamp)>250 ||
       !isfinite(fAngle[2]) || fabsf(fAngle[2])>180.1f) {
        ++translation_imu_stale_ticks;motion_imu_degraded=1;
        translation_imu_recover=1;
        heading_pid.output=0;
        return 0;
    }
    if(translation_imu_recover) {
        heading_pd_reset(&translation_pd,pid_angle_error(targetValue,fAngle[2],0));
        translation_heading_integral=0;heading_sample_elapsed_ms=0;
        heading_pid_sequence=translation_imu_sequence-1;
        translation_imu_recover=0;
    }
    return 1;
}

#if NAV_TRANSLATION_CONTROL_MODE == 1
static int navigation_finish_heading(void)
{
    imu_scan(fAcc,fGyro,fAngle);
    if(!translation_heading_valid()) {
        /* Log-only feedback fault: finish the position plan without stale yaw correction. */
        if(NAV_OPTICAL_FLOW_MODE==2)
            chassis_stream_output(0,0,0,0,NAV_HEADING_CONTROL_PERIOD_MS,0,0,targetValue);
        return 0;
    }
    if(heading_pid_sequence!=translation_imu_sequence) {
        PID_Calc(&heading_pid,targetValue,fAngle[2]);
        heading_pid.output=translation_heading_output(heading_pid.error,
                                                       heading_sample_elapsed_ms);
        heading_pid_sequence=translation_imu_sequence;
    }
    if(fabsf(heading_pid.error)<=NAV_ROAD_HEADING_TOLERANCE_DEG) {
        /* 航向已到位，光流位置外环仍需更新。 */
        if(NAV_OPTICAL_FLOW_MODE==2)
            chassis_stream_output(0,0,0,0,NAV_HEADING_CONTROL_PERIOD_MS,0,0,targetValue);
        return 1;
    }
    /* 保持最终平移坐标，只叠加实测航向修正；TIM4停后在前台执行。
     * 收尾状态下chassis_stream_output使用两次回调的真实耗时积分，
     * 下列规划周期参数仅保留统一接口，不能被解释为实际前台调用间隔。 */
    chassis_stream_output(0,0,heading_pid.output,0,NAV_HEADING_CONTROL_PERIOD_MS,0,0,targetValue);
    return 0;
}
#endif

uint32_t can_motion_failure_count(void);

uint8_t PID_move(float v_x,float v_y,int w,uint32_t time,float target,int pid_choose)
{
    PID *pid;
    int position_finished=0;
    uint32_t send_failures=can_motion_failure_count();
    unsigned imu_before=translation_imu_stale_ticks,turn_before=rotation_imu_stale_ticks;
    unsigned feedback_before=stream_feedback_stale;
	/* 修改PID中断共享状态前先停止中断。 */
	TIM_Cmd(TIM4, DISABLE);
    motion_error=MOTION_OK;
    heading_pid_sequence=0;
    translation_imu_recover=rotation_imu_recover=0;motion_imu_degraded=0;
    pid=pid_choose==1 ? &heading_pid:&mypid;
    motion_pid=pid;
	flag = 0; //运动标志位归零
	/* 原地旋转加速度单独配置；平移加速度保持不变。 */
	if(v_x == 0 && v_y == 0) change_A(NAV_TURN_ACCELERATION);
	else change_A(230);
	if(pid_choose == 0){
		pid->kp = NAV_TURN_KP;
		pid->ki = 0.00;
		pid->kd = NAV_TURN_KD;
	}else if(pid_choose == 1){
		pid->kp = NAV_HEADING_KP;
		pid->ki = 0.00;
		pid->kd = NAV_HEADING_KD;
		/* 固定航向只需小修正；外圈切线航向需要在圆角内连续完成90°转向。 */
		pid->maxOutput = route_path_face_heading ? NAV_TURN_MAX_OUTPUT:
		                                         NAV_HEADING_MAX_OUTPUT;
	}else if(pid_choose == 2){
		pid->kp = 5;
		pid->ki = 0.00;
		pid->kd = 5;
	}else if(pid_choose == 3){
		pid->kp = NAV_TURN_FINAL_KP;
		pid->ki = NAV_TURN_FINAL_KI;
		pid->kd = NAV_TURN_FINAL_KD;
	}else if(pid_choose == 4){
		pid->kp = 2;
		pid->ki = 0.00;
		pid->kd = 0.4;
	}else if(pid_choose == 5){
		/* 180度粗调：限制冲量，使用较强微分提前制动。 */
		pid->kp = NAV_HALF_TURN_KP;
		pid->ki = 0.00;
		pid->kd = NAV_HALF_TURN_KD;
	}else if(pid_choose == 6 || pid_choose == 7){
		/* 180度精调：按选定参数组运行，微分历史独立重置。 */
		pid->kp = NAV_HALF_TURN_FINAL_KP;
		pid->ki = NAV_TURN_FINAL_KI;
		pid->kd = NAV_TURN_FINAL_KD;
	}
	/* 粗转提高上限，180度独立限速；末段精调仍保持低速。 */
	if(v_x == 0 && v_y == 0)
	{
		if(pid_choose == 5) pid->maxOutput = NAV_HALF_TURN_MAX_OUTPUT;
		else if(pid_choose == 6 || pid_choose == 7) pid->maxOutput = NAV_HALF_TURN_FINAL_MAX_OUTPUT;
		else if(pid_choose == 3) pid->maxOutput = NAV_TURN_FINAL_MAX_OUTPUT;
		else pid->maxOutput = NAV_TURN_MAX_OUTPUT;
	}
	if(target > 180){
		target = target -360;
	}else if(target < -180){
		target = target + 360;
	}
#if NAV_TRANSLATION_CONTROL_MODE == 1
    stream_hold_heading=navigation_finish_heading;
    if((v_x!=0 || v_y!=0) && !chassis_stream_begin()) {
        motion_error=MOTION_POSITION_FEEDBACK;
        return 0;
    }
    if(v_x==0 && v_y==0) {stream_active=0;stream_carry_valid=0;}
#if NAV_CURVE_VELOCITY_TEST && NAV_CURVE_DEBUG_MODE
    if(route_path_active && route_path_face_heading) {stream_active=0;stream_carry_valid=0;}
#endif
#endif
	/* 根据当前航向初始化微分，不继承上一段误差。 */
    if(pid_choose==1) {
        imu_yaw_sample(&fAngle[2],&translation_imu_sequence,&translation_imu_stamp);
        pid->error=pid->lastError=isfinite(fAngle[2]) ?
            pid_angle_error(target,fAngle[2],0):0;
        pid->integral=0;
        pid->output=0; /* 本周期前不沿用上一段的修正输出。 */
        heading_pd_reset(&translation_pd,pid->error);
        translation_pd_target=target;
        translation_heading_integral=0;
        heading_pid_sequence=translation_imu_sequence;
        heading_sample_elapsed_ms=0;
    }
    /* 精调积分贡献最多2个输出单位，防止长期顶住后积累大幅反向修正。 */
    if(pid==&mypid) pid->maxIntegral=NAV_TURN_I_MAX_OUTPUT;
    rotation_pd_active=(v_x==0 && v_y==0 && (pid_choose==0 || pid_choose==3 || pid_choose==5 || pid_choose==6 || pid_choose==7));
    if(rotation_pd_active) {
        imu_yaw_sample(&fAngle[2],&heading_pid_sequence,&rotation_sample_stamp);
        pid->error=pid->lastError=isfinite(fAngle[2]) ? pid_angle_error(target,fAngle[2],pid->error):0;
        pid->integral=0; pid->output=0;
        turn_pd_reset(&rotation_pd,pid->error,rotation_sample_stamp);
    }
	PID_DIL(v_x,v_y,w,time,target);
    turn_early_finish=(v_x==0 && v_y==0 && w==0 &&
                      (pid_choose==0 || pid_choose==3 || pid_choose==5 || pid_choose==6 || pid_choose==7));
    turn_finish_tolerance=fabsf(target)<0.5f ? NAV_ROAD_HEADING_TOLERANCE_DEG:
                                             NAV_TURN_TOLERANCE_DEG;
    /* 模式7为工位陀螺仪精修正，不能按普通道路转向容差提前结束。 */
    if(pid_choose==7) turn_finish_tolerance=NAV_STATION_HEADING_TOLERANCE_DEG;
    turn_settle.sequence=imu_angle_sequence();
    turn_settle.valid=turn_settle.samples=0;
	TIM_SetCounter(TIM4, 0);
	TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    /* 仅可能改变车身航向的动作等待转臂；普通直线/横移允许并行。
     * 组合路径先检查起始直线是否覆盖1.5秒转臂窗口，不能因后面有弯就阻塞起步。
     * 窗口与PID_arrival_straight_ready一致；短直线或直接入弯仍等待转臂完成。
     * 原地转向用rotation_pd_active识别，不能仅判断w（PID转向的w也是0）。 */
    if(pid_arm_wait_before_body(rotation_pd_active,w)) {
        uint32_t arm_wait_started=pwm_millis();
        while(!yuantai_motion_done()) delay_ms1(2);
        if(pwm_millis()-arm_wait_started>=10U)
            PID_test_log("~WAIT:ARM_BEFORE_BODY:ms=%lu:mode=%d\n",
                         (unsigned long)(pwm_millis()-arm_wait_started),pid_choose);
    }
    arm_body_motion_active=1;
    pid_departure_parallel=0;
    arm_body_linear=(w==0);
	TIM_Cmd(TIM4, ENABLE); // 参数和完成标志就绪后再开始本次动作
    if (pid_overlap_work != 0)
    {
        void (*work)(void) = pid_overlap_work;
        pid_overlap_work = 0;
        work();
    }
	while(flag == 0){
        if(pid_prepare_poll && pid_prepare_poll()) pid_prepare_poll=0;
        motion_raw_poll();
#if FLOW_RAW_CAPTURE_MODE
        /* 主循环等待运动完成时持续转发原始数据，禁止放进控制中断。 */
        optical_flow_raw_poll();
#endif
        if(pid_arrival_work && delay_time>=real_time &&
           delay_time-real_time<=pid_arrival_lead_ms &&
           (!NAV_ARM_PREPARATION_ACTIVE || PID_arrival_straight_ready())) {
            void (*work)(void)=pid_arrival_work;
            pid_arrival_work=0;
            work(); /* 回调只在前台执行，禁止在TIM4中发送串口或舵机动作。 */
        }
    }
	TIM_Cmd(TIM4, DISABLE);
    arm_body_motion_active=0;
	TIM_ClearITPendingBit(TIM4,TIM_IT_Update);
    /* 仅在前台输出转向结束状态，避免串口打印占用控制中断。 */
    if(rotation_pd_active)
        PID_test_log("~TURNEND:M%d:T%.3f:E%.3f:I%.3f:U%.3f\n",
                     pid_choose,target,pid->error,pid->integral,pid->output);
#if NAV_TRANSLATION_CONTROL_MODE == 1
    /* 只对实际启动的位置流收尾；速度测试和原地转向沿用各自停止方式。 */
    if(stream_active) position_finished=chassis_stream_finish();
    if(position_finished==2) PID_test_log("~STOP:ZERO ONLY:NO VERIFY\n");
    /* 用户要求：发送失败只在前台记录，不改变运动结果、不额外停车。 */
    if(can_motion_failure_count()!=send_failures)
        PID_test_log("~WARN:CAN TX FAILURES:%lu\n",
            (unsigned long)(can_motion_failure_count()-send_failures));
    if((v_x!=0 || v_y!=0) &&
       !(NAV_CURVE_VELOCITY_TEST && NAV_CURVE_DEBUG_MODE &&
         route_path_active && route_path_face_heading) &&
       !position_finished && motion_error==MOTION_OK) {
        motion_error=MOTION_POSITION_TIMEOUT;
#if NAV_POSITION_TIMEOUT_CONTINUE_ENABLED
        {
            /* 用户选择继续执行：不以残差、航向或反馈新鲜度阻断下一段。
             * position_finished 仍为假，计数和诊断仍保留失败事实；
             * 清除的是导航阻断状态，不代表通过到位/停稳验收。 */
            PID_motion_diagnostics();
            motion_raw_control(targetValue,fAngle[2],pid->output,real_time,delay_time,
                               2,MOTION_POSITION_TIMEOUT,stream_active);
            Serial_SendString("~WARN:NAV POS TIMEOUT CONTINUE\n");
            motion_error=MOTION_OK;
        }
#endif
    }
    if(v_x!=0 || v_y!=0) {
        /* 正常段尾结束当前驱动命令，避免旧目标跨段继续追赶。
         * 此处零速不终止路线；超时继续与严格停稳成功分别处理。 */
        if(!stream_stop_verified && (!position_finished || motion_error!=MOTION_OK)) car_move(0,0,0);
        PID_test_log("~STOP:VERIFIED%u:READY%X:BRAKE%u\n",
                     stream_stop_verified,stream_finish_ready_mask,stream_braking);
        if(!position_finished)
            PID_test_log("~RESIDUAL:W2%.2f:W1%.2f:W3%.2f:W4%.2f:DEFER0\n",
                stream_unsettled_error[0],stream_unsettled_error[1],
                stream_unsettled_error[2],stream_unsettled_error[3]);
        optical_flow_diagnostics();
        if(NAV_OPTICAL_FLOW_MODE==2 && stream_flow_degraded)
            Serial_SendString("~WARN:FLOW DEGRADED\n");
    }
#endif
	flag = 0;
	turn_early_finish=0;
	if(pid!=&heading_pid) pid->maxOutput = 230;
    /* 动作间保持IMU接收；同步关闭定时器并清除更新标志，代替固定100ms停顿。 */
	pid_arrival_work=0;
    /* Foreground logging only; never block TIM4 to print diagnostics. */
    if(translation_imu_stale_ticks!=imu_before || rotation_imu_stale_ticks!=turn_before)
        PID_test_log("~WARN:IMU CONTINUE:MOVE%u:TURN%u\n",
            translation_imu_stale_ticks-imu_before,rotation_imu_stale_ticks-turn_before);
    if(stream_feedback_stale!=feedback_before)
        PID_test_log("~WARN:WHEEL FB STALE:COUNT%u\n",stream_feedback_stale-feedback_before);
    motion_raw_control(targetValue,fAngle[2],pid->output,real_time,delay_time,2,motion_error,stream_active);
    motion_transport_report();
#if NAV_WHEEL_TRACE_ENABLED && NAV_TRANSLATION_CONTROL_MODE == 1
    if(v_x!=0 || v_y!=0) wheel_motion_trace_dump(motion_error);
#endif
    return motion_error==MOTION_OK;
}



//定时读取陀螺仪角度数据进行PID计算
static void motion_control_tick(void)
{
    PID *pid=motion_pid;
	if (TIM_GetITStatus(TIM4, TIM_IT_Update) == SET)
	{
		TIM_ClearITPendingBit(TIM4,TIM_IT_Update); /* Clear on entry: preserve a late update. */
		if(real_time <= delay_time && dianji_move_flag){
            uint32_t angle_sequence=imu_angle_sequence();
#if NAV_TRANSLATION_CONTROL_MODE == 1
            navigation_common_step();
#endif
			imu_scan(fAcc, fGyro, fAngle);
			feedbackValue = fAngle[2]; //反馈值
            int imu_ready=1;
            /* Feedback faults are logged, not motion aborts. Never feed NaN to PID. */
            if(vx!=0 || vy!=0) imu_ready=translation_heading_valid();
            if(rotation_pd_active) {
                imu_yaw_sample(&fAngle[2],&angle_sequence,&rotation_sample_stamp);
                feedbackValue=fAngle[2];
                imu_ready=angle_sequence && (uint32_t)(pwm_sample_millis()-rotation_sample_stamp)<=250U &&
                          isfinite(feedbackValue) && fabsf(feedbackValue)<=180.1f;
                if(!imu_ready) {
                    ++rotation_imu_stale_ticks;motion_imu_degraded=1;rotation_imu_recover=1;
                    if(!isfinite(pid->output)) pid->output=0;
                } else if(rotation_imu_recover) {
                    pid->integral=0; /* 反馈恢复时丢弃失联前的积分。 */
                    turn_pd_reset(&rotation_pd,pid_angle_error(targetValue,feedbackValue,0),rotation_sample_stamp);
                    heading_pid_sequence=angle_sequence-1;rotation_imu_recover=0;
                }
            }
            if(vx!=0 || vy!=0) {
                angle_sequence=translation_imu_sequence;
                feedbackValue=fAngle[2];
            }
            if(route_path_active && route_path_face_heading) {
                float heading_time=fminf((float)real_time+0.5f*plan_tick_ms,
                                         (float)delay_time);
                float heading_distance=route_feed_distance(&route_feed,heading_time);
                targetValue=(route_path_fixed_start_mm>0 &&
                             heading_distance<=route_path_fixed_start_mm) ?
                            route_path_fixed_heading:
                            route_facing_heading_blended(&route_path,heading_distance+NAV_CURVE_TURN_LEAD_MM,NAV_CURVE_HEADING_BLEND_MM);
            }
            /* 两阶段旋转都用新鲜完整IMU角度；阶段切换重置微分，不继承前段制动历史。 */
            if(imu_ready && ((vx==0 && vy==0 && !rotation_pd_active) || heading_pid_sequence!=angle_sequence)) {
                PID_Calc(pid, targetValue, feedbackValue);
                if(pid==&heading_pid)
					pid->output=translation_heading_output(pid->error,heading_sample_elapsed_ms);
                if(rotation_pd_active && !NAV_TURN_LEGACY_PROFILE) {
                    float pd=turn_pd_output(&rotation_pd,pid->error,pid->kp,pid->kd,
                                           pid->maxOutput,rotation_sample_stamp);
                    pid->output=fmaxf(-pid->maxOutput,fminf(pid->maxOutput,pd+pid->integral));
                }
                heading_pid_sequence=angle_sequence;
            }
            /* 提前结束要求达到内部精度；时间耗尽后交给上层按0.3度稳定验收。 */
            if(imu_ready && turn_early_finish && real_time>=150 &&
               angle_sequence==imu_angle_sequence() &&
               turn_settle_update_limit(&turn_settle,angle_sequence,pwm_millis(),
                                        feedbackValue,pid->error,
                                        fminf(turn_finish_tolerance,NAV_TURN_CONTROL_DEADBAND_DEG))) {
                car_move(0,0,0);
                flag=1;
                return;
            }
			if(feedbackValue == feedbackValue_pre){
				same_time++;
			}
			feedbackValue_pre = fAngle[2];
            if (route_path_active) {
                float forward,lateral,x_command,y_command;
                float dt=common_active ? motion_tick_ms:fminf((float)motion_tick_ms,fmaxf(0,(float)delay_time-real_time));
                navigation_route_step(route_feed_distance(&route_feed,(float)real_time),
                                      route_feed_distance(&route_feed,(float)real_time+plan_tick_ms),
                                      &forward,&lateral);
                /* Preview and actual integration use the same connector split and axis mapping. */
                /* Interval displacement is integrated once, including a partial final tick. */
                x_command=dt>0 ? forward*200.0f/dt*NAV_FORWARD_DISTANCE_SCALE/2.5f:0;
                y_command=dt>0 ? lateral*200.0f/dt*NAV_LATERAL_DISTANCE_SCALE/2.5f:0;
                {
                    float yaw_output=pid->output;
#if NAV_OUTER_PATH_HEADING_ENABLED
                    /* Feedforward supplies the turn; feedback only trims it. */
                    yaw_output=fmaxf(-NAV_HEADING_MAX_OUTPUT,fminf(NAV_HEADING_MAX_OUTPUT,yaw_output));
#endif
                    if(route_path_face_heading && (!route_path_fixed_start_mm ||
                        route_feed_distance(&route_feed,(float)real_time)>=route_path_fixed_start_mm)) {
                        float ff=route_facing_yaw_feedforward(&route_path,
                            route_feed_distance(&route_feed,(float)real_time)+NAV_CURVE_TURN_LEAD_MM,
                            route_feed_distance(&route_feed,(float)real_time+plan_tick_ms)+NAV_CURVE_TURN_LEAD_MM,
                            NAV_CURVE_HEADING_BLEND_MM,(float)motion_tick_ms,
                            NAV_CURVE_YAW_FF_RPM_PER_DEG_S);
                        route_yaw_ff_peak=fmaxf(route_yaw_ff_peak,fabsf(ff));
                        route_yaw_error_peak=fmaxf(route_yaw_error_peak,fabsf(pid->error));
                        yaw_output=fmaxf(-NAV_TURN_MAX_OUTPUT,fminf(NAV_TURN_MAX_OUTPUT,yaw_output+ff));
                    }
                    navigation_wheel_output(y_command,x_command,yaw_output);
                }
            } else if (route_curve_active) {
                float x0,y0,x1,y1;
                float dt=common_active ? motion_tick_ms:fminf((float)motion_tick_ms,fmaxf(0,(float)delay_time-real_time));
                float effective=(float)(curve_total_ms-curve_ramp_ms);
                float s0=effective>0 ? curve_total_mm*route_curve_progress_ms(
                    (float)real_time,(float)curve_total_ms,(float)curve_ramp_ms)/effective:0;
                float s1=effective>0 ? curve_total_mm*route_curve_progress_ms(
                    (float)real_time+fminf(plan_tick_ms,dt),(float)curve_total_ms,(float)curve_ramp_ms)/effective:0;
                route_curve_position(s0,curve_first_mm,curve_second_mm,curve_radius_mm,
                    curve_first_x,curve_first_y,curve_second_x,curve_second_y,&x0,&y0);
                route_curve_position(s1,curve_first_mm,curve_second_mm,curve_radius_mm,
                    curve_first_x,curve_first_y,curve_second_x,curve_second_y,&x1,&y1);
                navigation_wheel_output(dt>0 ? (y1-y0)*200/dt*NAV_LATERAL_DISTANCE_SCALE/2.5f:0,
                    dt>0 ? (x1-x0)*200/dt*NAV_FORWARD_DISTANCE_SCALE/2.5f:0,pid->output);
            } else if (route_ramp_ms != 0) {
                /* 按本周期实际时长计算平均速度，小数留到累计脉冲目标再舍入。 */
                float before=route_stop_progress_ms((float)real_time,(float)delay_time,(float)route_ramp_ms,(float)route_brake_ms);
                float after=route_stop_progress_ms((float)real_time+plan_tick_ms,(float)delay_time,(float)route_ramp_ms,(float)route_brake_ms);
                float dt=common_active ? motion_tick_ms:fminf((float)motion_tick_ms,fmaxf(0,(float)delay_time-real_time));
                float scale=dt>0 ? (after-before)/dt:0;
                navigation_wheel_output(vx*scale,vy*scale,pid->output);
			} else {
                /* chassis_stream_output clips dt; do not clip velocity a second time. */
                float output=pid->output;
                /* 仅修正新鲜IMU反馈下的原地转向量化，平移及圆角保持原控制。 */
                if(rotation_pd_active && imu_ready)
                    output=(float)turn_motor_command(output,pid->error,
                        fminf(turn_finish_tolerance,NAV_TURN_CONTROL_DEADBAND_DEG));
                navigation_wheel_output(vx,vy,output);
            }
			flag = 0;
		}else if(PID_control_flag == 0){
#if NAV_TRANSLATION_CONTROL_MODE == 1
            if(!stream_active)
#endif
			car_move(0,0,0);
			flag =1;
		}
		real_time+=plan_tick_ms; // 累计时间须匹配实际定时器周期。
		circle++;
	}
}

#if MOTION_RAW_LOG_ACTIVE
/* 两类原样内存快照：名义double位置+请求int32目标；收尾掩码与时间。
 * 编码器原始CPOS和实际发送速度/目标另见CAN原帧，不能混同为同一时刻。 */
static void motion_raw_stream(unsigned phase)
{
    uint8_t plan[48];uint32_t finish[8];
    memcpy(plan,stream_nominal_position,32);memcpy(plan+32,stream_last,16);
    motion_raw_push(6,plan,sizeof(plan));
    if(phase==1) {
        finish[0]=stream_finish_feedback_mask;finish[1]=stream_finish_ready_mask;
        finish[2]=stream_finish_quiet_mask;finish[3]=stream_finish_heading_ready;
        finish[4]=stream_finish_wait_ms;finish[5]=stream_finish_stable_ms;
        finish[6]=stream_finish_grace;finish[7]=stream_finish_flow_ready;
        motion_raw_push(7,finish,sizeof(finish));
        motion_raw_control(targetValue,fAngle[2],heading_pid.output,real_time,delay_time,1,motion_error,stream_active);
    }
}
#endif

void TIM4_IRQHandler(void)
{
    uint32_t start=DWT->CYCCNT;
    uint32_t used;
    motion_control_tick();
    motion_raw_control(targetValue,feedbackValue,motion_pid->output,real_time,delay_time,0,motion_error,stream_active);
    used=DWT->CYCCNT-start;
    if(used>motion_irq_max_cycles) motion_irq_max_cycles=used;
    if(used>=(SystemCoreClock/1000U)*motion_tick_ms) ++motion_irq_overruns;
}

void PID_set_arrival_work(void (*work)(void),uint32_t lead_ms)
{
    pid_arrival_work=work; pid_arrival_lead_ms=lead_ms;
}

static uint8_t pid_car_move_path(const RoutePathPoint *points,unsigned count,
                                   float radius,float angle,float speed,unsigned slow_corner,
                                   uint8_t face_heading,int drive_direction,
                                   void (*work)(void),void (*arrival)(void),
                                   uint8_t allow_shallow_join)
{
    uint8_t result;
    unsigned scan=scan_vertex;
    int calibration_direction=next_path_calibration_direction ? next_path_calibration_direction:drive_direction;
    unsigned cancel_forward_right_exit=next_path_cancel_forward_right_exit;
    float entry_adjust=next_path_entry_adjust,exit_adjust=next_path_exit_adjust;
    next_path_entry_adjust=next_path_exit_adjust=0;
    next_path_cancel_forward_right_exit=0;
    next_path_calibration_direction=0;
    motion_error=MOTION_OK;
    scan_vertex=0;
    if(speed<=0 || (drive_direction!=1 && drive_direction!=-1) ||
       !(allow_shallow_join ? route_path_build_start(&route_path,points,count,radius):
                             route_path_build(&route_path,points,count,radius))) return 0;
    #if NAV_CURVE_DEBUG_MODE
    if(face_heading && !allow_shallow_join &&
       !route_path_build_smooth(&route_path,points,count,radius)) return 0;
#else
#if NAV_MEASURED_ACTION_COMP_ENABLED && !MOTION_CALIBRATION_MODE
    (void)cancel_forward_right_exit;(void)entry_adjust;(void)exit_adjust;
    if(face_heading) {
        unsigned measured_case;
        /* 先生成无旧补偿的几何，再套对应动作实测值；不叠加历史26/44/30mm调整。 */
        route_path_upgrade_motion_adjusted(&route_path,calibration_direction,allow_shallow_join,0,0,0,0);
        measured_case=route_measured_adjust(&route_path,calibration_direction,speed,allow_shallow_join);
#if FLOW_SERIAL_LOG_ENABLED
        PID_test_log("~ACTIONCOMP:CASE%u\n",measured_case);
#else
        (void)measured_case;
#endif
    }
#else
    if(face_heading) route_path_upgrade_motion_adjusted(&route_path,calibration_direction,allow_shallow_join,
                                              NAV_CURVE_DISTANCE_COMP_ENABLED,cancel_forward_right_exit,
                                              entry_adjust,exit_adjust);
#endif
#endif
    if(!route_feed_build_scan_corner_soft(&route_feed,&route_path,speed,NAV_CURVE_SPEED,
                             NAV_ROUTE_RAMP_MS,slow_corner,NAV_CENTER_CURVE_SPEED,
                             scan,NAV_QR_SPEED,NAV_ROUTE_BRAKE_MS,NAV_CENTER_CURVE_BRAKE_MS,
                             NAV_CENTER_CURVE_RAMP_MS)) return 0;
#if FLOW_SERIAL_LOG_ENABLED
    if(face_heading) PID_test_log("~PATHMODE:DRIVE%d:CAL%d\n",drive_direction,calibration_direction);
#endif
    curve_total_mm=route_path.length;
    curve_total_ms=(uint32_t)ceilf(route_feed.total_ms);
    route_path_fixed_start_mm=allow_shallow_join ?
        sqrtf((points[1].x-points[0].x)*(points[1].x-points[0].x)+
              (points[1].y-points[0].y)*(points[1].y-points[0].y)):0;
    route_path_fixed_heading=angle;
    route_ramp_ms=0;
    route_path_face_heading=face_heading;
    route_path_drive_direction=drive_direction;
    route_yaw_ff_peak=route_yaw_error_peak=0;
    route_path_active=1;
    if(work) pid_overlap_work=work;
    PID_set_arrival_work(arrival,NAV_ARM_PREPARATION_ACTIVE ? NAV_ARM_ARRIVAL_LEAD_MS:900);
    result=PID_move(1,1,0,curve_total_ms,angle,1);
#if FLOW_SERIAL_LOG_ENABLED
    if(face_heading) PID_test_log("~CURVE:R%.0f:BLEND%.0f:LEAD%.0f:FF%.1f:ERR%.2f\n",
        (double)radius,(double)NAV_CURVE_HEADING_BLEND_MM,(double)NAV_CURVE_TURN_LEAD_MM,
        (double)route_yaw_ff_peak,(double)route_yaw_error_peak);
#endif
    route_path_active=0;
    route_path_face_heading=0;
    route_path_drive_direction=1;
    route_path_fixed_start_mm=0;
    return result;
}

uint8_t PID_car_move_path_with_corner(const RoutePathPoint *points,unsigned count,
                                   float radius,float angle,float speed,unsigned slow_corner,
                                   void (*work)(void),void (*arrival)(void))
{
    return pid_car_move_path(points,count,radius,angle,speed,slow_corner,0,1,
                             work,arrival,0);
}

uint8_t PID_car_move_path_facing_with_corner(const RoutePathPoint *points,unsigned count,
                                   float radius,float angle,float speed,unsigned slow_corner,
                                   int drive_direction,
                                   void (*work)(void),void (*arrival)(void))
{
    return pid_car_move_path(points,count,radius,angle,speed,slow_corner,1,
                             drive_direction,work,arrival,0);
}

uint8_t PID_car_move_path_facing_start_with_corner(const RoutePathPoint *points,unsigned count,
                                   float radius,float angle,float speed,unsigned slow_corner,
                                   int drive_direction,
                                   void (*work)(void),void (*arrival)(void))
{
    return pid_car_move_path(points,count,radius,angle,speed,slow_corner,1,
                             drive_direction,work,arrival,1);
}



uint8_t PID_car_move_path_with_work(const RoutePathPoint *points,unsigned count,
                                   float radius,float angle,float speed,
                                   void (*work)(void),void (*arrival)(void))
{
    return PID_car_move_path_with_corner(points,count,radius,angle,speed,0,work,arrival);
}

/*
	输入横纵移动的坐标，移动移动加速度和速度
	单位是mm
	一般设置加速度为70rpm，速度为50rpm
*/
void car_move_distance(float x,float y,int a_in,int speed_in)
{
	delay_ms1(10);//防止堵塞can通信
	change_SNA1(a_in,speed_in);
	car_move_distance_y(x);
	car_move_delay(x,a_in,speed_in,1);

	delay_ms1(10);//防止堵塞can通信
	change_SNA1(a_in,speed_in);
	car_move_distance_x(y);
	car_move_delay(y,a_in,speed_in,0);
}




//单位是mm
void PID_car_move_distance_profile(float x,float y,float angel,float speed,
                                     void (*work)(void),uint32_t ramp_ms,uint32_t brake_ms)
{
    double calibrated_x=x*NAV_FORWARD_DISTANCE_SCALE;
    double calibrated_y=car_straight_lateral_distance(x,y)*NAV_LATERAL_DISTANCE_SCALE;
    double distance=sqrt(calibrated_x*calibrated_x+calibrated_y*calibrated_y);
    TranslationProfile profile;
    if (!isfinite(distance) || !isfinite(speed) || distance<0.01f || speed<=0.0f) return;
    if (!translation_profile_build(&profile,distance*80.0/speed,
            ramp_ms,brake_ms,NAV_HEADING_CONTROL_PERIOD_MS)) return;
    /* 保留单轴标定倍率，同时协调两轴修正。 */
    change_A(0);
    route_ramp_ms=profile.ramp_ms;
    route_brake_ms=profile.brake_ms;
    /* 缩短行程时同时降低峰值速度，两个轴使用同一时序，保持运动方向。
     * 当前周期和位置预览都对同一缓启停积分，避免目标与限速不一致。 */
    if(work) pid_overlap_work=work;
    PID_move(calibrated_y*speed/distance*profile.speed_scale,
             calibrated_x*speed/distance*profile.speed_scale,
             0,profile.total_ms,angel,1);
    route_ramp_ms=0;
    route_brake_ms=0;
}


void PID_car_move_distance_with_work(float x,float y,float angle,float speed,
                                     void (*work)(void))
{
    PID_car_move_distance_profile(x,y,angle,speed,work,NAV_ROUTE_RAMP_MS,NAV_ROUTE_BRAKE_MS);
}


void PID_car_move_distance(float x,float y,float angel,float speed)
{
    PID_car_move_distance_with_work(x,y,angel,speed,0);
}

uint8_t PID_car_move_curve_with_work(float first_x, float first_y,
                                     float second_x, float second_y,
                                     float radius_mm, float angle, float speed,
                                     void (*work)(void))
{
    float first_mm = sqrtf(first_x*first_x + first_y*first_y);
    float second_mm = sqrtf(second_x*second_x + second_y*second_y);
    float total_mm, base_ms;
    RoutePathPoint points[3];
    uint8_t result;
    if (speed <= 0.0f || radius_mm <= 0.0f ||
        first_mm < radius_mm * 2.0f || second_mm < radius_mm * 2.0f ||
        fabsf(first_x*second_x + first_y*second_y) > 0.01f * first_mm * second_mm)
        return 0;
    /* 单拐角与整段道路共用位移积分，非正交调用保留原回退路径。 */
    points[0].x=points[0].y=0;
    points[1].x=first_x; points[1].y=first_y;
    points[2].x=first_x+second_x; points[2].y=first_y+second_y;
    if(PID_car_move_path_with_work(points,3,radius_mm,angle,speed,work,pid_arrival_work))
        return 1;
    if(motion_error!=MOTION_OK) return 0; /* 已部分移动的路径不能重播。 */
    total_mm = route_curve_length(first_mm,second_mm,radius_mm);
    /* 平均2.5比例位于两轴实测比例之间。 */
    base_ms = total_mm * 2.5f * 80.0f / speed;
    if (base_ms > 30000.0f) return 0;
    curve_first_mm = first_mm;
    curve_second_mm = second_mm;
    curve_radius_mm = radius_mm;
    curve_first_x = first_x / first_mm;
    curve_first_y = first_y / first_mm;
    curve_second_x = second_x / second_mm;
    curve_second_y = second_y / second_mm;
    curve_total_mm = total_mm;
    curve_ramp_ms = base_ms >= 2.0f*NAV_ROUTE_RAMP_MS ? NAV_ROUTE_RAMP_MS : (uint32_t)(base_ms / 2.0f);
    curve_total_ms = (uint32_t)base_ms + curve_ramp_ms;
    route_ramp_ms = 0;
    route_curve_active = 1;
    /* 非零占位保持平移加速模式，TIM4随后使用连续变化的路径切线。 */
    pid_overlap_work = work;
    result = PID_move(1,1,0,curve_total_ms,angle,1);
    route_curve_active = 0;
    return result;
}

uint8_t PID_car_move_curve(float first_x, float first_y,
                           float second_x, float second_y,
                           float radius_mm, float angle, float speed)
{
    return PID_car_move_curve_with_work(first_x,first_y,second_x,second_y,
                                        radius_mm,angle,speed,0);
}

void Time_Init()
{
    /*开启时钟*/
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE); // 开启TIM4的时钟

    /*配置时钟源*/
    TIM_InternalClockConfig(TIM4);

    /*时基单元初始化*/
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure; // 定义结构体变量
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1; // 时钟分频
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up; // 计数器模式
    TIM_TimeBaseInitStructure.TIM_Period = 10000/2 - 1; // 计数周期，即ARR的值
    TIM_TimeBaseInitStructure.TIM_Prescaler = 840 - 1; // 预分频器，即PSC的值
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0; // 重复计数器
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseInitStructure); // 配置TIM4的时基单元

    /*中断输出配置*/
    TIM_ClearFlag(TIM4, TIM_FLAG_Update); // 清除定时器更新标志位
    TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE); // 开启TIM4的更新中断

    /*NVIC中断分组*/
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2); // 配置NVIC为分组2

    /*NVIC配置*/
    NVIC_InitTypeDef NVIC_InitStructure; // 定义结构体变量
    NVIC_InitStructure.NVIC_IRQChannel = TIM4_IRQn; // 选择配置NVIC的TIM4线
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE; // 使能NVIC线路
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1; // 指定优先级
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1; // 指定响应优先级
    NVIC_Init(&NVIC_InitStructure); // 配置NVIC外设
}

void PID_motion_diagnostics(void)
{
#if NAV_TRANSLATION_CONTROL_MODE == 1
    char line[96];
    unsigned i;
    if(motion_error!=MOTION_POSITION_TIMEOUT) return;
    snprintf(line,sizeof(line),"~POS:H%d:F%X:R%X\n",stream_finish_heading_ready,
             stream_finish_feedback_mask,stream_finish_ready_mask);
    Serial_SendString(line);
    PID_test_log("~POS:Q%X:WAIT%u:STABLE%u:GRACE%d:FLOW%d\n",
                 stream_finish_quiet_mask,stream_finish_wait_ms,stream_finish_stable_ms,
                 stream_finish_grace,stream_finish_flow_ready);
    for(i=0;i<4;i++) {
        snprintf(line,sizeof(line),"~POS:W%u:E%.2f:V%.2f\n",(unsigned)stream_address[i],
                 stream_finish_error[i],stream_finish_speed[i]);
        Serial_SendString(line);
    }
#endif
}

void PID_flow_test_status(float *x,float *y,unsigned *degraded)
{
#if NAV_TRANSLATION_CONTROL_MODE == 1
    *x=stream_flow_fix_x; *y=stream_flow_fix_y; *degraded=stream_flow_degraded;
#else
    *x=*y=0; *degraded=1;
#endif
}

void PID_test_log(const char *format,...)
{
    char line[320];va_list args;
    va_start(args,format);vsnprintf(line,sizeof(line),format,args);va_end(args);
    Serial_SendString(line);
}

#if NAV_WHEEL_TRACE_ENABLED && NAV_TRANSLATION_CONTROL_MODE == 1
/* 前台输出；BEGIN/END携带实际配置和退出原因。CPOS为65536/转原始整数，
 * PLAN/REQ/SENT单位为驱动脉冲。SENT只代表CAN完整发送并触发，不代表轮子到位。 */
static void wheel_motion_trace_dump(unsigned reason)
{
    unsigned n,i,start=wheel_trace_count>WHEEL_TRACE_CAPACITY?wheel_trace_count-WHEEL_TRACE_CAPACITY:0;
    PID_test_log("~WCFG:BEGIN%lu:END%lu:REASON%u:COUNT%u:LOST%u:PPREV%.0f:F%.8f:L%.8f:DT%u:LOOK%d:FLOW%d:H%.1f:AX%.0f,%.0f,%.0f,%.0f\n",
        (unsigned long)wheel_trace_begin_ms,(unsigned long)pwm_sample_millis(),reason,wheel_trace_count,start,
        (double)NAV_POSITION_PULSES_PER_REV,(double)CAR_Y_PULSES_PER_MM,(double)CAR_X_PULSES_PER_MM,
        NAV_HEADING_CONTROL_PERIOD_MS,NAV_POSITION_LOOKAHEAD_MS,NAV_OPTICAL_FLOW_MODE,(double)FLOW_HEIGHT_MM,
        (double)FLOW_AXIS_XX,(double)FLOW_AXIS_XY,(double)FLOW_AXIS_YX,(double)FLOW_AXIS_YY);
    PID_test_log("~WCFG:ROUTE%d:CURVE%d:RAMP%d:BRAKE%d:COMP%d:TOL%.1f:FINISH_RPM%.1f:RXMAX%u:DRIVE%d:FF%.7f:LEAD%.1f\n",
        NAV_ROUTE_SPEED,NAV_CURVE_SPEED,NAV_ROUTE_RAMP_MS,NAV_ROUTE_BRAKE_MS,NAV_CURVE_DISTANCE_COMP_ENABLED,
        (double)NAV_POSITION_TOLERANCE_PULSES,(double)NAV_POSITION_FINISH_MAX_RPM,
        NAV_POSITION_FINISH_FEEDBACK_MAX_AGE_MS,route_path_drive_direction,
        (double)NAV_CURVE_YAW_FF_RPM_PER_DEG_S,(double)NAV_CURVE_TURN_LEAD_MM);
    for(n=start;n<wheel_trace_count;n++) {
        const WheelMotionTrace *r=&wheel_trace[n%WHEEL_TRACE_CAPACITY];
        for(i=0;i<4;i++) PID_test_log("~WHEEL:MS%lu:PH%u:W%u:CPOS%ld:RX%lu:SEQ%lu:PLAN%.3f:REQ%ld:RPM%u:SENT%ld:TX%lu:BATCH%lu:SRPM%u:Y%.3f:HOR%.1f:G%u:F%u\n",
            (unsigned long)r->ms,r->phase,stream_address[i],(long)r->cpos[i],
            (unsigned long)r->received[i],(unsigned long)r->sequence[i],(double)r->nominal[i],
            (long)r->requested[i],r->rpm[i],(long)r->sent[i].target,(unsigned long)r->sent[i].sent_ms,
            (unsigned long)r->sent[i].batch,r->sent[i].rpm,(double)r->yaw,(double)r->horizon[i],
            !!(r->guard&(1U<<i)),!!(r->fresh&(1U<<i)));
    }
    PID_test_log("~WEND:REASON%u:READY%X:QUIET%X:WAIT%u\n",reason,stream_finish_ready_mask,
        stream_finish_quiet_mask,stream_finish_wait_ms);
}
#endif
void PID_stop_trace_dump(void)
{
    uint32_t failures,dropped,expired,skipped,peak,age;
    can_tx_diagnostics(&failures,&dropped,&expired,&skipped,&peak,&age);
    PID_test_log("~SCHED:IRQ_MAX_US%lu:OVERRUN%lu:CAN_PEAK%lu:AGE_US%lu:F%lu:D%lu:E%lu:S%lu\n",
        (unsigned long)(motion_irq_max_cycles/(SystemCoreClock/1000000U)),
        (unsigned long)motion_irq_overruns,(unsigned long)peak,(unsigned long)age,
        (unsigned long)failures,(unsigned long)dropped,(unsigned long)expired,(unsigned long)skipped);
#if FLOW_TEST_MODE && NAV_TRANSLATION_CONTROL_MODE == 1
    unsigned n,i;
    PID_test_log("~STOPTRACE:COUNT%u:DROPPED%u:ACTUAL_UNIT_65536_PER_REV:TARGET_UNIT_PULSE\r\n",stop_trace_count,stop_trace_dropped);
    for(n=0;n<stop_trace_count;n++) {
        const StopTrace *r=&stop_trace[n];
        PID_test_log("~STOP:%lu:PH%u:Y%.3f:T%.3f:U%.3f",(unsigned long)r->ms,r->phase,
               (double)r->yaw,(double)r->target_yaw,(double)r->correction);
        for(i=0;i<4;i++) PID_test_log(":W%u,%ld,%ld,%u,%lu",stream_address[i],
            (long)r->target[i],(long)r->actual[i],r->rpm[i],(unsigned long)r->sequence[i]);
        PID_test_log("\r\n");
    }
#endif
}

static void motion_transport_report(void)
{
    static uint32_t last_failure,last_drop,last_expired,last_skip,last_overrun;
    uint32_t failures,dropped,expired,skipped,peak,age;
    can_tx_diagnostics(&failures,&dropped,&expired,&skipped,&peak,&age);
    if(failures!=last_failure || dropped!=last_drop || expired!=last_expired ||
       skipped!=last_skip || motion_irq_overruns!=last_overrun) {
        PID_test_log("~WARN:CAN F%lu D%lu E%lu S%lu Q%lu AGE%lu:IRQ MAX%luus OVER%lu\n",
            (unsigned long)failures,(unsigned long)dropped,(unsigned long)expired,
            (unsigned long)skipped,(unsigned long)peak,(unsigned long)age,
            (unsigned long)(motion_irq_max_cycles/(SystemCoreClock/1000000U)),
            (unsigned long)motion_irq_overruns);
        last_failure=failures;last_drop=dropped;last_expired=expired;
        last_skip=skipped;last_overrun=motion_irq_overruns;
    }
}
