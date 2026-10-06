#include "stm32f4xx.h"                  // Device header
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
#include "route_curve_profile.h"
#include "route_path_profile.h"
#include "route_feed_profile.h"
#include "turn_settle.h"
#include "../../app/navigation_config.h"

#if NAV_TRANSLATION_CONTROL_MODE == 1
#include "chassis_position_stream.h"
#endif

#define pi  3.1415926/180

float feedbackValue = 0; //这里获取到被控对象的反馈值
float feedbackValue_pre = 0;
volatile float targetValue = 0; //这里获取到目标值
float fAcc[3], fGyro[3], fAngle[3];
volatile int vx,vy,omiga,flag;
volatile uint32_t delay_time = 0;
volatile uint32_t real_time = 0;
volatile uint8_t dianji_move_flag = 0;
volatile uint8_t PID_control_flag = 0;
/* Only fast route translation uses the longer software acceleration ramp. */
static volatile uint16_t route_ramp_ms = 0;
static volatile uint16_t route_brake_ms = 0;
/* Only one blocking route move runs at a time; TIM4 reads this profile. */
static volatile uint8_t route_curve_active = 0;
static unsigned scan_vertex=0;
void PID_set_scan_vertex(unsigned vertex) { scan_vertex=vertex; }
static void (*pid_overlap_work)(void) = 0;
void PID_set_overlap_work(void (*work)(void)) { pid_overlap_work=work; }
static void (*pid_arrival_work)(void) = 0;
static uint32_t pid_arrival_lead_ms;
static volatile uint8_t route_path_active=0, turn_early_finish=0;
static RoutePathProfile route_path;
static RouteFeedProfile route_feed;
static float path_x_round_error,path_y_round_error;
static TurnSettle turn_settle;
static volatile float curve_first_mm, curve_second_mm, curve_radius_mm;
static volatile float curve_first_x, curve_first_y, curve_second_x, curve_second_y;
static volatile float curve_speed, curve_total_mm;
static volatile uint32_t curve_total_ms, curve_ramp_ms;
#if NAV_TRANSLATION_CONTROL_MODE == 1
/* Evaluate the same path used by TIM4, in physical forward/lateral mm. */
static void navigation_plan_position(float elapsed,float *forward,float *lateral)
{
    if(route_path_active) {
        route_path_position_adjusted(&route_path,route_feed_distance(&route_feed,elapsed),
                                    NAV_CURVE_TRACK_OFFSET_MM,forward,lateral);
        *lateral*=NAV_LATERAL_DISTANCE_GAIN;
    } else if(route_curve_active) {
        float distance=curve_total_mm*route_curve_progress_ms(elapsed,curve_total_ms,
                       curve_ramp_ms)/(curve_total_ms-curve_ramp_ms);
        route_curve_position(distance,curve_first_mm,curve_second_mm,curve_radius_mm,
            curve_first_x,curve_first_y,curve_second_x,curve_second_y,forward,lateral);
        *lateral*=NAV_LATERAL_DISTANCE_GAIN;
    } else {
        float progress=route_ramp_ms ?
            route_stop_progress_ms(elapsed,delay_time,route_ramp_ms,route_brake_ms):elapsed;
        *forward=vy*progress/200*2.5f/NAV_FORWARD_DISTANCE_SCALE;
        *lateral=vx*progress/200*2.5f/NAV_LATERAL_DISTANCE_SCALE;
    }
}

/* Preview only the displacement after this tick, never beyond the endpoint. */
static void navigation_preview(float *forward,float *lateral)
{
    float tick_end=fminf(real_time+50,delay_time);
    float preview_end=fminf(real_time+NAV_POSITION_LOOKAHEAD_MS,delay_time);
    float f0,l0,f1,l1;
    navigation_plan_position(tick_end,&f0,&l0);
    navigation_plan_position(preview_end,&f1,&l1);
    *forward=f1-f0;
    *lateral=l1-l0;
}

#endif
/* Translation uses one command type at a time; pure turns always retain
 * the original velocity PID. */
static void navigation_wheel_output(int lateral,int forward,float yaw)
{
#if NAV_TRANSLATION_CONTROL_MODE == 1
    if(stream_active) {
        float pf,pl;
        navigation_preview(&pf,&pl);
        chassis_stream_output(lateral,forward,yaw,real_time,delay_time,pf,pl);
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
PID mypid = {0}; //创建一个PID结构体变量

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
    pid->integral += pid->error * pid->ki;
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
    PID_Init(&mypid, 1.5, 0.001, 2, 7, 180); //初始化PID参数
}

void PID_DIL(int v_x,int v_y,int w,uint32_t time,float target)
{
	vx = v_x;
	vy = v_y;
	omiga = w;
	delay_time = time;
	real_time = 0;
	targetValue = target;
}

static uint32_t translation_imu_sequence,translation_imu_stamp;
static volatile unsigned translation_imu_stale_ticks;
static int translation_heading_valid(void)
{
    uint32_t sequence=imu_angle_sequence();
    if(sequence!=translation_imu_sequence) {
        translation_imu_sequence=sequence;
        translation_imu_stamp=pwm_millis();
    }
    if(sequence==0 || (uint32_t)(pwm_millis()-translation_imu_stamp)>NAV_IMU_STALE_MS ||
       !isfinite(fAngle[2]) || fabsf(fAngle[2])>180.1f) {
        ++translation_imu_stale_ticks;
        mypid.output=0;
        return 0;
    }
    return 1;
}

#if NAV_TRANSLATION_CONTROL_MODE == 1
static int navigation_finish_heading(void)
{
    imu_scan(fAcc,fGyro,fAngle);
    if(!translation_heading_valid()) return 0;
    PID_Calc(&mypid,targetValue,fAngle[2]);
    if(fabsf(mypid.error)<=NAV_ROAD_HEADING_TOLERANCE_DEG) return 1;
    /* Keep the final translation coordinates, adding measured yaw only.
     * This runs in the foreground after TIM4 stops, within the old timeout. */
    chassis_stream_output(0,0,mypid.output,0,50,0,0);
    return 0;
}
#endif

uint8_t PID_move(int v_x,int v_y,int w,uint32_t time,float target,int pid_choose)
{
	/* 先停止上一段运动，全部参数就绪后再启动TIM4，防止残留的
	 * 计数/更新中断把新动作误判为已经完成。 */
	TIM_Cmd(TIM4, DISABLE);
	flag = 0; //运动标志位归零
	/* 原地旋转时将电机加速度减半，平移时保持原来的加速度。 */
	if(v_x == 0 && v_y == 0) change_A(115);
	else change_A(230);
	if(pid_choose == 0){
		mypid.kp = 2;
		mypid.ki = 0.00;
		mypid.kd = 15.0;
	}else if(pid_choose == 1){
		mypid.kp = NAV_HEADING_KP;
		mypid.ki = 0.00;
		mypid.kd = NAV_HEADING_KD;
		mypid.maxOutput = NAV_HEADING_MAX_OUTPUT;
	}else if(pid_choose == 2){
		mypid.kp = 5;
		mypid.ki = 0.00;
		mypid.kd = 5;
	}else if(pid_choose == 3){
		mypid.kp = 2;
		mypid.ki = 0.08;
		mypid.kd = 1.0;
	}else if(pid_choose == 4){
		mypid.kp = 2;
		mypid.ki = 0.07;
		mypid.kd = 0.4;
	}else if(pid_choose == 5){
		/* 180度粗调：限制冲量，使用较强微分提前制动。 */
		mypid.kp = 1.8;
		mypid.ki = 0.00;
		mypid.kd = 10.0;
	}else if(pid_choose == 6){
		/* 180度精调：小积分消除稳态误差。 */
		mypid.kp = 3.0;
		mypid.ki = 0.08;
		mypid.kd = 1.0;
	}
	/* 180度旋转使用独立输出限幅；其他角度保持原来的115。 */
	if(v_x == 0 && v_y == 0)
	{
		if(pid_choose == 5) mypid.maxOutput = 70;
		else if(pid_choose == 6) mypid.maxOutput = 35;
		else mypid.maxOutput = 115;
	}
	if(target > 180){
		target = target -360;
	}else if(target < -180){
		target = target + 360;
	}
#if NAV_TRANSLATION_CONTROL_MODE == 1
    stream_hold_heading=navigation_finish_heading;
    if(v_x!=0 || v_y!=0) chassis_stream_begin();
#endif
	/* Seed derivative from the current heading, not the previous segment. */
    if(pid_choose==1) {
        imu_scan(fAcc,fGyro,fAngle);
        mypid.error=mypid.lastError=isfinite(fAngle[2]) ?
            pid_angle_error(target,fAngle[2],0):0;
        mypid.integral=0;
        translation_imu_sequence=imu_angle_sequence();
        translation_imu_stamp=pwm_millis();
    }
	PID_DIL(v_x,v_y,w,time,target);
    turn_early_finish=(v_x==0 && v_y==0 && w==0 &&
                      (pid_choose==0 || pid_choose==3 || pid_choose==5 || pid_choose==6));
    turn_settle.sequence=imu_angle_sequence();
    turn_settle.valid=turn_settle.samples=0;
	TIM_SetCounter(TIM4, 0);
	TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
	TIM_Cmd(TIM4, ENABLE); // 参数和完成标志就绪后再开始本次动作
    if (pid_overlap_work != 0)
    {
        void (*work)(void) = pid_overlap_work;
        pid_overlap_work = 0;
        work();
    }
	while(flag == 0){
        if(pid_arrival_work && delay_time>=real_time &&
           delay_time-real_time<=pid_arrival_lead_ms) {
            void (*work)(void)=pid_arrival_work;
            pid_arrival_work=0;
            work(); /* Foreground only: never send serial/servo work in TIM4. */
        }
    }
	TIM_Cmd(TIM4, DISABLE);
	TIM_ClearITPendingBit(TIM4,TIM_IT_Update);
#if NAV_TRANSLATION_CONTROL_MODE == 1
    chassis_stream_finish();
    if(v_x!=0 || v_y!=0) car_move(0,0,0);
#endif
	flag = 0;
	turn_early_finish=0;
	mypid.maxOutput = 230;
    /* Keep IMU reception alive between moves. Timer disable is synchronous;
     * clearing UIF replaces the old fixed 100 ms pause. */
	pid_arrival_work=0;
	return 1;
}

void PID_move1(int v_x,int v_y,int w,uint32_t time,int target,int pid_choose)
{
	TIM_Cmd(TIM4, DISABLE);
	flag = 0; //运动标志位归零
	if(pid_choose == 0){
		mypid.kp = 1.5;
		mypid.ki = 0.1;
		mypid.kd = 2;
	}else{
		mypid.kp = 1.5;
		mypid.ki = 0.001;
		mypid.kd = 2.5;
	}
	PID_DIL(v_x,v_y,w,time,target);
	TIM_SetCounter(TIM4, 0);
	TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
	TIM_Cmd(TIM4, ENABLE); // 参数和完成标志就绪后再开始本次动作
}

//定时读取陀螺仪角度数据进行PID计算
void TIM4_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM4, TIM_IT_Update) == SET)
	{
		if(real_time <= delay_time && dianji_move_flag){
            uint32_t angle_sequence=imu_angle_sequence();
			imu_scan(fAcc, fGyro, fAngle);
			feedbackValue = fAngle[2]; //反馈值
            /* Reject invalid/stale translation feedback before it can poison
             * PID state (NaN times even a zero integral gain remains NaN). */
            if((vx==0 && vy==0) || translation_heading_valid())
			    PID_Calc(&mypid, targetValue, feedbackValue);
            if(turn_early_finish && real_time>=150 &&
               angle_sequence==imu_angle_sequence() &&
               turn_settle_update(&turn_settle,angle_sequence,pwm_millis(),
                                  feedbackValue,mypid.error)) {
                car_move(0,0,0); flag=1;
                TIM_ClearITPendingBit(TIM4,TIM_IT_Update);
                return;
            }
			if(feedbackValue == feedbackValue_pre){
				same_time++;
			}
			feedbackValue_pre = fAngle[2];
            if (route_path_active) {
                float x0,y0,x1,y1,x_command,y_command;
                int x_rpm,y_rpm;
                route_path_position_adjusted(&route_path,route_feed_distance(&route_feed,(float)real_time),
                                             NAV_CURVE_TRACK_OFFSET_MM,&x0,&y0);
                route_path_position_adjusted(&route_path,route_feed_distance(&route_feed,(float)real_time+50),
                                             NAV_CURVE_TRACK_OFFSET_MM,&x1,&y1);
                /* Integrate each tick rather than sampling an early tangent.
                 * Carry fractional RPM to avoid systematic short travel. */
                x_command=(x1-x0)*200.0f/50.0f*NAV_FORWARD_DISTANCE_SCALE/2.5f+path_x_round_error;
                y_command=(y1-y0)*NAV_LATERAL_DISTANCE_GAIN*200.0f/50.0f*NAV_LATERAL_DISTANCE_SCALE/2.5f+path_y_round_error;
                x_rpm=(int)roundf(x_command); y_rpm=(int)roundf(y_command);
                path_x_round_error=x_command-(float)x_rpm;
                path_y_round_error=y_command-(float)y_rpm;
                navigation_wheel_output(y_rpm,x_rpm,mypid.output);
            } else if (route_curve_active) {
                float tx, ty;
                float scale = route_curve_speed_scale((float)real_time,
                    (float)curve_total_ms, (float)curve_ramp_ms);
                float progress = route_curve_progress_ms((float)real_time,
                    (float)curve_total_ms, (float)curve_ramp_ms);
                float effective_ms = (float)(curve_total_ms - curve_ramp_ms);
                float s = curve_total_mm * progress / effective_ms;
                route_curve_tangent(s,curve_first_mm,curve_second_mm,
                    curve_radius_mm,curve_first_x,curve_first_y,
                    curve_second_x,curve_second_y,&tx,&ty);
                /* Match the shared single-axis distance scales.
                 * car_move's first axis is lateral, second is forward. */
                navigation_wheel_output((int)(ty * curve_speed * NAV_LATERAL_DISTANCE_GAIN * NAV_LATERAL_DISTANCE_SCALE / 2.5f * scale),
                         (int)(tx * curve_speed * NAV_FORWARD_DISTANCE_SCALE / 2.5f * scale),
                         mypid.output);
            } else if (route_ramp_ms != 0) {
                /* Average the integrated ramp over this 50 ms tick, including
                 * the partial final tick. Carry rounding instead of losing
                 * fractional RPM on every update. */
                float before=route_stop_progress_ms((float)real_time,(float)delay_time,(float)route_ramp_ms,(float)route_brake_ms);
                float after=route_stop_progress_ms((float)real_time+50,(float)delay_time,(float)route_ramp_ms,(float)route_brake_ms);
                float scale=(after-before)/50.0f;
                float x_command=vx*scale+path_x_round_error;
                float y_command=vy*scale+path_y_round_error;
                int x_rpm=(int)roundf(x_command), y_rpm=(int)roundf(y_command);
                path_x_round_error=x_command-x_rpm;
                path_y_round_error=y_command-y_rpm;
                navigation_wheel_output(x_rpm,y_rpm,mypid.output);
			} else {
#if NAV_TRANSLATION_CONTROL_MODE == 1
                if(stream_active && real_time+50>delay_time) {
                    float remaining=real_time<delay_time ? (float)(delay_time-real_time)/50.0f:0;
                    navigation_wheel_output((int)roundf(vx*remaining),(int)roundf(vy*remaining),mypid.output);
                } else
#endif
                navigation_wheel_output(vx,vy,mypid.output);
            }
			flag = 0;
		}else if(PID_control_flag == 0){
#if NAV_TRANSLATION_CONTROL_MODE == 1
            if(!stream_active)
#endif
			car_move(0,0,0);
			flag =1;
		}
		real_time+=50; //每次加50ms
		circle++;
		TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
	}
}

void PID_set_arrival_work(void (*work)(void),uint32_t lead_ms)
{
    pid_arrival_work=work; pid_arrival_lead_ms=lead_ms;
}

uint8_t PID_car_move_path_with_corner(const RoutePathPoint *points,unsigned count,
                                   float radius,float angle,float speed,unsigned slow_corner,
                                   void (*work)(void),void (*arrival)(void))
{
    uint8_t result;
    unsigned scan=scan_vertex;
    scan_vertex=0;
    if(speed<=0 || !route_path_build(&route_path,points,count,radius)) return 0;
    if(!route_feed_build_scan_braking(&route_feed,&route_path,speed,NAV_CURVE_SPEED,
                             NAV_ROUTE_RAMP_MS,slow_corner,NAV_CENTER_CURVE_SPEED,
                             scan,NAV_QR_SPEED,NAV_ROUTE_BRAKE_MS)) return 0;
    curve_total_mm=route_path.length;
    curve_speed=speed;
    curve_total_ms=(uint32_t)ceilf(route_feed.total_ms);
    path_x_round_error=path_y_round_error=0;
    route_ramp_ms=0; route_path_active=1;
    if(work) pid_overlap_work=work;
    PID_set_arrival_work(arrival,900);
    result=PID_move(1,1,0,curve_total_ms,angle,1);
    route_path_active=0;
    return result;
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
void PID_car_move_distance_with_work(float x,float y,float angel,float speed,
                                     void (*work)(void))
{
    double calibrated_x=x*NAV_FORWARD_DISTANCE_SCALE, calibrated_y=y*NAV_LATERAL_DISTANCE_GAIN*NAV_LATERAL_DISTANCE_SCALE;
    double distance=sqrt(calibrated_x*calibrated_x+calibrated_y*calibrated_y);
    if (distance<0.01f || speed<=0.0f) return;
    /* Keep single-axis calibration while correcting both axes together. */
    change_A(0);
    {
        uint32_t base_ms = (uint32_t)(distance * 80.0 / speed);
        uint32_t total_ms = base_ms;
        /* Add the mean startup/braking duration to preserve distance. */
        if (speed >= 70.0f && base_ms >= 200) {
            route_ramp_ms = base_ms / 2 < NAV_ROUTE_RAMP_MS ? base_ms / 2 : NAV_ROUTE_RAMP_MS;
            route_brake_ms = base_ms / 2 < NAV_ROUTE_BRAKE_MS ? base_ms / 2 : NAV_ROUTE_BRAKE_MS;
            total_ms += (route_ramp_ms+route_brake_ms)/2;
        } else route_ramp_ms = 0;
        path_x_round_error=path_y_round_error=0;
        if(work) pid_overlap_work=work;
        PID_move(calibrated_y * speed / distance,
                 calibrated_x * speed / distance, 0, total_ms, angel, 1);
        route_ramp_ms = 0;
    }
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
    /* A single junction uses the same displacement integration as an entire
     * road leg. Retain the legacy fallback for non-orthogonal callers. */
    points[0].x=points[0].y=0;
    points[1].x=first_x; points[1].y=first_y;
    points[2].x=first_x+second_x; points[2].y=first_y+second_y;
    if(PID_car_move_path_with_work(points,3,radius_mm,angle,speed,work,pid_arrival_work))
        return 1;
    total_mm = route_curve_length(first_mm,second_mm,radius_mm);
    /* The average 2.5 scale is between the two measured axis scales. */
    base_ms = total_mm * 2.5f * 80.0f / speed;
    if (base_ms > 30000.0f) return 0;
    curve_first_mm = first_mm;
    curve_second_mm = second_mm;
    curve_radius_mm = radius_mm;
    curve_first_x = first_x / first_mm;
    curve_first_y = first_y / first_mm;
    curve_second_x = second_x / second_mm;
    curve_second_y = second_y / second_mm;
    curve_speed = speed;
    curve_total_mm = total_mm;
    curve_ramp_ms = base_ms >= 2.0f*NAV_ROUTE_RAMP_MS ? NAV_ROUTE_RAMP_MS : (uint32_t)(base_ms / 2.0f);
    curve_total_ms = (uint32_t)base_ms + curve_ramp_ms;
    route_ramp_ms = 0;
    route_curve_active = 1;
    /* Nonzero placeholders keep PID_move in its translation acceleration mode.
     * TIM4 replaces these constants with the continuously changing tangent. */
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
