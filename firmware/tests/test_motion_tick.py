from source_for_tests import c_function
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
s=(ROOT/'firmware/drivers/board/pid.c').read_text(encoding='utf-8')
a=s.index('static uint32_t translation_imu_sequence'); b=s.index('\n#if NAV_TRANSLATION_CONTROL_MODE',a)
heading=s[a:b]
a=s.index('void TIM4_IRQHandler(void)'); b=s.index('void PID_set_arrival_work',a)
irq=c_function(s,'motion_control_tick')+s[a:b]
a=s.index('void PID_Calc(');b=s.index('void PIDInit(',a)
calculation=s[a:b].replace('{','{\n    ++pid_calls;',1)
prefix=r'''
#define plan_tick_ms motion_tick_ms
static unsigned common_active;
static void navigation_common_step(void) {}

#include <assert.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include "robot_config.h"
#include "motion_status.h"
#include "heading_pd.h"
#include "pid_angle_error.h"
#include "route_path_profile.h"
#include "route_curve_profile.h"
#include "route_feed_profile.h"
#include "turn_settle.h"
#define TIM4 0
static struct {uint32_t CYCCNT;} dwt;
#define DWT (&dwt)
static const uint32_t SystemCoreClock=1000000;
#define TIM_IT_Update 0
#define SET 1
static int TIM_GetITStatus(int t,int i) { (void)t;(void)i;return SET; }
static void TIM_ClearITPendingBit(int t,int i) { (void)t;(void)i; }
static uint32_t sequence,now,sensor_stamp;
static uint32_t imu_angle_sequence(void) { return sequence; }
static uint32_t pwm_millis(void) { return now; }
static float fAcc[3],fGyro[3],fAngle[3];
static void imu_scan(float*a,float*g,float*f) { (void)a;(void)g;(void)f; }
typedef struct {float kp,ki,kd,error,lastError,integral,maxIntegral,output,maxOutput;} PID;
static PID mypid,heading_pid;
static PID *motion_pid=&heading_pid;
static unsigned pid_calls,stop_calls,move_calls;
/* Passive capture stub; the real queue/codec has a separate host test. */
static void motion_raw_control(float t,float y,float u,uint32_t e,uint32_t d,unsigned p,unsigned err,unsigned a)
{(void)t;(void)y;(void)u;(void)e;(void)d;(void)p;(void)err;(void)a;}
void PID_Calc(PID *p,float ref,float feedback);
static float last_yaw,last_x,last_y;
static unsigned fake_cost;
static void car_move(int x,int y,int w) {assert(x==0 && y==0 && w==0);++stop_calls;}
static void navigation_wheel_output(float x,float y,float w) { dwt.CYCCNT+=fake_cost;last_yaw=w;last_x=x;last_y=y; ++move_calls; }
static uint32_t real_time,delay_time;
static int vx,vy,dianji_move_flag=1,flag,PID_control_flag,stream_active;
static float targetValue,feedbackValue,feedbackValue_pre,same_time;
static unsigned circle;
static int turn_early_finish,route_path_active,route_curve_active;
static TurnSettle turn_settle;
static RoutePathProfile route_path;
static RouteFeedProfile route_feed;

static uint32_t curve_total_ms,curve_ramp_ms,route_ramp_ms,route_brake_ms;
static float curve_total_mm,curve_first_mm,curve_second_mm,curve_radius_mm;
static float curve_first_x,curve_first_y,curve_second_x,curve_second_y;
'''
prefix+='\n#include "turn_pd.h"\n#include "route_facing_profile.h"\nstatic unsigned motion_error,motion_tick_ms=50;\nstatic int center_cross_heading,route_path_face_heading,route_path_drive_direction=1;\nstatic float route_path_fixed_start_mm,route_path_fixed_heading,route_yaw_ff_peak,route_yaw_error_peak,turn_finish_tolerance;\nstatic uint32_t pwm_sample_millis(void){return now;}\nstatic void imu_yaw_sample(float *angle,uint32_t *seq,uint32_t *stamp){*angle=fAngle[2];*seq=sequence;*stamp=sensor_stamp;}\n'
suite=r'''
int main(void) {
 heading_pid.kp=NAV_HEADING_KP;heading_pid.kd=NAV_HEADING_KD;heading_pid.maxOutput=NAV_HEADING_MAX_OUTPUT;
 vx=100;delay_time=2000;stream_active=1;sequence=1;now=sensor_stamp=0;
 TIM4_IRQHandler();assert(pid_calls==1 && move_calls==1);
 now=50;TIM4_IRQHandler();assert(pid_calls==1 && move_calls==2);
 sequence=2;now=sensor_stamp=100;TIM4_IRQHandler();assert(pid_calls==2);
 now=1000;unsigned elapsed=real_time;
 TIM4_IRQHandler();assert(!flag && !stop_calls && stream_active && motion_error==MOTION_OK);
 assert(real_time==elapsed+50 && translation_imu_stale_ticks==1 && motion_imu_degraded && last_yaw==0);
 sequence=3;now=sensor_stamp=1050;fAngle[2]=NAN;TIM4_IRQHandler();assert(isfinite(last_yaw) && !stop_calls);
 sequence=4;now=sensor_stamp=1100;fAngle[2]=1;TIM4_IRQHandler();assert(!translation_imu_recover && isfinite(last_yaw));
 vx=vy=0;rotation_pd_active=1;motion_pid=&mypid;real_time=0;heading_pid_sequence=0;motion_imu_degraded=0;
 mypid.kp=NAV_TURN_KP;mypid.kd=NAV_TURN_KD;mypid.maxOutput=NAV_TURN_MAX_OUTPUT;
 sequence=5;now=sensor_stamp=1200;targetValue=90;fAngle[2]=0;turn_pd_reset(&rotation_pd,90,1200);
 TIM4_IRQHandler();float held=last_yaw;assert(held>0);
 now=2200;TIM4_IRQHandler();assert(last_yaw==held && rotation_imu_stale_ticks==1 && motion_imu_degraded && !stop_calls && !flag);
 sequence=6;now=sensor_stamp=2250;fAngle[2]=NAN;TIM4_IRQHandler();assert(isfinite(last_yaw) && !stop_calls);
 sequence=7;now=sensor_stamp=2300;fAngle[2]=80;TIM4_IRQHandler();assert(!rotation_imu_recover && isfinite(last_yaw));
 /* Replay the observed sub-rpm failure through the production control tick. */
 turn_finish_tolerance=.3f;mypid.kp=2;mypid.kd=0;mypid.ki=0;
 targetValue=0;fAngle[2]=.308f;sequence++;now=sensor_stamp=2350;
 TIM4_IRQHandler();assert(last_yaw==-1);
 fAngle[2]=.297f;sequence++;now=sensor_stamp=2400;
 TIM4_IRQHandler();assert(last_yaw==-1); /* Accepted angle still gets finer control. */
 fAngle[2]=.08f;sequence++;now=sensor_stamp=2425;
 TIM4_IRQHandler();assert(last_yaw==0);
 fAngle[2]=-.324f;sequence++;now=sensor_stamp=2450;
 TIM4_IRQHandler();assert(last_yaw==1);
 assert(turn_motor_command(-.743f,-.308f,.3f)==-1);
 assert(turn_motor_command(-.784f,-.324f,.3f)==-1);
 assert(turn_motor_command(.4f,-.324f,.3f)==0); /* Do not amplify reverse braking. */
 assert(turn_motor_command(0,.324f,.3f)==0);
 assert(turn_motor_command(12.8f,20,.3f)==12);
 assert(turn_motor_command(NAN,.324f,.3f)==0);
 rotation_pd_active=0;
 /* Last 10 ms keeps full velocity; the position stream clips dt exactly once. */
 vx=100;vy=-25;route_ramp_ms=0;route_path_active=route_curve_active=0;
 real_time=100;delay_time=110;now=sensor_stamp=2400;sequence=8;fAngle[2]=0;
 TIM4_IRQHandler();assert(last_x==100 && last_y==-25);
 /* The fallback arc integrates endpoints exactly in all four quadrants. */
 rotation_pd_active=0;motion_pid=&heading_pid;route_curve_active=1;flag=0;
 curve_first_mm=600;curve_second_mm=800;curve_radius_mm=150;
 curve_total_mm=route_curve_length(600,800,150);curve_total_ms=delay_time=2533;curve_ramp_ms=300;
 const unsigned periods[]={20,25,50};
 for(unsigned period=0;period<3;period++) {
 motion_tick_ms=periods[period];
 for(int ax=-1;ax<=1;ax+=2)for(int by=-1;by<=1;by+=2){
  float f=0,l=0;curve_first_x=ax;curve_first_y=0;curve_second_x=0;curve_second_y=by;
  for(unsigned t=0;t<delay_time;t+=motion_tick_ms){
   real_time=t;now=sensor_stamp=t;sequence++;fAngle[2]=0;
   TIM4_IRQHandler();float dt=fminf(motion_tick_ms,delay_time-t);
   f+=last_y*dt/200;l+=last_x*dt/200;
  }
  assert(fabsf(f-ax*600*NAV_FORWARD_DISTANCE_SCALE/2.5f)<.01f);
  assert(fabsf(l-by*800*NAV_LATERAL_DISTANCE_SCALE/2.5f)<.01f);
 }
 }
 route_curve_active=0;real_time=0;motion_tick_ms=20;fake_cost=30000;
 now=sensor_stamp=0;sequence++;TIM4_IRQHandler();
 assert(motion_irq_max_cycles==30000 && motion_irq_overruns==1);
 puts("fallback arc: signed quadrants and 20/25/50 ms fractional tail passed; IRQ overrun counted");
 puts("IMU loss/NaN: warning and continue; no stale PID update; recovery resets derivative");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
    p=Path(d)/'tick.c';exe=Path(d)/'tick.exe';p.write_text(prefix+calculation+heading+c_function(s,'navigation_route_step')+irq+suite)
    for mode in (1,):
        subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-Wno-misleading-indentation','-DNAV_TRANSLATION_CONTROL_MODE='+str(mode),'-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/board'),str(p),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)
