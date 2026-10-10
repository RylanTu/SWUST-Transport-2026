from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
s=(ROOT/'firmware/drivers/board/pid.c').read_text(encoding='utf-8')
a=s.index('static uint32_t translation_imu_sequence'); b=s.index('\n#if NAV_TRANSLATION_CONTROL_MODE',a)
heading=s[a:b]
a=s.index('void TIM4_IRQHandler(void)'); b=s.index('void PID_set_arrival_work',a)
irq=s[a:b]
a=s.index('void PID_Calc(');b=s.index('void PIDInit(',a)
calculation=s[a:b].replace('{','{\n    ++pid_calls;',1)
prefix=r'''
#include <assert.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include "navigation_config.h"
#include "motion_status.h"
#include "heading_pd.h"
#include "pid_angle_error.h"
#include "route_path_profile.h"
#include "route_curve_profile.h"
#include "route_feed_profile.h"
#include "turn_settle.h"
#include "turn_pd.h"
#define TIM4 0
#define TIM_IT_Update 0
#define SET 1
static int TIM_GetITStatus(int t,int i) { (void)t;(void)i;return SET; }
static void TIM_ClearITPendingBit(int t,int i) { (void)t;(void)i; }
static uint32_t sequence,now;
static uint32_t imu_angle_sequence(void) { return sequence; }
static uint32_t pwm_sample_millis(void) { return now; }
static uint32_t pwm_millis(void) { return now; }
static float fAcc[3],fGyro[3],fAngle[3];
static void imu_yaw_sample(float *y,uint32_t *seq,uint32_t *stamp) {
    static uint32_t last,received;
    if(last!=sequence) {last=sequence;received=now;}
    *y=fAngle[2];*seq=sequence;*stamp=received;
}

static void imu_scan(float*a,float*g,float*f) { (void)a;(void)g;(void)f; }
typedef struct {float kp,ki,kd,error,lastError,integral,maxIntegral,output,maxOutput;} PID;
static PID mypid,heading_pid;
static PID *motion_pid=&heading_pid;
static unsigned pid_calls,stop_calls,move_calls;
void PID_Calc(PID *p,float ref,float feedback);
static float last_yaw;
static void car_move(int x,int y,int w) {assert(x==0 && y==0 && w==0);++stop_calls;}
static void navigation_wheel_output(int x,int y,float w) { last_yaw=w; ++move_calls; (void)x;(void)y; }
static uint32_t real_time,delay_time;
static uint32_t motion_tick_ms=NAV_HEADING_CONTROL_PERIOD_MS;
static int vx,vy,dianji_move_flag=1,flag,PID_control_flag,stream_active;
static float targetValue,feedbackValue,feedbackValue_pre,same_time;
static unsigned circle;
static int turn_early_finish,route_path_active,route_curve_active;
static TurnSettle turn_settle;
static float turn_finish_tolerance=2.0f;
static RoutePathProfile route_path;
static RouteFeedProfile route_feed;
static float path_x_round_error,path_y_round_error;
static uint32_t curve_total_ms,curve_ramp_ms,route_ramp_ms,route_brake_ms;
static float curve_speed,curve_total_mm,curve_first_mm,curve_second_mm,curve_radius_mm;
static float curve_first_x,curve_first_y,curve_second_x,curve_second_y;
'''
suite=r'''
int main(void) {
    heading_pid.kp=NAV_HEADING_KP;heading_pid.kd=NAV_HEADING_KD;
    heading_pid.maxOutput=NAV_HEADING_MAX_OUTPUT;
    vx=100;delay_time=1000;stream_active=1;sequence=1;now=0;
    TIM4_IRQHandler();
    assert(pid_calls==1 && move_calls==1 && real_time==NAV_HEADING_CONTROL_PERIOD_MS && motion_error==MOTION_OK);
    now=50;TIM4_IRQHandler();
    assert(pid_calls==1 && move_calls==2); /* Do not differentiate a repeated angle. */
    sequence=2;now=100;TIM4_IRQHandler();assert(pid_calls==2);
    now=400;unsigned elapsed=real_time;
    TIM4_IRQHandler();
    assert(flag && motion_error==MOTION_IMU_STALE && stop_calls==1);
    assert(real_time==elapsed && move_calls==3);
#if NAV_TRANSLATION_CONTROL_MODE == 1
    assert(!stream_active);
#endif
    /* Turns retain the original tick cadence; translation remains fresh-only. */
    vx=vy=0;motion_tick_ms=50;flag=0;real_time=0;delay_time=1000;motion_error=MOTION_OK;
    motion_pid=&mypid;
    mypid.kp=NAV_TURN_KP;mypid.kd=NAV_TURN_KD;
    mypid.maxOutput=NAV_TURN_MAX_OUTPUT;mypid.error=10;
    heading_pid_sequence=0;sequence=3;now=450;targetValue=10;fAngle[2]=0;
    unsigned before=pid_calls;
    TIM4_IRQHandler();assert(pid_calls==before+1 && last_yaw>0);
    now=500;TIM4_IRQHandler();assert(pid_calls==before+2 && last_yaw>0);
    sequence=4;now=550;fAngle[2]=2;
    TIM4_IRQHandler();assert(pid_calls==before+3);
    if(NAV_TURN_LEGACY_PROFILE) assert(fabsf(last_yaw-(2*8-2*.8f))<.001f);
    assert(heading_pid.error==0 && mypid.error==8); /* No state leakage. */
    targetValue=-90;fAngle[2]=0;mypid.error=-90;
    sequence=5;now=600;TIM4_IRQHandler();assert(last_yaw<0);
    /* Coarse-turn output remains continuous on fresh and repeated frames. */
    rotation_pd_active=1; real_time=0; delay_time=5000;
    for(unsigned half=0;half<2;++half) for(int sign=-1;sign<=1;sign+=2) {
        ++sequence; now+=50; targetValue=sign*140; fAngle[2]=0;
        mypid.kp=half ? NAV_HALF_TURN_KP:NAV_TURN_KP;
        mypid.kd=half ? NAV_HALF_TURN_KD:NAV_TURN_KD;
        mypid.maxOutput=half ? NAV_HALF_TURN_MAX_OUTPUT:NAV_TURN_MAX_OUTPUT;
        mypid.error=sign*140; mypid.integral=0;
        turn_pd_reset(&rotation_pd,mypid.error,now);
        heading_pid_sequence=sequence;
        for(unsigned k=1;k<=12;++k) {
            ++sequence; now+=50; fAngle[2]=sign*10.0f*k;
            unsigned count=pid_calls;
            TIM4_IRQHandler();
            assert(pid_calls==count+1 && sign*last_yaw>0 && fabsf(last_yaw)<=mypid.maxOutput);
            float held=last_yaw; now+=25; count=pid_calls;
            TIM4_IRQHandler(); assert(last_yaw==held && pid_calls==count);
        }
    }
    assert(heading_pid.kp==NAV_HEADING_KP && heading_pid.kd==NAV_HEADING_KD);
    rotation_pd_active=0;
    puts("PID tick: fresh-sample updates; stale heading stops without advancing plan");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
    p=Path(d)/'tick.c';exe=Path(d)/'tick.exe';p.write_text(prefix+calculation+heading+irq+suite)
    for mode,profile in ((0,0),(0,1),(1,0),(1,1)):
        subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-Wno-misleading-indentation','-DNAV_TRANSLATION_CONTROL_MODE='+str(mode),'-DNAV_TURN_LEGACY_PROFILE='+str(profile),'-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/board'),str(p),'-lm','-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)
