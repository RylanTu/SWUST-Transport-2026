"""Switch actual PID_move between translations and turns without hardware."""
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
s=(ROOT/'firmware/drivers/board/pid.c').read_text(encoding='utf-8')
from source_for_tests import c_function, prepare_test_headers
prepare_test_headers()
function=c_function(s,'PID_move')
checkpoint=c_function((ROOT/'firmware/app/main.c').read_text(encoding='utf-8'),'nav_step_checkpoint')
prefix=r'''
#include <stdint.h>
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "robot_config.h"
#include "turn_settle.h"
#include "pid_angle_error.h"
#include "motion_status.h"
#include "heading_pd.h"
#define TIM4 0
#define DISABLE 0
#define ENABLE 1
#define USART2 0
#define USART_IT_RXNE 0
#define TIM_IT_Update 0
typedef struct {float kp,ki,kd,error,lastError,integral,maxIntegral,output,maxOutput;} PID;
static PID mypid,heading_pid;
static PID *motion_pid;
static HeadingPD translation_pd;
static unsigned flag,motion_error,heading_pid_sequence,translation_imu_sequence;
static unsigned translation_imu_stamp,delay_time,real_time,turn_early_finish;
static TurnSettle turn_settle;
static float fAcc[3],fGyro[3],fAngle[3],nav_heading_target;
static void (*pid_overlap_work)(void),(*pid_arrival_work)(void);
static unsigned pid_arrival_lead_ms;
static void TIM_Cmd(int timer,int enable) {(void)timer;if(enable)flag=1;}
static void TIM_SetCounter(int timer,int value) {(void)timer;(void)value;}
static void TIM_ClearITPendingBit(int timer,int value) {(void)timer;(void)value;}
static void USART_ITConfig(int port,int bit,int enable) {(void)port;(void)bit;(void)enable;}
static void change_A(int a) {(void)a;}
static void PID_DIL(float x,float y,int w,uint32_t time,float target) {(void)x;(void)y;(void)w;(void)target;delay_time=time;real_time=0;}
static void imu_scan(float *a,float *g,float *angle) {(void)a;(void)g;(void)angle;}
static unsigned imu_angle_sequence(void) {return 1;}
static unsigned pwm_millis(void) {return 0;}
static unsigned dwell_ms;
/* 原始日志和CAN计数为只读旁路；此夹具不接设备。 */
static float targetValue;
static uint32_t can_motion_failure_count(void){return 0;}
static void motion_raw_poll(void){}
static void motion_raw_control(float a,float b,float c,uint32_t d,uint32_t e,unsigned f,unsigned g,unsigned h){
 (void)a;(void)b;(void)c;(void)d;(void)e;(void)f;(void)g;(void)h;
}
static void delay_ms1(unsigned ms){dwell_ms+=ms;}
'''
prefix+=r'''
#include "turn_pd.h"
static TurnPD rotation_pd;
static unsigned route_path_face_heading,rotation_pd_active,rotation_sample_stamp,heading_sample_elapsed_ms;
static float translation_pd_target,translation_heading_integral,turn_finish_tolerance;
static int stream_active,route_path_active,stream_flow_degraded;
static unsigned translation_imu_stale_ticks,rotation_imu_stale_ticks,translation_imu_recover,rotation_imu_recover,stream_feedback_stale,motion_imu_degraded;
static void motion_transport_report(void){}
static void PID_test_log(const char*s,...){(void)s;}
static unsigned stop_calls,finish_calls,begin_ok=1,finish_ok=1;
static void car_move(int a,int b,int c){assert(a==0 && b==0 && c==0);++stop_calls;}
static void optical_flow_diagnostics(void){}
static void optical_flow_raw_poll(void){}
static void Serial_SendString(const char*s){(void)s;}
static int (*stream_hold_heading)(void);
static int navigation_finish_heading(void){return 1;}
static unsigned chassis_stream_begin(void){stream_active=begin_ok;return begin_ok;}
static unsigned chassis_stream_finish(void){++finish_calls;stream_active=0;return finish_ok;}
static void imu_yaw_sample(float*a,uint32_t*s,uint32_t*t){(void)a;*s=1;*t=0;}
'''
suite=r'''
int main(void) {
 (void)turn_settle_update;
 mypid.error=90;mypid.lastError=90;mypid.integral=3;mypid.output=60;mypid.maxOutput=95;
 heading_pid.error=70;heading_pid.lastError=-30;heading_pid.integral=8;heading_pid.output=45;
 fAngle[2]=2;
 assert(PID_move(0,200,0,1000,0,1));
 assert(finish_calls==1 && stop_calls==0); /* 到位后不能用零速度覆盖位置保持。 */
 nav_step_checkpoint("ROAD END",1);
 assert(stop_calls==0 && dwell_ms==NAV_ROUTE_AUTO_SETTLE_MS);
 assert(motion_pid==&heading_pid);
 assert(heading_pid.kp==NAV_HEADING_KP && heading_pid.kd==NAV_HEADING_KD && heading_pid.maxOutput==NAV_HEADING_MAX_OUTPUT);
 assert(heading_pid.error==-2 && heading_pid.lastError==-2 && !heading_pid.integral && !heading_pid.output);
 assert(mypid.error==90 && mypid.lastError==90 && mypid.integral==3 && mypid.output==60 && mypid.maxOutput==95);
 heading_pid.output=7;heading_pid.integral=8;
 assert(PID_move(0,0,0,2000,90,0));
 assert(motion_pid==&mypid && mypid.kd==NAV_TURN_KD);
 assert(heading_pid.kp==NAV_HEADING_KP && heading_pid.kd==NAV_HEADING_KD && heading_pid.output==7 && heading_pid.integral==8 && heading_pid.maxOutput==NAV_HEADING_MAX_OUTPUT);
 assert(PID_move(0,0,0,2000,180,5));assert(mypid.kd==NAV_HALF_TURN_KD);
 assert(finish_calls==1); /* 原地转向不进入平移收尾。 */
 finish_ok=0;
 assert(!PID_move(0,200,0,1000,0,1));
 assert(stop_calls==1 && motion_error==MOTION_POSITION_TIMEOUT);
 begin_ok=0;
 assert(!PID_move(0,200,0,1000,0,1));
 assert(finish_calls==2 && motion_error==MOTION_POSITION_FEEDBACK);
 puts("PID isolation: real translation/turn mode switches preserve the other controller's state");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
 c=Path(folder)/'isolate.c';exe=Path(folder)/'isolate.exe'
 c.write_text(prefix+function+'\n#undef BASIC_MOTION_ONLY\n#define BASIC_MOTION_ONLY 1\n'+checkpoint+suite,encoding='utf-8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/board'),str(c),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
