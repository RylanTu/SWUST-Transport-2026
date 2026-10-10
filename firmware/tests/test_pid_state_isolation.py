"""Switch actual PID_move between translations and turns without hardware."""
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
s=(ROOT/'firmware/drivers/board/pid.c').read_text(encoding='utf-8')
a=s.index('uint8_t PID_move(');b=s.index('void PID_move1(',a)
function=s[a:b]
prefix=r'''
#include <stdint.h>
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "navigation_config.h"
#include "turn_settle.h"
#include "turn_pd.h"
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
static unsigned heading_sample_elapsed_ms,translation_imu_stamp,delay_time,real_time,turn_early_finish;
static TurnSettle turn_settle;
static float turn_finish_tolerance;
static TurnPD rotation_pd;
static uint8_t rotation_pd_active;
static uint32_t rotation_sample_stamp;
static float fAngle[3];
static void (*pid_overlap_work)(void),(*pid_arrival_work)(void);
static unsigned pid_arrival_lead_ms;
static unsigned timer_running,overlap_calls;
static void TIM_Cmd(int timer,int enable) {(void)timer;timer_running=enable;if(enable)flag=1;}
static void restore_while_driving(void) {assert(timer_running);++overlap_calls;}
static void TIM_SetCounter(int timer,int value) {(void)timer;(void)value;}
static void TIM_ClearITPendingBit(int timer,int value) {(void)timer;(void)value;}
static void USART_ITConfig(int port,int bit,int enable) {(void)port;(void)bit;(void)enable;}
static void change_A(int a) {(void)a;}
static void PID_DIL(int x,int y,int w,uint32_t time,float target) {(void)x;(void)y;(void)w;(void)target;delay_time=time;real_time=0;}
static unsigned imu_angle_sequence(void) {return 1;}
static void imu_yaw_sample(float *y,uint32_t *seq,uint32_t *stamp) { *y=fAngle[2]; *seq=1; *stamp=0; }
'''
suite=r'''
int main(void) {
 (void)turn_settle_update;
 mypid.error=90;mypid.lastError=90;mypid.integral=3;mypid.output=60;mypid.maxOutput=95;
 heading_pid.error=70;heading_pid.lastError=-30;heading_pid.integral=8;heading_pid.output=45;
 fAngle[2]=2;
 pid_overlap_work=restore_while_driving;
 assert(PID_move(0,200,0,1000,0,1));
 assert(overlap_calls==1 && pid_overlap_work==0 && timer_running==0);
 assert(motion_pid==&heading_pid);
 assert(heading_pid.kp==NAV_HEADING_KP && heading_pid.kd==NAV_HEADING_KD && heading_pid.maxOutput==NAV_HEADING_MAX_OUTPUT);
 assert(heading_pid.error==-2 && heading_pid.lastError==-2 && !heading_pid.integral && !heading_pid.output);
 assert(mypid.error==90 && mypid.lastError==90 && mypid.integral==3 && mypid.output==60 && mypid.maxOutput==95);
 heading_pid.output=7;heading_pid.integral=8;
 assert(PID_move(0,0,0,2000,90,0));
 assert(motion_pid==&mypid && mypid.kd==NAV_TURN_KD && rotation_pd_active);
 assert(rotation_pd.derivative==0 && rotation_pd.previous_error==mypid.error);
 assert(heading_pid.kp==NAV_HEADING_KP && heading_pid.kd==NAV_HEADING_KD && heading_pid.output==7 && heading_pid.integral==8 && heading_pid.maxOutput==NAV_HEADING_MAX_OUTPUT);
 assert(PID_move(0,0,0,2000,180,5));assert(mypid.kd==NAV_HALF_TURN_KD);
 assert(PID_move(0,0,0,2000,0,3));
 assert(rotation_pd_active && mypid.ki==NAV_TURN_FINAL_KI && mypid.kd==NAV_TURN_FINAL_KD);
 assert(rotation_pd.derivative==0 && mypid.integral==0);
 assert(turn_finish_tolerance==NAV_ROAD_HEADING_TOLERANCE_DEG);
 assert(PID_move(0,0,0,2000,180,6));
 assert(rotation_pd_active && turn_finish_tolerance==NAV_TURN_TOLERANCE_DEG);
 assert(PID_move(0,0,0,650,90,7));
 assert(rotation_pd_active && turn_finish_tolerance==.5f);
 assert(mypid.kp==NAV_HALF_TURN_FINAL_KP && mypid.ki==NAV_TURN_FINAL_KI);
 assert(heading_pid.kp==NAV_HEADING_KP && heading_pid.kd==NAV_HEADING_KD);
 puts("PID isolation: real translation/turn mode switches preserve the other controller's state");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
 c=Path(folder)/'isolate.c';exe=Path(folder)/'isolate.exe';c.write_text(prefix+function+suite,encoding='utf-8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-DNAV_TRANSLATION_CONTROL_MODE=0','-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/board'),str(c),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
