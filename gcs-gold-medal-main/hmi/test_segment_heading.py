"""Exercise actual segmented navigation with pulse-task and fresh-IMU stubs."""
from pathlib import Path
import subprocess
import tempfile
base = Path(__file__).resolve().parents[1]
source = (base/'yyb_stm32/USER/main.c').read_text(encoding='utf-8')
code = source.split('/* CONTINUOUS_HEADING_BEGIN */')[1].split('/* CONTINUOUS_HEADING_END */')[0]
prefix = r'''
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <setjmp.h>
#define NAV_IMU_STALE_MS 300U
#define NAV_IMU_POLL_MS 20U
#define TIM4 4
#define USART2 2
#define USART_IT_RXNE 1
#define DISABLE 0
#define ENABLE 1
#define NAV_IMU_MAX_TURN 150.0f
#define CHECK(x) do {if(!(x)){printf("FAIL %d\n",__LINE__);exit(1);}} while(0)
static int match_stats, ticks, moves, turns, fault, active, expected_axis, sign, stop_after;
static float nav_yaw_zero, yaw, total, disturbance;
static jmp_buf failed;
static float nav_abs(float x){return fabsf(x);}
static float nav_wrap_yaw(float x){while(x>180)x-=360;while(x< -180)x+=360;return x;}
static void TIM_Cmd(int a,int b){(void)a;(void)b;}
static void USART_ITConfig(int a,int b,int c){(void)a;(void)b;(void)c;}
static void delay_ms1(int ms){ticks+=ms;}
static uint32_t imu_read_yaw(float *raw){*raw=yaw;return fault?0:(uint32_t)(ticks/100);}
static void safe_stop(const int *s,const char *r){(void)s;(void)r;longjmp(failed,1);}
static void change_SNA1(int a,int speed){CHECK(a==120 && speed==120);}
static float nav_heading_output(float error,float rate,float dt,float *i,float limit){(void)rate;(void)dt;(void)i;(void)limit;return error>2?20:(error< -2?-20:0);}
static void nav_turn(float heading){CHECK(!active);turns++;yaw=heading+nav_yaw_zero;}
static void car_move(int x,int y,int w){
 CHECK(!active); active=1; moves++;
 if(x){CHECK(expected_axis==0); CHECK(x*sign<0); total+=(float)x;}
 if(y){CHECK(expected_axis==1); CHECK(y*sign<0); total+=(float)y;}
 if(w && disturbance){yaw += disturbance * 0.02f;}
 active=0;
}
'''
tests = r'''
static void reset(int axis,int direction){
 ticks=moves=turns=fault=active=stop_after=0;total=yaw=nav_yaw_zero=disturbance=0;
 expected_axis=axis;sign=direction;
}
int main(void){
 volatile int axis,d;
 for(axis=0;axis<2;axis++)for(d=-1;d<=1;d+=2){
  reset(axis,d);disturbance=8;
  if(setjmp(failed))return 2;
  nav_move_continuous(d*925.0f,axis,120,120,0);
  CHECK(moves>100 && turns==1 && total*d<0);
  CHECK(fabsf(yaw)<0.001f);
 }
 reset(0,-1);nav_move_continuous(-125,0,120,120,0);CHECK(moves>50 && turns==1 && total>0);
 reset(0,1);nav_move_continuous(0,0,120,120,0);CHECK(moves==0 && ticks==0);
 puts("PASS: continuous 925/125 mm motion, fixed translation direction, IMU yaw mix, final stopped correction");
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='transport-segment-') as folder:
    p=Path(folder)
    (p/'test.c').write_text(prefix+code+tests,encoding='utf-8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-O2',str(p/'test.c'),'-o',str(p/'test.exe')],check=True)
    subprocess.run([str(p/'test.exe')],check=True,timeout=10)
