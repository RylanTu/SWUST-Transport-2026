"""Exercise actual segmented navigation with pulse-task and fresh-IMU stubs."""
from pathlib import Path
import subprocess
import tempfile
base = Path(__file__).resolve().parents[1]
source = (base/'yyb_stm32/USER/main.c').read_text(encoding='utf-8')
code = source.split('/* SEGMENT_HEADING_BEGIN */')[1].split('/* SEGMENT_HEADING_END */')[0]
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
static void nav_turn(float heading){CHECK(!active);turns++;yaw=heading+nav_yaw_zero;}
static void move(float distance,int axis,int a,int speed){
 CHECK(axis==expected_axis && a==120 && speed==120);
 CHECK(distance*sign>0 && fabsf(distance)<=80.001f);
 CHECK(fabsf(nav_wrap_yaw(yaw-nav_yaw_zero))<=2.001f);
 active=1;total+=distance;moves++;delay_ms1(1000);yaw+=disturbance;active=0;
 if(stop_after && moves>=stop_after)fault=1;
}
static void car_move1(float x,float y,int a,int speed){CHECK(x==0);move(y,1,a,speed);}
static void car_move2(float x,float y,int a,int speed){CHECK(y==0);move(x,0,a,speed);}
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
  nav_move_segmented(d*925.0f,axis,120,120,0);
  CHECK(moves==12 && turns==12 && fabsf(total-d*925)<0.001f);
  CHECK(fabsf(yaw)<0.001f);
 }
 reset(0,1);nav_move_segmented(125,0,120,120,0);CHECK(moves==2 && turns==0 && total==125);
 reset(0,1);nav_move_segmented(0,0,120,120,0);CHECK(moves==0 && ticks==0);
 reset(0,1);fault=1;
 if(!setjmp(failed)){nav_move_segmented(925,0,120,120,0);return 3;}CHECK(moves==0);
 reset(0,1);stop_after=1;
 if(!setjmp(failed)){nav_move_segmented(925,0,120,120,0);return 4;}CHECK(moves==1);
 reset(0,1);yaw=179;nav_yaw_zero=-179;
 nav_segment_heading(0);CHECK(turns==0);
 yaw=175;nav_segment_heading(0);CHECK(turns==1 && yaw==-179);
 puts("PASS: four directions, 925/125 mm budgets, repeated yaw disturbance, no reverse steps, zero distance, stale IMU, angle wrap");
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='transport-segment-') as folder:
    p=Path(folder)
    (p/'test.c').write_text(prefix+code+tests,encoding='utf-8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-O2',str(p/'test.c'),'-o',str(p/'test.exe')],check=True)
    subprocess.run([str(p/'test.exe')],check=True,timeout=10)
