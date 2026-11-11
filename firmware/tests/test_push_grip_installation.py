"""提取实际标定分支做主机测试；不构建固件、不接硬件。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import c_function

root = Path(__file__).resolve().parents[2]
source = (root/'firmware/app/main.c').read_text(encoding='utf8')
motor = (root/'firmware/drivers/motor/yyb_move.c').read_text(encoding='utf8')
branch = source[source.index("else if(op=='u' && value==0)"):source.index("else if(op=='e' && value==0)")]
code = r'''
#include <stdio.h>
#include <math.h>
#include <assert.h>
#include <string.h>
#define RAW_DEBUG_READY_PUSH_MM 115
static float current_pos=0,current_pos1=50;
static int push_baseline=0,prepared=0,baseline_lift_mm=-1,push_offset_tenths=0;
static int busy=0,push_moves=0,grip_moves=0,grip_busy=0,grip_stuck=0;
static struct {unsigned CCR2;} timer={751};
#define TIM2 (&timer)
static int arm_axes_motion_done(void){return !busy;}
static int yuantai_motion_done(void){return !busy;}
static int zhuashou_motion_done(void){return !grip_busy;}
static void delay_ms1(int n){(void)n;if(!grip_stuck)grip_busy=0;}
static float arm_push_command_position(void){return current_pos;}
static double push_position_execute(float p,int s,int a){assert(s==100 && a==100);current_pos=p;push_moves++;return 0;}
static void zhuashou_start_angle(float t,unsigned ms){assert(ms==600);timer.CCR2=(unsigned)(t/270*2000+500);grip_moves++;grip_busy=1;}
static void zhuashou_hold_current(void){grip_busy=0;}
''' + c_function(motor, 'arm_adopt_push_position') + c_function(motor, 'arm_push_limit_step') + '\nstatic const char *run(char op,int value){const char *status="RANGE";if(0){}\n' + branch + r'''
return status;}
int main(void){
 assert(!strcmp(run('u',0),"PUSH UNSET"));
 assert(!strcmp(run('g',10),"RANGE") && !push_moves);
 assert(!strcmp(run('k',115),"DONE"));
 assert(current_pos==115 && current_pos1==50 && !prepared && !push_moves);
 assert(!strcmp(run('g',10),"DONE") && current_pos==116 && push_moves==1);
 assert(!strcmp(run('u',0),"P1160"));
 assert(!strcmp(run('g',200),"DONE") && current_pos==136 && push_moves==2);
 assert(!strcmp(run('g',-200),"DONE") && current_pos==116 && push_moves==3);
 assert(!strcmp(run('g',201),"RANGE") && push_moves==3);
 assert(!strcmp(run('g',-201),"RANGE") && push_moves==3);
 assert(!strcmp(run('k',190),"DONE"));assert(!strcmp(run('g',200),"DONE") && current_pos==210);
 assert(!strcmp(run('u',0),"P2100"));assert(!strcmp(run('g',-200),"DONE") && current_pos==190);
 {int before=push_moves;assert(arm_push_limit_step(NAN)<0);assert(arm_push_limit_step(INFINITY)<0);
  assert(arm_push_limit_step(211)<0);assert(push_moves==before);}
 busy=1;assert(!strcmp(run('k',0),"RANGE"));assert(!strcmp(run('v',10),"RANGE"));busy=0;
 assert(!strcmp(run('c',0),"W0751A0339"));
 assert(!strcmp(run('v',10),"DONE") && grip_moves==1 && current_pos==190 && current_pos1==50);
 timer.CCR2=2500;assert(!strcmp(run('v',10),"RANGE"));
 timer.CCR2=751;grip_stuck=1;assert(!strcmp(run('v',10),"GRIP TIMEOUT"));assert(!grip_busy);
 puts("PASS: independent push/grip, no cross-axis motion, limits, busy, timeout");
}
'''
with tempfile.TemporaryDirectory(dir=root/'tmp') as folder:
    p=Path(folder)
    (p/'test.c').write_text(code,encoding='utf8')
    subprocess.run(['D:/mingw64/bin/gcc.exe','-std=c99',str(p/'test.c'),'-o',str(p/'test.exe'),'-lm'],check=True)
    subprocess.run([str(p/'test.exe')],check=True)
