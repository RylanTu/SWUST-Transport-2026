"""Compile the real CAN decoder and arm feedback/homing controller."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[2]
harness=r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <setjmp.h>
#include "motor_feedback.h"
static float current_pos,current_pos1;
static uint32_t now;
static MotorFeedback replies[2];
static int mode,stops;
static char fault[40];
static jmp_buf escape;
static struct {int64_t from,target;uint32_t end,home_end;int homing;} motors[2];
enum {S_CPOS=1,S_TPOS,S_FLAG,S_ORG};
static uint32_t pwm_millis(void){return now;}
static void delay_ms1(int ms){if(fault[0])longjmp(escape,1);now+=ms;}
static void OLED_ShowString(int row,int col,char *s){(void)row;(void)col;(void)s;}
static void arm_feedback_fault_report(uint8_t addr,const char *reason){(void)addr;snprintf(fault,sizeof(fault),"%s",reason);}
static void arm_home_progress_report(uint8_t addr,const char *stage){(void)addr;(void)stage;}
static void can_MotorFeedback(uint8_t addr,MotorFeedback *f){*f=replies[addr-5];}
static void car_move(int x,int y,int z){(void)x;(void)y;(void)z;}
static void Emm_V5_Stop_Now(uint8_t addr,bool b){(void)addr;(void)b;++stops;}
static void Emm_V5_En_Control(uint8_t a,bool b,bool c){(void)a;(void)b;(void)c;}
static void Emm_V5_Reset_Clog_Pro(uint8_t a){(void)a;}
static void Emm_V5_Reset_CurPos_To_Zero(uint8_t a){motors[a-5].from=motors[a-5].target=0;motors[a-5].end=now;}
static void Emm_V5_Origin_Modify_Params(uint8_t a,bool save,uint8_t m,uint8_t d,uint16_t v,uint32_t t,uint16_t sv,uint16_t ma,uint16_t ms,bool autoF){
 uint8_t frame[]={0x4C,2,0x6B};assert(!save && m==2 && d==1 && v==30 && ma==1500 && ms==200 && !autoF);(void)t;(void)sv;
 motor_feedback_decode(&replies[a-5],frame,3);
}
static void Emm_V5_Origin_Trigger_Return(uint8_t a,uint8_t m,bool b){assert(m==2 && !b);motors[a-5].homing=1;motors[a-5].home_end=now+200;}
static void value_frame(uint8_t addr,uint8_t op,int64_t value){
 uint32_t v=(uint32_t)(value<0 ? -value:value);
 uint8_t f[]={op,value<0,(uint8_t)(v>>24),(uint8_t)(v>>16),(uint8_t)(v>>8),(uint8_t)v,0x6B};
 assert(motor_feedback_decode(&replies[addr-5],f,7));
}
static void Emm_V5_Read_Sys_Params(uint8_t a,int p){
 int k=a-5;uint8_t frame[]={0,0,0x6B};
 if(mode==1)return; /* Lost CAN replies. */
 if(p==S_ORG){
  frame[0]=0x3B;frame[1]=mode==4 ? 3 : now<motors[k].home_end ? 7:3;
  if(mode==5)frame[1]=11;
  if(mode!=4 && now>=motors[k].home_end && motors[k].homing){motors[k].target=motors[k].from=0;motors[k].homing=0;}
  motor_feedback_decode(&replies[k],frame,3);return;
 }
 if(p==S_CPOS)value_frame(a,0x36,now>=motors[k].end ? motors[k].target:motors[k].from);
 if(p==S_TPOS)value_frame(a,0x33,mode==3 ? 0:motors[k].target);
 if(p==S_FLAG){frame[0]=0x3A;frame[1]=mode==2 ? 13 : mode==6 ? 1 : now>=motors[k].end ? 3:1;motor_feedback_decode(&replies[k],frame,3);}
}
#include "arm_feedback_control.h"
static void reset(void){memset(feedback_axes,0,sizeof(feedback_axes));memset(replies,0,sizeof(replies));memset(motors,0,sizeof(motors));now=0;fault[0]=0;mode=0;stops=0;}
static void command(uint8_t a,unsigned pulses,unsigned duration){
 int k=a-5;arm_motor_command_begin(a,0,pulses,0);
 motors[k].from=motors[k].target;motors[k].target+=(int64_t)((double)pulses*65536/3200+.5);motors[k].end=now+duration;
}
int main(void){
 MotorFeedback f={0};uint8_t negative[]={0x36,1,0xFF,0xFF,0xFF,0xFF,0x6B};uint8_t bad[]={0x36,2,0,0,0,1,0x6B};float mm;
 assert(motor_feedback_decode(&f,negative,7) && f.position==-(int64_t)0xFFFFFFFF);
 assert(!motor_feedback_decode(&f,bad,7) && f.position_seq==1);
 negative[6]=0;assert(!motor_feedback_decode(&f,negative,7));
 reset();motors[0].from=motors[0].target=65536;motors[1].from=motors[1].target=-131072;
 arm_capture_startup_zero();assert(feedback_axes[0].origin==65536 && feedback_axes[1].origin==-131072);
 assert(motors[0].target==65536 && motors[1].target==-131072 && stops==0);
 assert(arm_motor_measured_position(5,&mm) && fabs(mm)<.001);
 arm_lift_verify_startup_zero();
 command(5,800,100);arm_motor_wait(5);
 if(!setjmp(escape)){arm_lift_verify_startup_zero();assert(0);}assert(!strcmp(fault,"ZERO NOT REACHED"));
 reset();command(6,2547,100);mode=6;
 if(!setjmp(escape)){arm_motor_wait(6);assert(0);}assert(!strcmp(fault,"NOT REACHED"));
 reset();command(5,3600,400);command(6,2547,600);
 arm_motor_wait(5);assert(now>=400 && now<600 && feedback_axes[1].pending);
 arm_motor_wait(6);assert(now>=600);assert(arm_motor_measured_position(5,&mm) && fabs(mm-45)<.01);
 reset();command(5,3600,100);mode=1;
 if(!setjmp(escape)){arm_motor_wait(5);assert(0);}assert(!strcmp(fault,"NO CAN REPLY") && stops==2);
 reset();command(5,3600,100);mode=2;
 if(!setjmp(escape)){arm_motor_wait(5);assert(0);}assert(!strcmp(fault,"STALL"));
 reset();command(6,2547,100);mode=3;
 if(!setjmp(escape)){arm_motor_wait(6);assert(0);}assert(!strcmp(fault,"TARGET MISMATCH"));
 reset();arm_home_axes();assert(feedback_axes[0].initialized && feedback_axes[1].initialized && current_pos==0 && current_pos1==0);
 reset();mode=4;
 if(!setjmp(escape)){arm_home_axes();assert(0);}assert(!strcmp(fault,"HOME TIMEOUT")); /* Idle status is not a completion. */
 reset();mode=5;
 if(!setjmp(escape)){arm_home_axes();assert(0);}assert(!strcmp(fault,"HOME FAILED"));
 reset();command(5,1600,500); /* Real lift stays at zero while the model target is 20; gate may start yaw now. */
 arm_motor_yaw_gate();assert(now<500);
 puts("feedback: signed decoding, independent completion, lost CAN, stall, target mismatch, homing success/false idle/failure and actual-position yaw gate");
 return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
 code=Path(d)/'feedback.c';exe=Path(d)/'feedback.exe'
 code.write_text(harness,encoding='utf8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I',str(root/'firmware/drivers/motor'),str(code),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True,timeout=5)
