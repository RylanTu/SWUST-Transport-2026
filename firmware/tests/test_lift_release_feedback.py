"""Host test of production lift feedback/release gate. No hardware access."""
from pathlib import Path
import subprocess,tempfile
from source_for_tests import c_function
root=Path(__file__).resolve().parents[2]
s=(root/'firmware/drivers/motor/yyb_move.c').read_text(encoding='utf8')
part=s[s.index('uint32_t arm_position_timed_snapshot'):s.index('/* 连续模式退出后')]
h=r'''
#include <stdint.h>
#include <math.h>
#include <assert.h>
#include <stdio.h>
#define DYNAMIC_GRASP_ENCODER_PULSES_PER_REV 3200.0f
#define S_CPOS 10
#define Serial_Printf(...) ((void)0)
#define ABS(x) ((x)>0?(x):-(x))
#define false 0
static uint32_t clock_ms,seq,rx,move_start;
static int mode,issued;
static int32_t physical,from,to;
static float current_pos1;
static uint32_t pwm_sample_millis(void){return clock_ms;}
static void delay_ms1(unsigned ms){clock_ms+=ms;}
static void OLED_ShowString(int a,int b,const char *c){(void)a;(void)b;(void)c;assert(0);}
static double shengjiang_move_delay(float p,uint16_t a,uint16_t v){(void)p;(void)a;(void)v;return 200;}
uint32_t arm_position_timed_snapshot(uint8_t addr,int32_t *p,uint32_t *r){
 assert(addr==5);*p=physical;*r=rx;return seq;
}
static void Emm_V5_Read_Sys_Params(int a,int cmd){
 assert(a==5 && cmd==S_CPOS);
 if(mode==1)return; /* 丢包/序号冻结 */
 if(issued && mode!=2){
  float f=fminf(1,(float)(uint32_t)(clock_ms-move_start)/800.f);
  physical=(int32_t)lroundf(from+(to-from)*f);
 }
 seq++;rx=mode==3?clock_ms-200:clock_ms;
 if(mode==4 && issued)physical=to+10000; /* 突跳，不能作为到位 */
}
static void Emm_V5_Pos_Control(int a,int d,int v,int acc,uint32_t pulses,int abs,int sync){
 assert(a==5);(void)v;(void)acc;(void)abs;(void)sync;
 from=physical;to+=lround((d?-1.:1.)*pulses*65536./3200.);issued=1;move_start=clock_ms;
}
'''
main=r'''
static void reset(int m){
 clock_ms=1000;seq=1;rx=clock_ms;physical=from=to=0;current_pos1=0;
 issued=0;mode=m;lift_reference_state=0;
}
int main(void){
 reset(0);shengjiang_control(45,3000,200);
 delay_ms1(200);assert(physical!=to); /* 旧计时路径此刻即可开爪 */
 assert(!arm_lift_release_ready());assert(clock_ms-move_start<250);
 delay_ms1(800);assert(arm_lift_release_ready());
 assert(abs(physical-to)<820);
 for(int m=1;m<=4;m++){
  reset(m);shengjiang_control(45,3000,200);
  uint32_t before=clock_ms;assert(!arm_lift_release_ready());
  assert(clock_ms-before==10); /* 异常只记录，不延时等到位。 */
 }
 reset(0);current_pos1=38.9f;shengjiang_control(0,3000,240);
 assert(to==-(int32_t)lround(3112.*65536./3200.)); /* 不丢弃0.9mm */
 delay_ms1(800);assert(arm_lift_release_ready());
 shengjiang_control(30,3000,220);delay_ms1(800);assert(arm_lift_release_ready());
 assert(fabs(lift_encoder_target-to)<1);
 reset(0);clock_ms=UINT32_MAX-200;rx=clock_ms;
 shengjiang_control(45,3000,200);delay_ms1(800);assert(arm_lift_release_ready());
 puts("PASS: slow descent, fresh target, missing/stale/frozen/jumped feedback, fractional lift, consecutive moves, clock wrap");
}
'''
with tempfile.TemporaryDirectory() as d:
 c=Path(d)/'gate.c';exe=Path(d)/'gate.exe'
 c.write_text(h+part+c_function(s,'shengjiang_control')+main,encoding='utf8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-include','stdlib.h',str(c),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
