"""收尾限速防回摆保护：执行真实生产头文件，无硬件访问。"""
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
s=r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "chassis_position_settle.h"
#include "wheel_preview.h"
int main(void){
 /* 独立检查时间边界：匀速仍150ms，末段缩短，不能漏掉当前周期或倒退目标时刻。 */
 for(int tick=20;tick<=25;tick+=5)for(int duration=103;duration<=3000;duration+=289){
  float previous=0;
  for(int t=0;t<=duration;t++){
   float end=wheel_preview_end(t,duration,tick,150,1000);
   assert(end>=fminf(t+tick,duration) && end<=duration);
   assert(end>=previous); previous=end;
  }
  assert(wheel_preview_end(duration,duration,tick,150,1000)==duration);
 }
 assert(wheel_preview_end(100,3000,20,150,1000)==250);
 assert(wheel_preview_end(2500,3000,20,150,1000)==2585);
 assert(wheel_preview_end(2997,3000,20,150,1000)==3000);

 for(int sign=-1;sign<=1;sign+=2){
 ChassisPositionSettle s={0}; double e[4],v[4]; uint16_t rpm[4];
 const uint16_t sent[4]={8,8,8,8};
 chassis_settle_begin(&s,sent); /* 接管已发限速，不能从实测回摆速度重新起限速。 */
 for(int i=0;i<4;i++){e[i]=7*sign;v[i]=400*sign;}
 chassis_settle_feedback_speeds(&s,e,v,15,25,rpm);
 assert(!s.captured); assert(rpm[0]>1);
 for(int i=0;i<4;i++)v[i]=NAN;
 chassis_settle_feedback_speeds(&s,e,v,0,25,rpm); assert(!s.captured);
 for(int i=0;i<4;i++)v[i]=0;
 chassis_settle_feedback_speeds(&s,e,v,15,25,rpm);assert(s.captured);
 for(int i=0;i<4;i++)assert(rpm[i]==1);
 }
 puts("PASS moving arrival, command speed handoff, invalid feedback, low-speed capture");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
 p=Path(d);(p/'test.c').write_text(s,encoding='utf8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-I'+str(ROOT/'firmware/app'),'-I'+str(ROOT/'firmware/drivers/board'),str(p/'test.c'),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
