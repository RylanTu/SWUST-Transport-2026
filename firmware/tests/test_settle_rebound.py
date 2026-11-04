"""真实收尾控制器：误差增大的反向回摆不得驱动再次加速，无硬件访问。"""
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
source=r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "chassis_position_settle.h"
int main(void) {
 for(int sign=-1;sign<=1;sign+=2)for(unsigned dt=20;dt<=35;dt+=5) {
  ChassisPositionSettle s={0};const uint16_t last[4]={2,2,2,2};uint16_t rpm[4];
  double e[4],v[4];chassis_settle_begin(&s,last);
  for(unsigned k=0;k<10;k++) {
   for(unsigned i=0;i<4;i++) {e[i]=sign*(40.0+10.0*k);v[i]=-sign*700;}
   chassis_settle_feedback_speeds(&s,e,v,15,dt,rpm);
   for(unsigned i=0;i<4;i++)assert(rpm[i]<=last[i]);
   assert(!s.captured);
  }
  /* 制动后反馈确实静止且仍有残差，允许平滑再接近，不能永久锁死。 */
  for(unsigned i=0;i<4;i++)v[i]=0;
  for(unsigned k=0;k<10;k++)chassis_settle_feedback_speeds(&s,e,v,15,dt,rpm);
  assert(rpm[0]>2);
 }
 /* 混合四轮：仅两轮回摆，另两轮朝目标运动；不改变目标或假装停稳。 */
 {
  ChassisPositionSettle s={0};const uint16_t last[4]={14,10,12,8};uint16_t rpm[4];
  double e[4]={-121,20,-96,6},v[4]={720,200,550,500};
  chassis_settle_begin(&s,last);
  chassis_settle_feedback_speeds(&s,e,v,15,35,rpm);
  assert(rpm[0]<14 && rpm[2]<12 && rpm[3]<8 && !s.captured);
 }
 puts("PASS: forward/reverse rebound, 20-35ms, mixed wheels, moving inside window, restart after rest");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
 p=Path(d);(p/'test.c').write_text(source,encoding='utf8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I'+str(ROOT/'firmware/app'),
                 '-I'+str(ROOT/'firmware/drivers/board'),str(p/'test.c'),
                 str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
