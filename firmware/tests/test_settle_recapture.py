"""执行生产收尾控制：捕获后逸出窗口须恢复接近，无硬件访问。"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SOURCE = r'''
#include <assert.h>
#include <stdio.h>
#include "chassis_position_settle.h"
int main(void) {
 for(int sign=-1;sign<=1;sign+=2) for(unsigned dt=20;dt<=35;dt+=5) {
  ChassisPositionSettle s={0};double e[4]={0},v[4]={0};uint16_t rpm[4];
  chassis_settle_feedback_speeds(&s,e,v,15,dt,rpm);assert(s.captured);
  for(unsigned i=0;i<4;i++)e[i]=sign*8.2;
  chassis_settle_feedback_speeds(&s,e,v,15,dt,rpm);assert(s.captured);
  for(unsigned i=0;i<4;i++)e[i]=sign*24;
  /* 无效速度不是静止，不能依据它解除保持并加速。 */
  chassis_settle_feedback_speeds(&s,e,v,0,dt,rpm);assert(s.captured);
  for(unsigned k=0;k<10;k++)chassis_settle_feedback_speeds(&s,e,v,15,dt,rpm);
  assert(!s.captured && rpm[0]>1);
  for(unsigned i=0;i<4;i++) {e[i]=sign*60;v[i]=-sign*200;}
  for(unsigned k=0;k<10;k++)chassis_settle_feedback_speeds(&s,e,v,15,dt,rpm);
  assert(rpm[0]==1 && !s.captured);
  for(unsigned i=0;i<4;i++) {e[i]=0;v[i]=0;}
  chassis_settle_feedback_speeds(&s,e,v,15,dt,rpm);
  assert(s.captured && rpm[0]==1);
 }
 puts("PASS: capture, hysteresis, invalid feedback, escape/reapproach, rebound, recapture; 20-35ms");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
    p=Path(d)
    (p/'test.c').write_text(SOURCE,encoding='utf8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',
        '-I'+str(ROOT/'firmware/app'),'-I'+str(ROOT/'firmware/drivers/board'),
        str(p/'test.c'),str(ROOT/'firmware/app/robot_parameters.c'),'-lm',
        '-o',str(p/'test.exe')],check=True)
    subprocess.run([str(p/'test.exe')],check=True)
