"""共同进度实验内核：纯主机测试，不接设备。参数仅为测试输入。"""
from pathlib import Path
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parents[2]
SOURCE=r'''
#include <assert.h>
#include <stdio.h>
#include "chassis_progress.h"
int main(void) {
 for(unsigned tick=20;tick<=25;tick+=5) {
  ChassisProgress s;chassis_progress_reset(&s);
  ChassisProgressConfig c={0.5,1,0.5,160,100};
  double e[4]={0},d[4]={1,-1,1,-1},allow[4]={30,30,30,30};
  uint32_t q[4]={1,1,1,1},t[4]={0};unsigned now=0;
  /* 单轮持续落后；只有每80ms的新样本可累计落后时间。 */
  e[1]=-100;
  for(unsigned k=0;k<100;k++) {
   now+=tick;
   if(k%4==0) for(unsigned i=0;i<4;i++){q[i]++;t[i]=now;}
   double before=s.rate;
   chassis_progress_update(&s,&c,now,tick,e,d,allow,q,t,15);
   assert(fabs(s.rate-before)<=tick/1000.0+1e-9);
   chassis_progress_advance(&s,1603,tick);
  }
  assert(s.rate==0.5);
  /* 冻结/过期不继续累计落后，恢复名义速度而非自动停车。 */
  for(unsigned k=0;k<100;k++) {
   now+=tick;chassis_progress_update(&s,&c,now,tick,e,d,allow,q,t,15);
  }
  assert(s.rate==1 && s.persistent_ms[1]==0);
  while(s.progress_ms<1603)chassis_progress_advance(&s,1603,tick);
  assert(s.progress_ms==1603 && chassis_progress_advance(&s,1603,tick)==0);
  /* 无效值与换向方向不明不参与协调。 */
  e[0]=NAN;d[1]=0;
  for(unsigned i=0;i<4;i++){q[i]++;t[i]=now;}
  chassis_progress_update(&s,&c,now,tick,e,d,allow,q,t,15);
  assert(s.rate==1);
 }
 puts("PASS: 20/25ms, signed lag, asynchronous samples, frozen feedback, exact endpoint, invalid data");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
    p=Path(folder);(p/'test.c').write_text(SOURCE,encoding='utf8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',
        '-I'+str(ROOT/'firmware/drivers/board'),str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
    subprocess.run([str(p/'test.exe')],check=True)
