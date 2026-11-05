"""固定目标稳定限速收尾：编译真实头文件，不连接硬件。"""
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
s=r'''
#include <assert.h>
#include <string.h>
#include "chassis_position_settle.h"
int main(void){
 for(unsigned dt=20;dt<=35;dt+=5) for(int sign=-1;sign<=1;sign+=2){
  ChassisPositionSettle state={0};uint16_t seed[4]={1,1,1,1},rpm[4];
  double e[4]={32,24,16,8},v[4]={100,100,100,100};
  chassis_settle_begin(&state,seed);
  for(unsigned i=0;i<4;i++){e[i]*=sign;v[i]*=sign;}
  for(unsigned k=0;k<20;k++)chassis_settle_stable_speeds(&state,e,v,15,dt,rpm);
  assert(rpm[0]==4 && rpm[1]==3 && rpm[2]==2 && rpm[3]==1);
  /* 回摆/进入位置窗口不能使未停稳的限速反复换档。 */
  for(unsigned k=0;k<20;k++){
   for(unsigned i=0;i<4;i++){e[i]=sign*(k%2?5:10);v[i]=sign*(k%2?50:-50);}
   chassis_settle_stable_speeds(&state,e,v,15,dt,rpm);
   assert(rpm[0]==4 && !state.captured);
  }
  for(unsigned i=0;i<4;i++){e[i]=1;v[i]=0;}
  chassis_settle_stable_speeds(&state,e,v,14,dt,rpm);assert(!state.captured);
  v[0]=NAN;chassis_settle_stable_speeds(&state,e,v,15,dt,rpm);assert(!state.captured);
  v[0]=0;chassis_settle_stable_speeds(&state,e,v,15,dt,rpm);
  assert(state.captured && rpm[0]==1);
  for(unsigned i=0;i<4;i++)e[i]=24;
  chassis_settle_stable_speeds(&state,e,v,15,dt,rpm);assert(!state.captured);
 }
 ChassisPositionSettle state={0};uint16_t seed[4]={100,100,100,100},rpm[4];
 double e[4]={10000,10000,10000,10000},v[4]={100,100,100,100};
 chassis_settle_begin(&state,seed);
 chassis_settle_stable_speeds(&state,e,v,15,20,rpm);
 assert(rpm[0]==96); /* 原240RPM/s制动斜坡，不突然跳到30。 */
 for(unsigned k=0;k<30;k++)chassis_settle_stable_speeds(&state,e,v,15,20,rpm);
 assert(rpm[0]==30);
 /* 原控制保留可切换，仍能执行。 */
 memset(&state,0,sizeof(state));chassis_settle_feedback_speeds(&state,e,v,15,25,rpm);
 return 0;
}'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
 p=Path(d);(p/'t.c').write_text(s)
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I'+str(ROOT/'firmware/app'),'-I'+str(ROOT/'firmware/drivers/board'),str(p/'t.c'),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(p/'t.exe')],check=True)
 subprocess.run([str(p/'t.exe')],check=True)
print('PASS: stable cap, signed rebound, invalid speed, capture/release, 20-35ms, original ramp/max')
