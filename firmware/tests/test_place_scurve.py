"""离线检查生产放置曲线，不驱动硬件。"""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[2]
code=r'''#include <assert.h>
#include <math.h>
#include "servo_motion_profile.h"
int main(void){
 float r=ARM_PLACE_RAMP_FRACTION,prev=0,dt=.0005f;
 assert(servo_place_position(0,r)==0 && servo_place_position(1,r)==1);
 for(int i=1;i<=2000;i++){
  float t=i*dt,p=servo_place_position(t,r),v=(p-prev)/dt;
  assert(p>=prev && p<=1.00001f);
  assert(v<=1/(1-r)+.002f);prev=p;
 }
 float e=.001f;
 float points[]={0,r,1-r,1};
 for(int i=0;i<4;i++){
  float t=points[i];
  float a=(servo_place_position(t+e,r)-2*servo_place_position(t,r)+servo_place_position(t-e,r))/(e*e);
  assert(fabsf(a)<.7f);
 }
 for(int degrees=1;degrees<=360;degrees++){
  float duration=servo_place_duration((float)degrees)/1000.0f;
  assert(degrees/(duration*(1-r))<=ARM_PLACE_RATE_DEG_S+.01f);
  assert(1.5f*degrees/(r*(1-r)*duration*duration)<=ARM_PLACE_ACCEL_DEG_S2+.1f);
 }
 assert(ARM_PLACE_RATE_DEG_S==400 && ARM_PLACE_RAMP_FRACTION==.30f && ARM_RETURN_RAMP_FRACTION==.30f);
 return 0;
}'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'test.c').write_text(code)
 subprocess.run(['D:/mingw64/bin/gcc.exe','-std=c99','-I'+str(root/'firmware/app'),'-I'+str(root/'firmware/drivers/board'),str(p/'test.c'),str(root/'firmware/app/robot_parameters.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
print('PASS placement S-curve endpoints, monotonicity, peak velocity and acceleration continuity')
