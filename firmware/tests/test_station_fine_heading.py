"""离线执行生产细定角函数；不连接设备，不生成STM32固件。"""
from pathlib import Path
import subprocess,tempfile
from source_for_tests import c_function
root=Path(__file__).resolve().parents[2]
s=(root/'firmware/app/main.c').read_text(encoding='utf8')
code=r'''#include <assert.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#define NAV_TURN_CONTROL_DEADBAND_DEG .1f
#define Serial_Printf(...) ((void)0)
static float fAcc[3],fGyro[3],fAngle[3],nav_heading_target;
static struct {float error,lastError,integral;} mypid;
static uint32_t nav_station_motion_ms;
static int calls,degraded,ready=1;
static void imu_scan(float*a,float*g,float*y){(void)a;(void)g;(void)y;}
static uint32_t pwm_millis(void){return 1234;}
static int PID_motion_feedback_degraded(void){return degraded;}
static int station_heading_ready(void){return ready;}
static void PID_move(int x,int y,int w,int ms,float target,int mode){
 assert(x==0 && y==0 && w==0 && ms==650 && mode==7);
 assert(mypid.integral==0 && mypid.error==mypid.lastError);
 ++calls;fAngle[2]=target;
}
'''+c_function(s,'station_heading_error')+c_function(s,'nav_station_fine_heading')+r'''
int main(void){
 nav_heading_target=-90;fAngle[2]=-89.95f;
 assert(nav_station_fine_heading()==0 && calls==0);
 fAngle[2]=-89;mypid.integral=12;mypid.lastError=100;
 assert(nav_station_fine_heading()==1 && calls==1 && nav_station_motion_ms==1234);
 nav_heading_target=-180;fAngle[2]=180;assert(nav_station_fine_heading()==0);
 fAngle[2]=NAN;assert(nav_station_fine_heading()==-1 && calls==1);
 fAngle[2]=0;assert(nav_station_fine_heading()==-1 && calls==1);
 fAngle[2]=-179;degraded=1;assert(nav_station_fine_heading()==-1);
 degraded=0;ready=0;fAngle[2]=-179;assert(nav_station_fine_heading()==-1);
 puts("PASS: fine yaw uses fixed IMU target, bounded mode7, resets PID, wrap, invalid/stale failure");
}
'''
with tempfile.TemporaryDirectory(dir=root/'tmp') as folder:
 p=Path(folder);(p/'test.c').write_text(code,encoding='utf8')
 subprocess.run(['D:/mingw64/bin/gcc.exe','-std=c99','-Wall','-Wextra','-Werror',str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
