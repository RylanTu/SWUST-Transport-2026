"""Check the production PID's damping/sign around heading wrap and target."""
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
s=(ROOT/'firmware/drivers/board/pid.c').read_text(encoding='utf-8')
a=s.index('void PID_Calc(');b=s.index('void PIDInit(',a)
function=s[a:b]
prefix=r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "robot_config.h"
#include "pid_angle_error.h"
typedef struct {
 float kp,ki,kd,error,lastError,integral,maxIntegral,output,maxOutput;
} PID;
'''
suite=r'''
int main(void) {
 assert(NAV_HEADING_KI==0.0f && NAV_CENTER_HEADING_KI==NAV_HEADING_KI && NAV_TURN_FINAL_KI>0 && NAV_STATION_LINE_KI==0);
 PID p={0};p.integral=6;PID_Calc(&p,0,0);assert(p.integral==0 && p.output==0);p.kp=NAV_HEADING_KP;p.kd=NAV_HEADING_KD;
 p.maxOutput=NAV_HEADING_MAX_OUTPUT;p.error=5;
 PID_Calc(&p,0,-4); /* Closing the error: D must brake the P output. */
 assert(p.output>0 && p.output<4*p.kp);
 p.error=4;PID_Calc(&p,0,-5);assert(p.output>5*p.kp);
 p.error=1;PID_Calc(&p,0,.5f);assert(p.output<0);
 p.error=.5f;PID_Calc(&p,-179,179.5f);assert(fabsf(p.error-1.5f)<.001f);
 assert(fabsf(p.output)<p.maxOutput); /* +/-180 wrap is not a 360 degree spike. */
 assert(NAV_TURN_MAX_OUTPUT>115 && NAV_HALF_TURN_MAX_OUTPUT>70);
 p.ki=NAV_TURN_FINAL_KI;p.maxIntegral=2;p.integral=0;p.error=1;
 for(int i=0;i<1000;i++)PID_Calc(&p,0,-1);
 assert(p.integral>0 && p.integral<=2);
 PID_Calc(&p,0,.5f);assert(p.integral<0 && fabsf(p.integral)<.1f);
 PID_Calc(&p,0,.2f);assert(p.integral<0); /* Keep correcting inside acceptance tolerance. */
 PID_Calc(&p,0,.08f);assert(p.integral==0);
 PID_Calc(&p,0,-10);assert(p.integral==0);
 puts("heading PD: approaching target brakes, departing target corrects, yaw wrap continuous");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
 c=Path(folder)/'pd.c';exe=Path(folder)/'pd.exe';c.write_text(prefix+function+suite,encoding='utf-8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/board'),str(c),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
