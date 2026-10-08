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
#include "navigation_config.h"
#include "pid_angle_error.h"
typedef struct {
 float kp,ki,kd,error,lastError,integral,maxIntegral,output,maxOutput;
} PID;
'''
suite=r'''
int main(void) {
 PID p={0};p.kp=NAV_HEADING_KP;p.kd=NAV_HEADING_KD;
 p.maxOutput=NAV_HEADING_MAX_OUTPUT;p.error=5;
 PID_Calc(&p,0,-4); /* Closing the error: D must brake the P output. */
 assert(p.output>0 && p.output<4*p.kp);
 p.error=4;PID_Calc(&p,0,-5);assert(p.output>5*p.kp);
 p.error=1;PID_Calc(&p,0,.5f);assert(p.output<0);
 p.error=.5f;PID_Calc(&p,-179,179.5f);assert(fabsf(p.error-1.5f)<.001f);
 assert(fabsf(p.output)<p.maxOutput); /* +/-180 wrap is not a 360 degree spike. */
 assert(NAV_TURN_MAX_OUTPUT>115 && NAV_HALF_TURN_MAX_OUTPUT>70);
 puts("heading PD: approaching target brakes, departing target corrects, yaw wrap continuous");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
 c=Path(folder)/'pd.c';exe=Path(folder)/'pd.exe';c.write_text(prefix+function+suite,encoding='utf-8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/board'),str(c),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
