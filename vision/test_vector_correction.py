"""Check the actual two-axis PID distance implementation without motors."""
from pathlib import Path
import subprocess
import tempfile
import unittest

class VectorCorrectionTests(unittest.TestCase):
    def test_axis_calibration_preserved_for_simultaneous_correction(self):
        source=(Path(__file__).resolve().parents[1]/'firmware/drivers/board/pid.c').read_text(encoding='utf-8')
        start=source.index('void PID_car_move_distance(')
        end=source.index('\n}',start)+2
        code='''#include <math.h>
#include <assert.h>
static double vx,vy,t;static int calls;
void change_A(int a){assert(a==0);}
void PID_move(double x,double y,double z,double duration,double angle,int mode){assert(z==0&&angle==90&&mode==1);vx=x;vy=y;t=duration;calls++;}
'''+source[start:end]+'''
int main(void){
 PID_car_move_distance(30,0,90,25); assert(calls==1&&fabs(vx)<.001&&fabs(vy-25)<.001&&fabs(t-30*2.440*80/25)<.001);
 PID_car_move_distance(0,-40,90,25); assert(calls==2&&fabs(vx+25)<.001&&fabs(vy)<.001&&fabs(t-40*2.590*80/25)<.001);
 PID_car_move_distance(30,-40,90,25); assert(calls==3&&fabs(vx*t+40*2.590*80)<.01&&fabs(vy*t-30*2.440*80)<.01&&fabs(hypot(vx,vy)-25)<.001);
 PID_car_move_distance(0,0,90,25); PID_car_move_distance(10,10,90,0); assert(calls==3);
}
'''
        with tempfile.TemporaryDirectory() as folder:
            c=Path(folder)/'vector.c';exe=Path(folder)/'vector.exe';c.write_text(code)
            subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(c),'-lm','-o',str(exe)],check=True)
            subprocess.run([str(exe)],check=True)

if __name__=='__main__':unittest.main()
