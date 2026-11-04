"""Check the actual two-axis PID distance implementation without motors."""
from pathlib import Path
import subprocess
import tempfile
import unittest

class VectorCorrectionTests(unittest.TestCase):
    def test_axis_calibration_preserved_for_simultaneous_correction(self):
        source=(Path(__file__).resolve().parents[1]/'firmware/drivers/board/pid.c').read_text(encoding='utf-8')
        start=source.index('void PID_car_move_distance_with_work(')
        end=source.index('void PID_car_move_curve_with_work(',start) if 'void PID_car_move_curve_with_work(' in source else source.index('uint8_t PID_car_move_curve_with_work(',start)
        code='''#include <stdint.h>
#include <math.h>
#include <assert.h>
static double vx,vy,t;static int calls;
static uint32_t route_ramp_ms,route_brake_ms;
#define NAV_ROUTE_BRAKE_MS 100
/* Inject independent axis scales to verify both are used. */
#define NAV_FORWARD_DISTANCE_SCALE 2.440
#define NAV_LATERAL_DISTANCE_SCALE 2.590
static void (*pid_overlap_work)(void);
#define NAV_ROUTE_RAMP_MS 100
void change_A(int a){assert(a==0);}
void PID_move(double x,double y,double z,double duration,double angle,int mode){assert(z==0&&angle==90&&mode==1);vx=x;vy=y;t=duration;calls++;}
'''+source[start:end]+'''
int main(void){
 PID_car_move_distance(30,0,90,25); assert(calls==1&&fabs(vx)<.001&&fabs(vy-25)<.001&&fabs(t-(uint32_t)(30*2.440*80/25))<.001);
 PID_car_move_distance(0,-40,90,25); assert(calls==2&&fabs(vx+25)<.001&&fabs(vy)<.001&&fabs(t-(uint32_t)(40*2.590*80/25))<.001);
 PID_car_move_distance(30,-40,90,25); assert(calls==3&&fabs(vx*t+40*2.590*80)<25&&fabs(vy*t-30*2.440*80)<25&&fabs(hypot(vx,vy)-25)<.001);
 PID_car_move_distance(0,0,90,25); PID_car_move_distance(10,10,90,0); assert(calls==3);
}
'''
        with tempfile.TemporaryDirectory() as folder:
            c=Path(folder)/'vector.c';exe=Path(folder)/'vector.exe';c.write_text(code)
            subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(c),'-lm','-o',str(exe)],check=True)
            subprocess.run([str(exe)],check=True)

if __name__=='__main__':unittest.main()
