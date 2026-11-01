"""Exercise real distance entry and position stream without truncating axis RPM."""
from pathlib import Path
import subprocess, tempfile
ROOT=Path(__file__).resolve().parents[2]
fixture=(ROOT/'firmware/tests/chassis_position_stream_test.c').read_text()
fixture=fixture[:fixture.index('int main(void)')].replace('"../app/', '"').replace('"../drivers/board/', '"')
pid=(ROOT/'firmware/drivers/board/pid.c').read_text(encoding='utf-8')
a=pid.index('void PID_car_move_distance_with_work(')
function=pid[a:pid.index('void PID_car_move_distance(',a)]
harness=r'''
static uint32_t route_ramp_ms,route_brake_ms;
static void (*pid_overlap_work)(void);
static float captured_x,captured_y;
static void change_A(int a){assert(a==0);}
static void PID_move(float x,float y,int w,uint32_t ms,float angle,int mode){
 assert(w==0 && angle==0 && mode==1 && !route_ramp_ms);
 captured_x=x;captured_y=y;
 assert(chassis_stream_begin());
 for(unsigned t=0;t<ms;t+=NAV_HEADING_CONTROL_PERIOD_MS)
  chassis_stream_output(x,y,0,t,ms,0,0,0);
}
'''
suite=r'''
int main(void){
 for(int sx=-1;sx<=1;sx+=2)for(int sy=-1;sy<=1;sy+=2)for(int swap=0;swap<2;swap++){
  float x=sx*(swap?100:1),y=sy*(swap?1:100);
  PID_car_move_distance_with_work(x,y,0,25,0);
  assert(captured_x!=0 && captured_y!=0);
  double f=(stream_travel[0]+stream_travel[1])/2/CAR_Y_PULSES_PER_MM;
  double l=(stream_travel[0]-stream_travel[1])/2/CAR_X_PULSES_PER_MM;
  assert(fabs(f-x*NAV_FORWARD_DISTANCE_SCALE/2.5)<.13);
  assert(fabs(l-y*NAV_LATERAL_DISTANCE_SCALE/2.5)<.13);
 }
 assert(chassis_stream_begin());
 chassis_stream_output(0,100,0,0,10,0,0,0);
 assert(fabs(stream_travel[0]/CAR_Y_PULSES_PER_MM-5)<.0001);
 puts("fractional axis RPM: +/-1 mm with +/-100 mm; last 10 ms = 5 mm passed");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
 c=Path(d)/'precision.c'; c.write_text(fixture+harness+function+suite)
 for tick in (25,50):
  exe=Path(d)/'precision.exe'
  subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-Wno-sign-compare',f'-DNAV_HEADING_CONTROL_PERIOD_MS={tick}','-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/board'),str(c),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
  subprocess.run([str(exe)],check=True)

