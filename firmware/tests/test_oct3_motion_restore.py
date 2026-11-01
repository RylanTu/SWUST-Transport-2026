"""Check the restored live translation entry, not a copied timing formula."""
from pathlib import Path
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parents[2]
pid=(ROOT/'firmware/drivers/board/pid.c').read_text(encoding='utf-8')
from source_for_tests import read_main
main=read_main(ROOT/'firmware/app/main.c')
assert 'navigation_position_move' not in pid
assert 'NAV_STRAIGHT_CONTROL_MODE' not in main
assert 'nav_start_pending' not in main
assert 'recover_first_task' not in main
assert 'route_brake_ms = base_ms / 2' in pid
assert 'route_ramp_ms = 0;' in pid
assert 'navigation_wheel_output(y_command,x_command,' in pid
assert 'change_A(230)' in pid
start=pid.index('void PID_car_move_distance_with_work(')
function=pid[start:pid.index('void PID_car_move_distance(',start)]
harness=r'''
#include <assert.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include "robot_config.h"
static uint32_t route_ramp_ms=0,route_brake_ms=0;
static void (*pid_overlap_work)(void);
static unsigned calls,expected_ms;
#define NAV_ROUTE_RAMP_MS 300
static void change_A(int a) { assert(a==0); }
static void PID_move(float x,float y,int w,uint32_t ms,float target,int mode) {
    assert((x==200 && y==0)||(y==200 && x==0));
    assert(w==0 && target==0 && mode==1 && ms==expected_ms && route_ramp_ms==300);
    calls++;
}
'''
ramp_start=pid.index('                float before=route_stop_progress_ms',pid.index('} else if (route_ramp_ms != 0)'))
ramp_end=pid.index('\n\t\t\t} else {',ramp_start)
ramp=pid[ramp_start:ramp_end]
harness=harness.replace('#include <stdio.h>', '#include <stdio.h>\n#include "route_curve_profile.h"')
harness+=r'''
static unsigned real_time,delay_time,motion_tick_ms=50;
static int vx,vy;
typedef struct {int output;} PID;
static PID mypid;
static float x_sum,y_sum;
static void navigation_wheel_output(float x,float y,int w) { float dt=fminf(motion_tick_ms,fmaxf(0,(float)delay_time-real_time));x_sum+=x*dt;y_sum+=y*dt;assert(w==0); }
static void ramp_tick(void) {
    PID *pid=&mypid;
'''+ramp+'\n}\n'
tail=r'''
int main(void) {
    expected_ms=(unsigned)(800*NAV_FORWARD_DISTANCE_SCALE*80/200);
    expected_ms+=(300+expected_ms/2)/2;PID_car_move_distance_with_work(800,0,0,200,0);
    expected_ms=(unsigned)(800*NAV_LATERAL_DISTANCE_SCALE*80/200);
    expected_ms+=(300+(expected_ms/2<NAV_ROUTE_BRAKE_MS?expected_ms/2:NAV_ROUTE_BRAKE_MS))/2;PID_car_move_distance_with_work(0,800,0,200,0);
    assert(calls==2 && !route_ramp_ms);
    /* Live ISR ramp code: reverse and diagonal commands, short final ticks. */
    for(motion_tick_ms=25;motion_tick_ms<=50;motion_tick_ms+=25)
    for(unsigned base=200;base<1700;base+=37) {
        route_ramp_ms=base/2<300?base/2:300;
        route_brake_ms=base/2<NAV_ROUTE_BRAKE_MS?base/2:NAV_ROUTE_BRAKE_MS;
        delay_time=base+(route_ramp_ms+route_brake_ms)/2;
        vx=-173;vy=111;x_sum=y_sum=0;
        for(real_time=0;real_time<=delay_time;real_time+=motion_tick_ms) ramp_tick();
        assert(fabsf(x_sum-vx*(float)base)<=25.1f+fabsf((float)vx)*.5f);
        assert(fabsf(y_sum-vy*(float)base)<=25.1f+fabsf((float)vy)*.5f);
    }
    puts("50 ms ramp integration + fractional RPM: preserved integral within half an RPM-tick");
    puts("Motion timing: shared axis coefficients with distance-preserving startup/braking time");
    return 0;
}
'''
with tempfile.TemporaryDirectory() as directory:
    source=Path(directory)/'timing.c';binary=Path(directory)/'timing.exe'
    source.write_text(harness+function+tail,encoding='utf-8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Wno-unused-function','-Werror','-Wno-sign-compare','-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/board'),str(source),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
