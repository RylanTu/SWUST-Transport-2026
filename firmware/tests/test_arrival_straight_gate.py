"""实际提前准备门控：起步后允许弯道/制动重叠；不连接硬件。"""
from pathlib import Path
import subprocess,tempfile
from source_for_tests import c_function
root=Path(__file__).resolve().parents[2]
s=(root/'firmware/drivers/board/pid.c').read_text(encoding='utf8')
code=r'''
#include <assert.h>
#include "route_path_profile.h"
#define NAV_ROUTE_RAMP_MS 1000U
#define NAV_ROUTE_BRAKE_MS 1000U
#define NAV_ARM_ARRIVAL_MOTION_BUDGET_MS 700U
static unsigned arm_body_motion_active=1,arm_body_linear=1;
static unsigned pid_departure_parallel;
static unsigned route_path_active,route_curve_active,real_time=2000,delay_time=4000;
static RoutePathProfile route_path;
static int route_feed;
static float distance,future_distance;
static float route_feed_distance(const int*p,float t){(void)p;(void)t;return t>(float)real_time ? future_distance:distance;}
'''+c_function(s,'PID_arrival_straight_ready')+c_function(s,'PID_arrival_push_ready')+c_function(s,'pid_arm_wait_before_body')+r'''
int main(void){
 RoutePathPoint points[]={{0,0},{1400,0},{1400,1400}};
 assert(route_path_build(&route_path,points,3,150));
 route_path_active=1;real_time=0;future_distance=100;
 assert(!pid_arm_wait_before_body(0,0));
 future_distance=route_path.parts[0].length+1;
 assert(pid_arm_wait_before_body(0,0));
 assert(pid_arm_wait_before_body(1,0));
 assert(pid_arm_wait_before_body(0,1));
 pid_departure_parallel=1;
 assert(!pid_arm_wait_before_body(1,1));
 pid_departure_parallel=0;
 assert(pid_arm_wait_before_body(1,1));
 route_path_active=1;real_time=2000;
 distance=0;future_distance=100;assert(PID_arrival_straight_ready());assert(!PID_arrival_push_ready());
 future_distance=route_path.parts[0].length+1;assert(!PID_arrival_straight_ready());
 float start=route_path.length-route_path.parts[route_path.count-1].length;
 distance=start-.01f;assert(!PID_arrival_straight_ready());
 distance=start;future_distance=route_path.length;assert(PID_arrival_straight_ready());assert(PID_arrival_push_ready());
 route_path_active=0;route_curve_active=1;assert(!PID_arrival_straight_ready());assert(!PID_arrival_push_ready());
 route_curve_active=0;arm_body_linear=0;assert(!PID_arrival_straight_ready());assert(!PID_arrival_push_ready());
 arm_body_linear=1;assert(PID_arrival_straight_ready());
 arm_body_motion_active=0;assert(PID_arrival_straight_ready());
 return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
 c=Path(d)/'test.c';exe=Path(d)/'test.exe';c.write_text(code)
 subprocess.run(['gcc','-I'+str(root/'firmware/drivers/board'),str(c),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
print('PASS arrival gate: straight lookahead, upcoming bend blocked, in-place turn blocked')
