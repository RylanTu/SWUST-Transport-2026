from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
p=ROOT/'firmware/app/main.c'
if (ROOT/'firmware/app/robot_navigation.c').exists():p=ROOT/'firmware/app/robot_navigation.c'
s=p.read_text(encoding='utf-8');a=s.index('void navigate_temp_to_start(const RouteConfig *config)\n{');b=s.index('\n}',a)+2
harness=r'''
#include <stdint.h>
#include <assert.h>
#include <math.h>
#include "navigation_config.h"
typedef struct {int start_zone;} RouteConfig;
typedef struct {int x,y;} Point;
static const Point nav_points[9]=NAV_POINT_INITIALIZER;
static const Point nav_start_points[2]=NAV_START_INITIALIZER;
#define ST_START 0
static int nav_current_node,nav_road_reversed,calls,checks;
static float nav_heading_target,actual_forward,actual_lateral;
static float nav_road_direction(void) {return nav_road_reversed?-1:1;}
static void nav_go(const RouteConfig*c,int station,int node) {(void)c;assert(station==ST_START);nav_current_node=node;}
static void nav_undo_node_trim(void) {}
static void nav_require_motion(void) {checks++;}
static void PID_car_move_distance(float f,float l,float yaw,float speed) {
 actual_forward=f;actual_lateral=l;calls++;assert(yaw==nav_heading_target && speed==NAV_START_SPEED);
}
'''
suite=r'''
int main(void) {
 for(int zone=1;zone<=2;zone++)for(int reverse=0;reverse<=1;reverse++) {
  RouteConfig config={zone};int node=zone==1?2:8;float sign=reverse?-1:1;
  float dx=nav_start_points[zone-1].x-nav_points[node].x;
  float dy=nav_start_points[zone-1].y-nav_points[node].y;
  nav_road_reversed=reverse;nav_heading_target=reverse?-180:0;
  calls=checks=0;navigate_temp_to_start(&config);
  assert(fabsf(actual_forward-(-sign*NAV_WORLD_Y_SIGN*dy)-20)<.001f);
  assert(fabsf(actual_lateral-(-sign*NAV_WORLD_X_SIGN*dx)+10)<.001f);
  assert(calls==1 && checks==1 && !nav_road_reversed);
 }
 return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
 c=Path(d)/'park.c';exe=Path(d)/'park.exe';c.write_text(harness+s[a:b]+suite)
 subprocess.run(['gcc','-DNAV_RATIO_TEST_MODE=0','-std=c99','-Wall','-Wextra','-Werror','-I',str(ROOT/'firmware/app'),str(c),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
print('Parking: both zones and reverse states add body-forward 20, body-left 10 in one entry move')
