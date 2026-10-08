from pathlib import Path
import subprocess,tempfile,re
ROOT=Path(__file__).resolve().parents[2]
p=ROOT/'firmware/app/main.c'
if (ROOT/'firmware/app/robot_navigation.c').exists(): p=ROOT/'firmware/app/robot_navigation.c'
s=p.read_text(encoding='utf-8')
def function(name):
 m=list(re.finditer(r'(?:static )?[^;\n]+\b'+name+r'\([^;]*?\)\s*\{',s))[-1]
 start=m.start();cursor=s.index('{',m.start());depth=1;cursor+=1
 while depth:
  depth+=(s[cursor]=='{')-(s[cursor]=='}');cursor+=1
 return s[start:cursor]
helpers=function('nav_road_direction')+function('nav_world_translate')+function('nav_start_diagonal')+function('nav_leave_station')+function('nav_face_arrival')+function('navigate_temp_to_start')
helpers+=s[s.index('/* NAV_TEMP_RAW_DISTANCE_BEGIN */'):s.index('/* NAV_TEMP_RAW_DISTANCE_END */')]
helpers+=s[s.index('/* NAV_LATERAL_ROUTE_BEGIN */'):s.index('/* NAV_LATERAL_ROUTE_END */')]
start=s.rindex('static void nav_go_path(')
a=s.index('        for(k=0;k<leg->count;++k)',start);b=s.index('        if(eligible)',a)
loop=s[a:b]
harness=r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include "navigation_config.h"
#include "route_feed_profile.h"
#define NAV_POINT_CALIBRATION_MODE 0
typedef enum {ST_START,ST_QR,ST_RAW,ST_ROUGH,ST_TEMP} Station;
typedef struct {int x,y;} NavPoint;
typedef struct {uint8_t count,nodes[9];} NavLeg;
static const NavPoint nav_points[9]=NAV_POINT_INITIALIZER;
static const NavPoint nav_node_trims[9]=NAV_TRIM_INITIALIZER;
static const float nav_station_yaw[5]=NAV_STATION_YAW_INITIALIZER;
static const float nav_dock_mm[5]=NAV_DOCK_INITIALIZER;
static Station current_station;
static uint8_t nav_road_reversed;
static float nav_heading_target,nav_camera_x,nav_camera_y;
static unsigned turns,checks,count;
static float commands[8][3];
static int match_stats;
typedef struct {uint8_t start_zone;} RouteConfig;
static const NavPoint nav_start_points[2]=NAV_START_INITIALIZER;
static uint8_t nav_current_node;
static void nav_face_arrival(Station target);
static void nav_go(const RouteConfig *config,Station target,uint8_t node) {
 (void)config;assert(target==ST_START);nav_current_node=node;
 nav_face_arrival(target);current_station=target;
}
static void safe_stop(const void *s,const char *why) {(void)s;(void)why;assert(0);}
static void PID_car_move_distance(float f,float l,float yaw,float speed) {
 (void)speed;assert(count<8);commands[count][0]=f;commands[count][1]=l;commands[count][2]=yaw;count++;
}
static void nav_require_motion(void) {checks++;}
static void nav_turn(float yaw) {turns++;nav_heading_target=yaw;}
static void nav_undo_node_trim(void) {}
"""
make='static void make_points(const NavLeg *leg,RoutePathPoint *points) {\n unsigned k;uint8_t eligible=1;\n uint8_t shorten=nav_raw_longitudinal_leg(leg,ST_TEMP,ST_RAW),lateral_leg=0;\n float longitudinal_extra=nav_raw_longitudinal_extra(ST_TEMP,ST_RAW),lateral_extra=0;\n'+loop+'\n assert(eligible);\n}\n'
suite=r"""
static void path_test(void) {
 NavLeg leg={4,{3,4,1,2}};
 RoutePathPoint normal[9],reverse[9];RoutePathProfile a,b;
 RouteFeedProfile fa,fb;float t;
 nav_road_reversed=0;make_points(&leg,normal);
 nav_road_reversed=1;make_points(&leg,reverse);
 for(unsigned i=0;i<leg.count;i++) {
  assert(normal[i].x==-reverse[i].x && normal[i].y==-reverse[i].y);
 }
 assert(route_path_build(&a,normal,leg.count,NAV_CURVE_RADIUS_MM));
 assert(route_path_build(&b,reverse,leg.count,NAV_CURVE_RADIUS_MM));
 assert(a.length==b.length);
 assert(route_feed_build_scan_corner_soft(&fa,&a,200,100,450,1,NAV_CENTER_CURVE_SPEED,0,130,600,NAV_CENTER_CURVE_BRAKE_MS,NAV_CENTER_CURVE_RAMP_MS));
 assert(route_feed_build_scan_corner_soft(&fb,&b,200,100,450,1,NAV_CENTER_CURVE_SPEED,0,130,600,NAV_CENTER_CURVE_BRAKE_MS,NAV_CENTER_CURVE_RAMP_MS));
 assert(fa.total_ms==fb.total_ms);
 for(t=0;t<fa.total_ms+50;t+=50) {
  float ax,ay,bx,by;
  route_path_position_adjusted(&a,route_feed_distance(&fa,t),20,&ax,&ay);
  route_path_position_adjusted(&b,route_feed_distance(&fb,t),20,&bx,&by);
  assert(fabsf(ax+bx)<.001f && fabsf(ay+by)<.001f);
 }
}
int main(void) {
 current_station=ST_TEMP;nav_heading_target=-179;nav_camera_x=30;nav_camera_y=25;
 nav_leave_station();
 assert(nav_camera_x==0 && nav_camera_y==0 && turns==1);
 assert(nav_road_reversed==NAV_TEMP_REVERSE_DEPARTURE_ENABLED);
 assert(nav_heading_target==(NAV_TEMP_REVERSE_DEPARTURE_ENABLED ? -180:0));
 count=0;nav_world_translate(20,-30,100);
 float direction=NAV_TEMP_REVERSE_DEPARTURE_ENABLED ? -1:1;
 assert(commands[0][0]==0 && commands[0][1]==20*direction);
 assert(commands[1][0]==30*direction && commands[1][1]==0);
 assert(commands[0][2]==nav_heading_target && commands[1][2]==nav_heading_target);
 count=0;nav_start_diagonal(20,-30);
 assert(count==1 && commands[0][0]==30*direction && commands[0][1]==20*direction);
 for(unsigned zone=1;zone<=2;zone++) {
  RouteConfig config={(uint8_t)zone};
  current_station=ST_TEMP;nav_road_reversed=NAV_TEMP_REVERSE_DEPARTURE_ENABLED;
  nav_heading_target=NAV_TEMP_REVERSE_DEPARTURE_ENABLED ? -180:0;
  count=0;unsigned previous_turns=turns;
  navigate_temp_to_start(&config);
  assert(turns==previous_turns && !nav_road_reversed && count==1);
  unsigned node=zone==1 ? 2:8;
  float dx=nav_start_points[zone-1].x-nav_points[node].x;
  float dy=nav_start_points[zone-1].y-nav_points[node].y;
  assert(commands[0][0]==-direction*NAV_WORLD_Y_SIGN*dy);
  assert(commands[0][1]==-direction*NAV_WORLD_X_SIGN*dx);
  assert(commands[0][2]==(NAV_TEMP_REVERSE_DEPARTURE_ENABLED ? -180:0));
 }
 current_station=ST_ROUGH;nav_heading_target=-90;nav_leave_station();
 assert(!nav_road_reversed && nav_heading_target==0);
 path_test();
 puts("temp departure: switch on/off, heading held, both axes reversed, identical world curve/offset/length");
}
"""
with tempfile.TemporaryDirectory() as directory:
 c=Path(directory)/'test.c';exe=Path(directory)/'test.exe';c.write_text(harness+helpers+make+suite)
 for enabled in [0,1]:
  subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Wno-unused-function','-Werror',f'-DNAV_TEMP_REVERSE_DEPARTURE_ENABLED={enabled}','-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/board'),str(c),'-lm','-o',str(exe)],check=True)
  subprocess.run([str(exe)],check=True)
