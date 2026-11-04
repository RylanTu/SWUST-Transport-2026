from build_profile import profile_flags
"""Production connector integration, velocity joins and preview regression."""
from pathlib import Path
import subprocess,tempfile
from source_for_tests import c_function
ROOT=Path(__file__).resolve().parents[2]
pid=(ROOT/'firmware/drivers/board/pid.c').read_text(encoding='utf8')
main=(ROOT/'firmware/app/main.c').read_text(encoding='utf8')
park=c_function(main,'nav_road_axes')+c_function(main,'navigate_temp_to_start')
functions='\n'.join(c_function(pid,n) for n in ('navigation_route_step','navigation_preview'))
harness=r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "robot_config.h"
#include "route_facing_profile.h"
#include "route_curve_profile.h"
static RoutePathProfile route_path;
static RouteFeedProfile route_feed;
static float route_path_fixed_start_mm;
static int route_path_face_heading,route_path_drive_direction=1;
static unsigned real_time,delay_time,route_ramp_ms,route_brake_ms,motion_tick_ms=25;
static int vx,vy,route_path_active,route_curve_active;
static float curve_total_mm,curve_first_mm,curve_second_mm,curve_radius_mm;
static float curve_first_x,curve_first_y,curve_second_x,curve_second_y;
static unsigned curve_total_ms,curve_ramp_ms;
typedef struct {int start_zone;} RouteConfig;
#define ST_START 0
#include "nav_body_geometry.h"
typedef struct {int x,y;} NavPoint;
static const NavPoint nav_points[9]=NAV_POINT_INITIALIZER,nav_start_points[2]=NAV_START_INITIALIZER;
static unsigned nav_current_node;
static float expected_f,expected_l;
static void nav_step_checkpoint(const char*s,unsigned n){(void)s;(void)n;}
static int nav_park_extended,nav_road_reversed,park_calls,joined_park;
static float nav_heading_target;
static void nav_go(const RouteConfig *c,int station,int node){assert(station==ST_START);assert(node==(c->start_zone==1?2:8));nav_park_extended=joined_park;nav_current_node=node;nav_world_to_body(nav_start_points[c->start_zone-1].x-nav_points[node].x,nav_start_points[c->start_zone-1].y-nav_points[node].y,nav_heading_target,NAV_WORLD_X_SIGN,NAV_WORLD_Y_SIGN,&expected_f,&expected_l);}
static void nav_undo_node_trim(void){}
static void nav_require_motion(void){}
static void PID_car_move_distance(float f,float l,float h,float v){assert(fabsf(f-expected_f)<.01f && fabsf(l-expected_l)<.01f && h==nav_heading_target && v==NAV_START_SPEED);park_calls++;}
'''
suite=r'''
static void near(float a,float b){if(fabsf(a-b)>=.05f)fprintf(stderr,"actual=%f expected=%f\n",a,b);assert(fabsf(a-b)<.05f);}
int main(void){
 RoutePathPoint start[4]={{0,0},{125,-125},{1050,-125},{1050,-1050}};
 RoutePathPoint center[3]={{0,0},{925,0},{1850,0}};
 float f,l,total_f=0,total_l=0,split;
 assert(BASIC_MOTION_ONLY==EXPECTED_MOTION_ONLY && !NAV_RATIO_TEST_MODE);
 assert(!FLOW_TEST_MODE && !NAV_DISTANCE_TEST_MODE);
 near(NAV_HEADING_KI,0);near(NAV_CENTER_HEADING_KI,NAV_HEADING_KI);near(NAV_TURN_FINAL_KI,0.03f); /* 仅原地转向末段有微量积分；直行仍为0。 */
 near(ARM_SERVO_RATE_DEG_S,400);
 near(NAV_PARK_STRAIGHT_DISTANCE_MM,0);
 near(NAV_CENTER_TURN_APPROACH_SHORTEN_MM,0);
 near(NAV_START1_FIRST_RAW_LATERAL_EXTRA_MM,0);
 near(NAV_FIRST_RAW_LATERAL_EXTRA_MM,0);
 near(NAV_TEMP_TO_RAW_LATERAL_EXTRA_MM,0);
 near(NAV_RAW_TO_ROUGH_SHORTEN_MM,0);
 near(NAV_LATERAL_DISTANCE_SCALE,2.5f);near(NAV_FORWARD_DISTANCE_SCALE,2.5f);
 near(NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM,0);near(NAV_TEMP_TO_RAW_SHORTEN_MM,0);
 near(CAR_Y_PULSES_PER_MM,3200.0f/(100.0f*3.14159265359f));near(CAR_X_PULSES_PER_MM,CAR_Y_PULSES_PER_MM*1600.0f/1450.0f);
 assert(NAV_GRID_X0==295 && NAV_GRID_X1==1200 && NAV_GRID_X2==2125);
 assert(NAV_GRID_Y0==355 && NAV_GRID_Y1==1200 && NAV_GRID_Y2==2075);
 assert(NAV_OPTICAL_FLOW_MODE==1 && FLOW_UART_BAUD==115200);
 assert(!route_path_build(&route_path,start,4,100));
 assert(route_path_build_start(&route_path,start,4,100));
 route_path_fixed_start_mm=split=sqrtf(125*125+125*125);route_path_face_heading=1;
 navigation_route_step(0,split,&f,&l);near(f,125);near(l,-125);
 navigation_route_step(split-10,split+10,&f,&l);near(f,10/sqrtf(2)+10);near(l,-10/sqrtf(2));
 for(float s=0;s<route_path.length;s+=7.3f){
  navigation_route_step(s,fminf(s+7.3f,route_path.length),&f,&l);total_f+=f;total_l+=l;
 }
 near(total_f,125+2*(925-100)+100*ROUTE_PATH_HALF_PI);near(total_l,-125);
 assert(route_feed_build_scan_corner_soft(&route_feed,&route_path,NAV_ROUTE_SPEED,
  NAV_CURVE_SPEED,NAV_ROUTE_RAMP_MS,1,NAV_CENTER_CURVE_SPEED,2,NAV_QR_SPEED,
  NAV_ROUTE_BRAKE_MS,NAV_CENTER_CURVE_BRAKE_MS,NAV_CENTER_CURVE_RAMP_MS));
 assert(route_feed.parts[1].start>0 && route_feed.parts[1].start<=NAV_CENTER_CURVE_SPEED/200.0f+.001f);
 route_path_active=1;delay_time=(unsigned)ceilf(route_feed.total_ms);
 for(real_time=0;real_time<=delay_time;real_time+=25){
  float ef,el;
  navigation_route_step(route_feed_distance(&route_feed,fminf(real_time+motion_tick_ms,delay_time)),
   route_feed_distance(&route_feed,fminf(real_time+NAV_POSITION_LOOKAHEAD_MS,delay_time)),&ef,&el);
  navigation_preview(&f,&l);near(f,ef);near(l,el);
 }
 route_path_fixed_start_mm=0;route_path_face_heading=0;
 assert(route_path_build(&route_path,center,3,100));
 navigation_route_step(0,1850,&f,&l);near(f,1850);near(l,0);
 assert(route_feed_build_scan_corner_soft(&route_feed,&route_path,160,70,900,1,60,0,100,900,1100,1100));
 near(route_feed.parts[1].start,160/200.0f);
 route_path_face_heading=1;route_path_drive_direction=-1;
 navigation_route_step(0,200,&f,&l);near(f,-200);near(l,0);
 navigation_route_step(200,200,&f,&l);near(f,0);near(l,0);
 for(int zone=1;zone<=2;zone++)for(joined_park=0;joined_park<=1;joined_park++){
  RouteConfig cfg={zone};park_calls=0;nav_road_reversed=1;
  navigate_temp_to_start(&cfg);
  assert(park_calls==1 && nav_road_reversed==0);
 }
 puts("PASS: return fallback, geometry, connector, boundary integration, preview, center speed, reverse");
}
'''
with tempfile.TemporaryDirectory() as temp:
 p=Path(temp);c=p/'merge.c';exe=p/'merge.exe'
 c.write_text(harness+functions+park+suite,encoding='utf8')
 for mode in (0,1):
  subprocess.run(['gcc']+profile_flags(temp)+['-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function',
   f'-DBASIC_MOTION_ONLY={mode}',f'-DEXPECTED_MOTION_ONLY={mode}',
   '-I'+str(ROOT/'firmware/app'),'-I'+str(ROOT/'firmware/drivers/board'),str(c),
   str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
  subprocess.run([str(exe)],check=True)
