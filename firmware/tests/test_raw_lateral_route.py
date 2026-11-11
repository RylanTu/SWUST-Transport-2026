from pathlib import Path
import subprocess,tempfile
from source_for_tests import c_function
ROOT=Path(__file__).resolve().parents[2]
p=ROOT/'firmware/app/main.c'
s=p.read_text(encoding='utf-8')
a=s.index('/* NAV_TEMP_RAW_DISTANCE_BEGIN */');b=s.index('/* NAV_TEMP_RAW_DISTANCE_END */')
c=s.index('/* NAV_LATERAL_ROUTE_BEGIN */');d=s.index('/* NAV_LATERAL_ROUTE_END */')
helpers=s[a:b]+s[c:d]+c_function(s,'nav_raw_lateral_extra')
harness=r"""
#include <stdint.h>
#include <math.h>
#include <assert.h>
#include <stdio.h>
#include "robot_config.h"
#define NAV_POINT_CALIBRATION_MODE 0
typedef enum {ST_START,ST_QR,ST_RAW,ST_ROUGH,ST_TEMP} Station;
typedef struct {int x,y;} NavPoint;
typedef struct {uint8_t count,nodes[9];} NavLeg;
static const NavPoint nav_points[9]=NAV_POINT_INITIALIZER;
static int match_stats;
static void safe_stop(const void *s,const char *why) {(void)s;(void)why;assert(0);}
"""
suite=r"""
static void check(const NavLeg *leg,Station from,float lateral) {
 unsigned i,changed=0;
 float x=0,y=0,nx=0,ny=0;
 uint8_t lon=nav_raw_longitudinal_leg(leg,from,ST_RAW);
 uint8_t lat=nav_raw_lateral_leg(leg,lateral);
 for(i=1;i<leg->count;i++) {
  float dx,dy,bx,by;
  nav_travel_delta(leg,i,lon,nav_raw_longitudinal_extra(from,ST_RAW),lat,lateral,&dx,&dy);
  nav_travel_delta(leg,i,0,0,0,0,&bx,&by);
  x+=dx;y+=dy;nx+=bx;ny+=by;
  if(dx!=bx) {++changed;assert(i==lat && fabsf(dx-bx-lateral)<.001f);}
 }
 assert(changed==1 && fabsf(x-nx-lateral)<.001f && fabsf(y-ny+nav_raw_longitudinal_extra(from,ST_RAW))<.001f);
 assert(nav_raw_lateral_leg(leg,0)==0);
}
static void check_center_turns(void) {
 uint8_t neighbours[4]={1,3,5,7};unsigned i,j;
 for(i=0;i<4;i++) for(j=0;j<4;j++) {
  NavLeg leg={3,{neighbours[i],4,neighbours[j]}};
  float dx,dy,x,y,next_x,next_y,ax,ay,bx,by;
  nav_road_delta(&leg,1,0,0,&ax,&ay);
  nav_road_delta(&leg,2,0,0,&bx,&by);
  nav_travel_delta(&leg,1,0,0,0,0,&dx,&dy);
  nav_travel_delta(&leg,2,0,0,0,0,&next_x,&next_y);
  int right_angle=ax*bx+ay*by==0;
  if(right_angle) {
   float length=sqrtf(ax*ax+ay*ay),ratio=(length-NAV_CENTER_TURN_APPROACH_SHORTEN_MM)/length;
   x=ax*ratio;y=ay*ratio;
   assert(fabsf(dx-x)<.001f && fabsf(dy-y)<.001f);
  } else assert(dx==ax && dy==ay);
  assert(next_x==bx && next_y==by);
 }
 { NavLeg elsewhere={3,{0,1,4}};float dx,dy,bx,by;
   nav_road_delta(&elsewhere,1,0,0,&bx,&by);
   nav_travel_delta(&elsewhere,1,0,0,0,0,&dx,&dy);
   assert(dx==bx && dy==by);
 }
 puts("N5: all right-angle approaches shortened by configured distance, straight/U-turn/next edge unchanged");
}
int main(void) {
 assert(nav_points[1].x==1195 && nav_points[1].y==250);
 assert(nav_points[4].x==1195 && nav_points[7].x==1195);
 assert(nav_raw_lateral_extra(1,ST_QR,ST_RAW,0)==0);
 assert(nav_raw_lateral_extra(2,ST_QR,ST_RAW,0)==0);
 assert(nav_raw_lateral_extra(2,ST_TEMP,ST_RAW,1)==0);
 assert(nav_raw_lateral_extra(2,ST_RAW,ST_ROUGH,1)==0);
 /* 两次中心横移只缩短入站末段，不移动转弯连接点，也不缩短离站段。 */
 NavLeg to_rough={3,{1,4,7}},to_temp={3,{7,6,3}};
 float dx,dy,total=0,total_x=0;
 uint8_t shorten=nav_raw_longitudinal_leg(&to_rough,ST_RAW,ST_ROUGH);
 for(unsigned i=1;i<3;i++){
  nav_travel_delta(&to_rough,i,shorten,nav_raw_longitudinal_extra(ST_RAW,ST_ROUGH),0,0,&dx,&dy);
  total_x+=dx;total+=dy;
 }
 assert(total_x==0); /* N2、N5、N8整列共线，不附加横向动作。 */
 assert(fabsf(total-(1800-NAV_PRETURN_SHORT_STOP_MM))<.001f);
 nav_road_delta(&to_temp,1,0,0,&dx,&dy);assert(dx==-905 && dy==0);
 nav_road_delta(&to_temp,2,0,0,&dx,&dy);assert(dx==0 && dy==-850);
 assert(nav_points[6].y==2050 && nav_points[8].y==2050);
 check_center_turns();
 NavLeg usual={3,{5,4,1}}, vertical={2,{4,1}}, detour={7,{5,8,7,6,3,0,1}};
 check(&usual,ST_QR,-40);check(&vertical,ST_QR,-40);check(&detour,ST_QR,-40);
 check(&usual,ST_TEMP,30);check(&vertical,ST_TEMP,30);check(&detour,ST_TEMP,30);
 assert(nav_raw_lateral_leg(&usual,-40)==1);
 assert(nav_raw_lateral_leg(&vertical,-40)==1);
 assert(nav_raw_lateral_leg(&detour,-40)==6);
 puts("lateral route: exactly once, straight approach or final two-axis move, detours covered");
}
"""
with tempfile.TemporaryDirectory() as directory:
 p=Path(directory);c=p/'test.c';exe=p/'test.exe';c.write_text(harness+helpers+suite)
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I',str(ROOT/'firmware/app'),str(c),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
