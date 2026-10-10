from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
p=ROOT/'firmware/app/main.c'
if (ROOT/'firmware/app/robot_navigation.c').exists(): p=ROOT/'firmware/app/robot_navigation.c'
s=p.read_text(encoding='utf-8')
a=s.index('/* NAV_TEMP_RAW_DISTANCE_BEGIN */');b=s.index('/* NAV_TEMP_RAW_DISTANCE_END */')
c=s.index('/* NAV_LATERAL_ROUTE_BEGIN */');d=s.index('/* NAV_LATERAL_ROUTE_END */')
helpers=s[a:b]+s[c:d]
harness=r"""
#include <stdint.h>
#include <math.h>
#include <assert.h>
#include <stdio.h>
#include "navigation_config.h"
#include "route_path_profile.h"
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
static void check_curve_offset(const NavLeg *leg,float extra) {
 unsigned reverse,i,pass;
 for(reverse=0;reverse<2;reverse++) {
  float ends[2][2];
  for(pass=0;pass<2;pass++) {
   RoutePathPoint points[9];RoutePathProfile path;
   float direction=reverse ? -1:1,x=0,y=0,t;
   uint8_t lat=nav_raw_lateral_leg(leg,pass ? extra:0);
   points[0].x=points[0].y=0;
   for(i=1;i<leg->count;i++) {
    float dx,dy;nav_travel_delta(leg,i,0,0,lat,pass ? extra:0,&dx,&dy);
    points[i].x=points[i-1].x-direction*NAV_WORLD_Y_SIGN*dy;
    points[i].y=points[i-1].y-direction*NAV_WORLD_X_SIGN*dx;
   }
   assert(route_path_build(&path,points,leg->count,NAV_CURVE_RADIUS_MM));
   for(t=0;t<path.length;t+=.25f) {
    float f,l,step=fminf(.25f,path.length-t);
    route_path_tangent(&path,t+step/2,&f,&l);x+=f*step;y+=l*step;
   }
   assert(fabsf(x-points[leg->count-1].x)<1 && fabsf(y-points[leg->count-1].y)<1);
   ends[pass][0]=x;ends[pass][1]=y;
  }
  assert(fabsf(ends[1][1]-ends[0][1]-(- (reverse ? -1:1)*NAV_WORLD_X_SIGN*extra))<1);
 }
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
  if(ax*bx+ay*by==0) {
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
 check_center_turns();
 NavLeg usual={3,{5,4,1}}, vertical={2,{4,1}}, detour={7,{5,8,7,6,3,0,1}};
 check_curve_offset(&usual,NAV_FIRST_RAW_LATERAL_EXTRA_MM);
 check_curve_offset(&vertical,NAV_TEMP_TO_RAW_LATERAL_EXTRA_MM);
 check_curve_offset(&detour,NAV_TEMP_TO_RAW_LATERAL_EXTRA_MM);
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
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/board'),str(c),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
