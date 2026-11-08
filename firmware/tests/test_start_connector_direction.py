"""实际出库路径：倒车坐标须还原为车身位移，跨段不能漏乘或重复乘方向。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import c_function

root = Path(__file__).resolve().parents[2]
pid = (root / 'firmware/drivers/board/pid.c').read_text(encoding='utf8')
main = (root / 'firmware/app/main.c').read_text(encoding='utf8')
harness = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "robot_config.h"
#include "route_path_profile.h"
#include "route_feed_profile.h"
#include "nav_body_geometry.h"
static RoutePathProfile route_path;
static float route_path_fixed_start_mm,nav_heading_target;
static int route_path_face_heading=1,route_path_drive_direction;
static float nav_road_direction(void){return route_path_drive_direction;}
'''
suite = r'''
typedef struct {float x,y;} Point;
static const Point starts[2]=NAV_START_INITIALIZER;
static const Point entries[2]=NAV_START_ENTRY_INITIALIZER;
static void near(float a,float b){assert(fabsf(a-b)<.02f);}
int main(void){
 for(unsigned zone=0;zone<2;zone++){
  float dx=entries[zone].x-starts[zone].x,dy=entries[zone].y-starts[zone].y;
  float x,y,f,l,expected_f,expected_l;
  route_path_drive_direction=zone?1:-1;
  nav_path_axes(dx,dy,0,&x,&y);
  RoutePathPoint points[3]={{0,0},{x,y},{x+800,y}};
  assert(route_path_build_start(&route_path,points,3,150));
  route_path_fixed_start_mm=hypotf(x,y);
  nav_world_to_body(dx,dy,0,NAV_WORLD_X_SIGN,NAV_WORLD_Y_SIGN,&expected_f,&expected_l);
  assert(zone?expected_f>0:expected_f<0);
  assert(expected_l<0);
  navigation_route_step(0,route_path_fixed_start_mm,&f,&l);
  near(f,expected_f);near(l,expected_l);
  /* 同一周期跨过出库边界：斜线剩余量和道路量分别转换，各计一次。 */
  navigation_route_step(route_path_fixed_start_mm-10,route_path_fixed_start_mm+10,&f,&l);
  near(f,expected_f*10/route_path_fixed_start_mm+route_path_drive_direction*10);
  near(l,expected_l*10/route_path_fixed_start_mm);
  for(unsigned tick=20;tick<=25;tick+=5){
   float sf=0,sl=0,end=route_path_fixed_start_mm+200;
   for(float s=0;s<end;s+=tick){navigation_route_step(s,fminf(s+tick,end),&f,&l);sf+=f;sl+=l;}
   near(sf,expected_f+route_path_drive_direction*200);near(sl,expected_l);
  }
 }
 puts("PASS: both actual start connectors, reverse signs, boundary and 20/25 increments");
}
'''
with tempfile.TemporaryDirectory() as directory:
    p=Path(directory); c=p/'start.c'; exe=p/'start.exe'
    c.write_text(harness+c_function(main,'nav_path_axes')+c_function(pid,'navigation_route_step')+suite,encoding='utf8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-I'+str(root/'firmware/app'),'-I'+str(root/'firmware/drivers/board'),str(c),str(root/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
