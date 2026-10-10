"""Use the real planner for 20/21 detours, QR joins and reverse returns."""
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
p=ROOT/'firmware/app/main.c'
if (ROOT/'firmware/app/robot_navigation.c').exists():p=ROOT/'firmware/app/robot_navigation.c'
s=p.read_text(encoding='utf-8')
def section(start,end):return s[s.index(start):s.index(end,s.index(start))]
def function(name):
 import re
 match=re.search(r'static [^;{}]+\b'+name+r'\([^;{}]*\)\s*\{',s)
 assert match,name
 a=match.start();i=match.end();depth=1
 while depth:
  if s[i]=='{':depth+=1
  elif s[i]=='}':depth-=1
  i+=1
 return s[a:i]+'\n'
if 'robot_navigation.c'==p.name:
 import re
 header=(ROOT/'firmware/app/robot_internal.h').read_text(encoding='utf-8')
 constants='\n'.join(re.findall(r'#define NAV_(?:NODE_COUNT|EDGE_COUNT|MASK_ALL|LEG_COUNT|INF)[^\n]+',header))
 types=header[header.index('typedef struct { int16_t x,y; } NavPoint;'):header.index('} NavMission;')+len('} NavMission;')]
 graph=constants+'\n'+types+'\n'+section('static const NavPoint nav_points[9]', '/* ROUTE_GRAPH_TEST_END */')
else:
 graph=section('#define NAV_NODE_COUNT','/* ROUTE_GRAPH_TEST_END */')
helpers=section('/* NAV_TEMP_RAW_DISTANCE_BEGIN */','/* NAV_TEMP_RAW_DISTANCE_END */')+section('/* NAV_LATERAL_ROUTE_BEGIN */','/* NAV_LATERAL_ROUTE_END */')
harness=r"""
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include <math.h>
#include "navigation_config.h"
#include "route_path_profile.h"
#define NAV_POINT_CALIBRATION_MODE 0
typedef enum { ST_START,ST_QR,ST_RAW,ST_ROUGH,ST_TEMP } Station;
typedef struct {uint8_t locked,start_zone;uint32_t obstacle_mask;} RouteConfig;
static int match_stats;
static void safe_stop(const void*s,const char*r){(void)s;(void)r;assert(0);}
"""
after_graph=r"""
static const NavPoint nav_node_trims[9]=NAV_TRIM_INITIALIZER;
static const float nav_dock_mm[5]=NAV_DOCK_INITIALIZER;
static uint8_t nav_current_node;
"""
join=function('nav_join_qr_route')
suite=r"""
static void check(const NavLeg*leg,uint8_t zone,Station from,float expected) {
 unsigned pass,i;float end[2][2];
 assert(nav_raw_lateral_extra(zone,from,ST_RAW,from==ST_TEMP ? 1:0)==expected);
 for(pass=0;pass<2;++pass) {
  float extra=pass ? expected:0,direction=1,x=0,y=0,t;
  uint8_t lat=nav_raw_lateral_leg(leg,extra);
  uint8_t lon=nav_raw_longitudinal_leg(leg,from,ST_RAW);
  RoutePathPoint points[9];RoutePathProfile path;points[0].x=points[0].y=0;
  for(i=1;i<leg->count;i++) {
   float dx,dy;nav_travel_delta(leg,i,lon,nav_raw_longitudinal_extra(from,ST_RAW),lat,extra,&dx,&dy);
   points[i].x=points[i-1].x-direction*NAV_WORLD_Y_SIGN*dy;
   points[i].y=points[i-1].y-direction*NAV_WORLD_X_SIGN*dx;
  }
  assert(route_path_build(&path,points,leg->count,NAV_CURVE_RADIUS_MM));
  for(t=0;t<path.length;t+=.25f) {
   float f,l,step=fminf(.25f,path.length-t);route_path_tangent(&path,t+step/2,&f,&l);x+=f*step;y+=l*step;
  }
  assert(fabsf(x-points[leg->count-1].x)<1 && fabsf(y-points[leg->count-1].y)<1);
  end[pass][0]=x;end[pass][1]=y;
 }
 assert(fabsf(end[1][1]-end[0][1]-(1)*expected)<1);
}
int main(void) {
 assert(nav_raw_lateral_extra(1,ST_QR,ST_RAW,1)==0);
 assert(nav_raw_lateral_extra(1,ST_RAW,ST_ROUGH,0)==0);
 assert(NAV_START1_FIRST_RAW_LATERAL_EXTRA_MM==-60);
 unsigned masks[]={0,1UL<<19,1UL<<20,(1UL<<19)|(1UL<<20)},m,zone;
 for(zone=1;zone<=2;zone++) for(m=0;m<4;m++) {
  RouteConfig config={1,zone,masks[m]};NavLeg joined;
  float first=zone==1 ? NAV_START1_FIRST_RAW_LATERAL_EXTRA_MM:0;
  assert(nav_prepare_mission(zone,masks[m],0));nav_current_node=zone==1?2:8;
  assert(nav_raw_longitudinal_extra(ST_QR,ST_RAW)==NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM);
  assert(nav_raw_longitudinal_extra(ST_TEMP,ST_RAW)==-NAV_TEMP_TO_RAW_SHORTEN_MM);
  if(nav_join_qr_route(&config,&joined))check(&joined,zone,ST_START,first);
  else check(&nav_mission.legs[1],zone,ST_QR,first);
  check(&nav_mission.legs[4],zone,ST_TEMP,0);
  if(m==3 && zone==2) {
   assert(nav_mission.legs[0].count==6);
   assert(nav_mission.legs[4].nodes[0]==3 && nav_mission.legs[4].nodes[1]==0 && nav_mission.legs[4].nodes[2]==1);
  }
 }
 puts("Start1 left60: all 20/21 obstacle combinations, joined curves, start2 and second visits checked");
}
"""
with tempfile.TemporaryDirectory() as d:
 c=Path(d)/'obstacles.c';exe=Path(d)/'obstacles.exe'
 c.write_text(harness+graph+after_graph+helpers+function('nav_raw_lateral_extra')+join+suite,encoding='utf-8')
 subprocess.run(['gcc','-std=c99','-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/board'),str(c),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
