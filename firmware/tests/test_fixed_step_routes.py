from build_profile import profile_flags
"""Compile actual mission planner and check obstacle, yaw and execution contracts."""
from pathlib import Path
import subprocess,tempfile
from source_for_tests import read_main,c_function
ROOT=Path(__file__).resolve().parents[2]
s=read_main(ROOT/'firmware/app/main.c')
graph='\n'.join(x for x in s.splitlines() if x.startswith('#define NAV_'))+'\n'
graph+=s[s.index('typedef struct { int16_t x,y; } NavPoint;'):s.index('/* 比赛公共状态声明，')]
graph+=s[s.index('static const NavPoint nav_points'):s.index('/* ROUTE_GRAPH_TEST_END */')]
harness=r'''
#include <stdio.h>
#include <stdint.h>
#include <assert.h>
#include <math.h>
#include "robot_config.h"
'''
execution='\n'.join(c_function(s,n) for n in ('nav_outer_leg_reversed','nav_road_direction','nav_leg_heading'))
execution_prefix=r'''
typedef struct {uint8_t start_zone;uint32_t obstacle_mask;} RouteConfig;
typedef enum {ST_START,ST_QR,ST_RAW,ST_ROUGH,ST_TEMP} Station;
static uint8_t nav_road_reversed;
static float nav_heading_target;
'''
suite=r'''
int main(void){
 assert(NAV_HEADING_PLANNER_ENABLED && BASIC_MOTION_ONLY && !NAV_ROUTE_STEP_TEST);
 for(unsigned zone=1;zone<=2;zone++){
  assert(nav_prepare_mission(zone,0,123));unsigned from=zone==1?2:8;
  for(unsigned i=0;i<8;i++){
   NavLeg *leg=&nav_mission.legs[i];assert(leg->nodes[0]==from);
   for(unsigned j=1;j<leg->count;j++)assert(nav_edge_open(0,leg->nodes[j-1],leg->nodes[j]));
   if(i==2 || i==5){unsigned want[3]={1,4,7};assert(leg->count==3);for(unsigned j=0;j<3;j++)assert(leg->nodes[j]==want[j]);}
   assert(nav_heading_choice[i].facing==0);
   /* 无障碍必须实际进入时间比较，不能只因固定路线分支绕过搜索。 */
   if(i>=2 && i<=6) {
    assert(nav_heading_choice[i].before_ms>0);
    assert(nav_heading_choice[i].after_ms==nav_heading_choice[i].before_ms);
   }
   assert(nav_heading_choice[i].reverse==(i==3 || i==4 || i==6 || (zone==1 && (i==0 || i==7))));
   from=leg->nodes[leg->count-1];
  }
  assert(from==(zone==1?2:8));
  /* 回库第一条道路必须沿暂存区-180度离站，不再原地掉头。 */
  { RouteConfig cfg={zone,0};nav_mission.cursor=7;
    nav_road_reversed=nav_outer_leg_reversed(&cfg,ST_TEMP,ST_START);
    assert(nav_road_reversed==(zone==1));
    assert(fabsf(fabsf(nav_leg_heading(&nav_mission.legs[7],0))-180.0f)<.01f);
  }

  if(zone==1) {
   assert(nav_mission.legs[0].count==2 && nav_mission.legs[0].nodes[0]==2);
   RouteConfig cfg={1,0};nav_mission.cursor=0;
   assert(nav_outer_leg_reversed(&cfg,ST_START,ST_QR));
   nav_mission.cursor=1;assert(!nav_outer_leg_reversed(&cfg,ST_QR,ST_RAW));
  }
  assert(!nav_prepare_mission(zone,NAV_MASK_ALL,124));
 }
 puts("PASS: active planner retains validated two-start routes, compares costs, preserves directions and return");
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);c=p/'planner.c';exe=p/'planner.exe';c.write_text(harness+graph+execution_prefix+execution+suite,encoding='utf8')
 # 正式路线回归独立于当前用户选择的动作标定入口，不修改实际源码模式。
 subprocess.run(['gcc']+profile_flags(d,BASIC_MOTION_ONLY=1,MOTION_CALIBRATION_ACTION=0)+['-O2','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-Wno-misleading-indentation','-I'+str(ROOT/'firmware/app'),'-I'+str(ROOT/'firmware/drivers/board'),str(c),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)

