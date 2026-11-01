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
suite=r"""
static NavLeg oracle_path;static float oracle_best;static unsigned oracle_goal;static uint32_t oracle_mask;
/* Exhaustive recursion: no memo table, no production visit/evaluate calls. */
static void cuts(unsigned a,float yaw,float sum) {
 if(a+1==oracle_path.count){
  sum+=(nav_plan_angle(yaw,nav_plan_goal_yaw)>.5f)*NAV_PLAN_STATIONARY_TURN_BUDGET_MS;
  if(sum<oracle_best)oracle_best=sum;return;
 }
 for(unsigned b=a+1;b<oracle_path.count;b++)for(unsigned r=0;r<2;r++) {
  NavLeg part;part.count=b-a+1;
  for(unsigned j=a;j<=b;j++)part.nodes[j-a]=oracle_path.nodes[j];
  float first=nav_plan_heading(part.nodes[0],part.nodes[1],r);
  float last=nav_plan_heading(part.nodes[part.count-2],part.nodes[part.count-1],r);
  float t=nav_plan_motion_ms_mode(&part,nav_plan_radius,NAV_ROUTE_SPEED,1,r);
  if(t<1e8f)cuts(b,last,sum+t+(nav_plan_angle(yaw,first)>.5f)*NAV_PLAN_STATIONARY_TURN_BUDGET_MS);
 }
}
static void paths(unsigned seen){
 unsigned n=oracle_path.count,u=oracle_path.nodes[n-1];
 if(u==oracle_goal){cuts(0,nav_plan_start_yaw,0);return;}
 if(n==9)return;
 for(unsigned v=0;v<9;v++)if(!(seen&(1U<<v))&&nav_edge_open(oracle_mask,u,v)) {
  oracle_path.nodes[n]=v;oracle_path.count=n+1;paths(seen|(1U<<v));oracle_path.count=n;
 }
}
int main(void){unsigned checked=0;static const unsigned fs[8]={0,1,2,3,4,2,3,4},ts[8]={1,2,3,4,2,3,4,0};
 for(unsigned roads=1;roads<4096;roads++){
  oracle_mask=roads<<9;
  if(!nav_prepare_mission(2,oracle_mask,1))continue;
  for(unsigned i=2;i<=6;i++){
   NavHeadingChoice choice=nav_heading_choice[i];NavLeg leg=nav_mission.legs[i];
   nav_plan_index=i;nav_plan_radius=(i==3||i==6)?NAV_ROUGH_TO_TEMP_CURVE_RADIUS_MM:NAV_CURVE_RADIUS_MM;
   nav_plan_start_yaw=nav_plan_yaws[fs[i]];nav_plan_goal_yaw=nav_plan_yaws[ts[i]];
   oracle_goal=leg.nodes[leg.count-1];oracle_path.count=1;oracle_path.nodes[0]=leg.nodes[0];
   oracle_best=choice.before_ms;paths(1U<<leg.nodes[0]);
   assert(fabsf(choice.after_ms-oracle_best)<.2f);checked++;
  }
 }
 printf("PASS exact exhaustive partition oracle: %u legs, all nonzero road masks\n",checked);
}
"""
with tempfile.TemporaryDirectory() as d:
 p=Path(d);c=p/'optimal.c';exe=p/'optimal.exe'
 c.write_text(harness+'\n#undef NAV_HEADING_PLANNER_ENABLED\n#define NAV_HEADING_PLANNER_ENABLED 1\n'+graph+suite,encoding='utf8')
 subprocess.run(['gcc','-O2','-std=c99','-Ifirmware/app','-Ifirmware/drivers/board',str(c),'firmware/app/robot_parameters.c','-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
