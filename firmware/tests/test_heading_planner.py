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
static unsigned valid,optimized;
static void check(unsigned zone,uint32_t mask){
 static const unsigned goals[8]={5,1,7,3,1,7,3,0};
 static const unsigned station[8]={1,2,3,4,2,3,4,0};
 unsigned from=zone==1?2:8;
 if(!nav_prepare_mission(zone,mask,123)){assert(!nav_mission.valid);return;}
 valid++;
 assert(nav_mission.sequence==123 && nav_mission.cursor==0);
 for(unsigned i=0;i<8;i++){
  NavLeg *leg=&nav_mission.legs[i];NavHeadingChoice *c=&nav_heading_choice[i];
  uint16_t seen=0;
  assert(leg->count>=2 && leg->count<=9 && leg->nodes[0]==from);
  assert(leg->nodes[leg->count-1]==(i==7?(zone==1?2:8):goals[i]));
  for(unsigned j=0;j<leg->count;j++){
   unsigned node=leg->nodes[j];assert(node<9 && !(mask&(1UL<<node)));
   assert(!(seen&(1U<<node)));seen|=1U<<node;
   if(j)assert(nav_edge_open(mask,leg->nodes[j-1],node));
  }
  if(c->facing){
   optimized++;
   if(optimized==1) {
    printf("EXAMPLE zone=%u mask=%lu leg=%u move_ms=%.0f->%.0f turns=%u->%u reverse=%u nodes",
      zone,(unsigned long)mask,i,c->before_ms,c->after_ms,c->turns_before,c->turns_after,c->reverse);
    for(unsigned j=0;j<leg->count;j++)printf(" %u",leg->nodes[j]+1);puts("");
   }
   RouteConfig cfg={(uint8_t)zone,mask};
   static const unsigned from_st[8]={0,1,2,3,4,2,3,4};
   nav_mission.cursor=i;
   nav_road_reversed=nav_outer_leg_reversed(&cfg,(Station)from_st[i],(Station)station[i]);
   assert(nav_road_reversed==c->reverse);
   assert(i>=2 && i<=6 && c->chunks>=1 && c->chunks<=8);
   assert(c->after_ms<c->before_ms);
   unsigned begin=0,turns=0;float yaw=nav_plan_yaws[from_st[i]],cost=0;
   nav_plan_index=i;
   for(unsigned run=0;run<c->chunks;run++) {
    NavLeg sub;unsigned end=c->ends[run];assert(end>begin && end<leg->count);
    sub.count=end-begin+1;
    for(unsigned j=begin;j<=end;j++)sub.nodes[j-begin]=leg->nodes[j];
    float first=nav_plan_heading(sub.nodes[0],sub.nodes[1],c->reverses[run]);
    turns+=nav_plan_angle(yaw,first)>.5f;
    cost+=nav_plan_motion_ms_mode(&sub,i==3||i==6?NAV_ROUGH_TO_TEMP_CURVE_RADIUS_MM:NAV_CURVE_RADIUS_MM,NAV_ROUTE_SPEED,1,c->reverses[run]);
    yaw=nav_plan_heading(sub.nodes[sub.count-2],sub.nodes[sub.count-1],c->reverses[run]);
    begin=end;
   }
   turns+=nav_plan_angle(yaw,nav_plan_yaws[station[i]])>.5f;
   assert(begin+1==leg->count && turns==c->turns_after);
   assert(fabsf(cost+turns*NAV_PLAN_STATIONARY_TURN_BUDGET_MS-c->after_ms)<.1f);

  }
  if(mask==0 && zone==2){
   printf("leg%u reverse=%u facing=%u cost=%.0f->%.0f nodes",i,c->reverse,c->facing,c->before_ms,c->after_ms);
   for(unsigned j=0;j<leg->count;j++)printf(" %u",leg->nodes[j]+1);puts("");
  }
  from=leg->nodes[leg->count-1];
 }
 assert(!nav_heading_choice[0].facing && !nav_heading_choice[1].facing && !nav_heading_choice[7].facing);
}
int main(void){
 /* 规划器与执行器必须使用同一个补偿开关；比较中间几何段而非只看最终耗时。 */
 {
   NavLeg leg={0};RoutePathProfile expected;
   leg.count=3;leg.nodes[0]=7;leg.nodes[1]=6;leg.nodes[2]=3;
   nav_plan_index=3;
   nav_plan_motion_ms_mode(&leg,150,NAV_ROUTE_SPEED,1,0);
   assert(route_path_build(&expected,nav_plan_points,3,150));
   route_path_upgrade_motion_adjusted(&expected,1,0,NAV_CURVE_DISTANCE_COMP_ENABLED,1,0,0);
   assert(expected.count==nav_plan_path.count);
   for(unsigned i=0;i<expected.count;i++)
     assert(fabsf(expected.parts[i].length-nav_plan_path.parts[i].length)<.001f);
 }
 { NavLeg invalid={0};
   nav_plan_optimize(2,0,255,&invalid);
   nav_plan_optimize(2,0,2,0);
   nav_plan_optimize(2,0,2,&invalid);
 }
 check(2,0);check(1,0);
 for(unsigned zone=1;zone<=2;zone++){
  for(unsigned a=0;a<21;a++){
   check(zone,1UL<<a);
   for(unsigned b=a+1;b<21;b++)check(zone,(1UL<<a)|(1UL<<b));
  }
  for(unsigned roads=0;roads<4096;roads++)check(zone,roads<<9);
 }
 assert(!nav_prepare_mission(0,0,0));assert(!nav_prepare_mission(2,1UL<<21,0));
 assert(valid>100);
 if(NAV_HEADING_PLANNER_ENABLED && NAV_CURVE_ENABLED)assert(optimized>0);else assert(optimized==0);
 printf("PASS valid missions=%u optimized legs=%u; all 4096 road masks per start plus node/edge pairs\n",valid,optimized);
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);c=p/'planner.c';exe=p/'planner.exe';c.write_text(harness+'\n#undef NAV_HEADING_PLANNER_ENABLED\n#define NAV_HEADING_PLANNER_ENABLED 1\n'+graph+execution_prefix+execution+suite,encoding='utf8')
 subprocess.run(['gcc','-O2','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-Wno-misleading-indentation','-I'+str(ROOT/'firmware/app'),'-I'+str(ROOT/'firmware/drivers/board'),str(c),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)

for flag in ('NAV_HEADING_PLANNER_ENABLED','NAV_CURVE_ENABLED'):
 with tempfile.TemporaryDirectory() as d:
  p=Path(d);c=p/'off.c';exe=p/'off.exe'
  c.write_text(harness+'\n#undef '+flag+'\n#define '+flag+' 0\n'+graph+execution_prefix+execution+suite,encoding='utf8')
  subprocess.run(['gcc','-O2','-std=c99','-Wno-unused-function','-I'+str(ROOT/'firmware/app'),'-I'+str(ROOT/'firmware/drivers/board'),str(c),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
  subprocess.run([str(exe)],check=True)
