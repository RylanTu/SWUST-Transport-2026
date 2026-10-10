"""Compile the station-local transition and production first-pickup branch."""
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
s=(ROOT/'firmware/app/main.c').read_text(encoding='utf-8')
a=s.index('static void na_impl(uint8_t task,uint8_t last,float next_yaw)\n{')
b=s.index('\nvoid na(',a)
fixture=r"""
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include "placement_config.h"
#define PLACE_STAGE_ROUGH 0
static unsigned moves,closed,completed;
static int lift;static float push,yaw;
static uint8_t rough_pickup_prepared_slot;
static const PlacementPose *expected;
static int clearance;
static int move_all(float p,int ps,int pa,int l,int ls,int la,float y,int ys) {
 (void)ps;(void)pa;(void)ls;(void)la;(void)ys;
 if(moves<3) {
  assert(l==clearance);
  if(moves==0)assert(p==21);
  if(moves==1)assert(p==10&&y==yaw);
  if(moves==2)assert(p==expected->push_mm&&y==expected->yaw_command_deg);
 } else {assert(moves==3&&p==expected->push_mm&&l==expected->lift_mm&&y==expected->yaw_command_deg);}
 moves++;push=p;lift=l;yaw=y;return 0;
}
#include "rough_pickup_transition.h"
static uint8_t placement_stage_ready(int stage) {(void)stage;return 1;}
static int match_stats;
static void safe_stop(void *stats,const char *message) {(void)stats;(void)message;assert(0);}
static void arm_approach_pose(float p,float to,int l,float y,int ps,int ls) {
 (void)p;(void)to;(void)l;(void)y;(void)ps;(void)ls;assert(0); /* Prepared pickup never revisits zero. */
}
static void grip_close_and_wait(void) {
 assert(moves==4&&lift==expected->lift_mm&&push==expected->push_mm);closed++;
}
static void delay_ms1(unsigned ms) {(void)ms;}
static void complete_last_tray_transfer(float p,int l,float y) {
 assert(closed&&p==expected->push_mm&&l==expected->lift_mm&&y==expected->yaw_command_deg);completed++;
}
static void arm_retract_pose_to_yaw(float p,int l,float y,float n,int ps,int ls) {
 (void)p;(void)l;(void)y;(void)n;(void)ps;(void)ls;assert(0);
}
static void wait_tray_index(void) {assert(0);}
static void set_zhuashou_kai(void) {assert(0);}
"""
suite=r"""
int main(void) {
 for(unsigned from=0;from<3;from++)for(unsigned to=0;to<3;to++) {
  const PlacementPose *released=&placement_rough_flat[from];
  expected=&placement_rough_pickup[to];moves=closed=completed=0;
  lift=released->lift_mm;push=released->push_mm;yaw=released->yaw_command_deg;
  clearance=(released->lift_mm<expected->lift_mm?released->lift_mm:expected->lift_mm)-80;
  assert(clearance==45);
  assert(arm_prepare_rough_pickup(released,expected));
  assert(moves==3&&lift==45&&!closed);
  rough_pickup_prepared_slot=(uint8_t)to+1;
  na_impl((uint8_t)to+1,1,52.9f);
  assert(moves==4&&closed==1&&completed==1&&!rough_pickup_prepared_slot);
 }
 {PlacementPose short_reach={10,125,180,1};moves=0;
  assert(!arm_prepare_rough_pickup(&short_reach,&placement_rough_pickup[0]));assert(!moves);}
 puts("rough turnaround: all 9 slot pairs, 45 mm clearance, direct descent before grip, short reach fallback");
}
"""
with tempfile.TemporaryDirectory() as d:
 c=Path(d)/'rough.c';exe=Path(d)/'rough.exe';c.write_text(fixture+s[a:b]+suite,encoding='utf-8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I',str(ROOT/'firmware/app'),str(c),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
