"""Production 123 cycles preserve colour/tray assignments and stack matching."""
from pathlib import Path
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parents[2]
text=(ROOT/'firmware/app/main.c').read_text(encoding='utf-8')
start=text.index('static uint8_t tray_platform_for_slot(')
code=text[start:text.index('\nstatic void safe_stop(',start)]
fixture=r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "placement_config.h"
#define NAV_POINT_CALIBRATION_MODE 0
#define PLACE_STAGE_ROUGH 0
#define PLACE_STAGE_TEMP_FLAT 1
#define PLACE_STAGE_TEMP_STACK 2
#define YAW_HOME_ANGLE_DEG 52.9f
typedef struct {uint8_t rough_slot[2][3],temp_slot[3],temp_slot_by_color[7],color_order[2][3];} TaskPlan;
typedef struct {unsigned rough_place_ok,grasp_ok,temp_flat_ok,stack_ok;} MatchStats;
static uint8_t rough_first_pickup_slot,rough_pickup_prepared_slot,rough_pickup_transition_pending;
static unsigned placed,taken,departed,current_stage;static const uint8_t *slots;
static void hmi_show_stats(const MatchStats *s,const char *label){(void)s;(void)label;}
static void hmi_show_vision_state(const char *label){(void)label;assert(0);}
static unsigned align_station(char a,char b){assert((a=='7'&&b=='8')||(a=='9'&&b=='0'));return 1;}
static unsigned placement_stage_ready(unsigned stage){assert(stage==current_stage);return 1;}
static void place_from_platform(unsigned platform,unsigned slot,unsigned stage,float yaw,unsigned next){
 assert(slot==placed+1&&slots[platform-1]==slot&&stage==current_stage);
 assert(rough_pickup_transition_pending==(stage==0&&placed==2));
 if(placed<2){assert(slots[next-1]==placed+2&&yaw==placement_tray.yaw_command_deg);}
 else if(stage==0){
  assert(rough_first_pickup_slot==1&&yaw==placement_rough_pickup[0].yaw_command_deg);
  assert(slots[next-1]==1);rough_pickup_transition_pending=0;
  rough_pickup_prepared_slot=1;
 }else{
  assert(next==1&&yaw==YAW_HOME_ANGLE_DEG);
 }
 ++placed;
}
static void retrieve_to_platform(unsigned platform,unsigned slot,unsigned last,float yaw){
 assert(placed==3&&slot==taken+1&&slots[platform-1]==slot);
 assert(last==(taken==2));
 assert(yaw==(last?placement_tray.yaw_command_deg:placement_rough_pickup[taken+1].yaw_command_deg));
 if(!taken)assert(rough_pickup_prepared_slot==1);
 ++taken;
}
static void nav_depart_after_last_piece(void){assert(placed==3);if(current_stage==0)assert(taken==3);++departed;}
'''
suite=r'''
int main(void){
 unsigned a,b,c,batch,count=0;const unsigned char permutations[6][3]={{1,2,3},{1,3,2},{2,1,3},{2,3,1},{3,1,2},{3,2,1}};
 for(a=1;a<=3;++a)for(b=1;b<=3;++b)for(c=1;c<=3;++c){
  if(a==b||a==c||b==c)continue;
  for(batch=0;batch<2;++batch){
   TaskPlan plan={0};MatchStats stats={0};
   plan.rough_slot[batch][0]=a;plan.rough_slot[batch][1]=b;plan.rough_slot[batch][2]=c;
   current_stage=0;
   slots=plan.rough_slot[batch];placed=taken=departed=0;
   assert(process_rough(batch,&plan,&stats));
   assert(stats.grasp_ok==3&&stats.rough_place_ok==3&&departed==1);
   assert(!rough_pickup_transition_pending);++count;
  }
 }
 for(a=0;a<6;++a){
  TaskPlan plan={0};MatchStats stats={0};
  for(b=0;b<3;++b){plan.temp_slot[b]=permutations[a][b];plan.temp_slot_by_color[1+b*2]=plan.temp_slot[b];}
  current_stage=1;slots=plan.temp_slot;placed=taken=departed=0;
  assert(place_first_batch(&plan,&stats));assert(stats.temp_flat_ok==3&&departed==1);++count;
  for(b=0;b<6;++b){
   uint8_t stack_slots[3];
   for(c=0;c<3;++c){plan.color_order[1][c]=1+2*(permutations[b][c]-1);stack_slots[c]=plan.temp_slot_by_color[plan.color_order[1][c]];}
   current_stage=2;slots=stack_slots;placed=taken=departed=0;stats.stack_ok=0;
   assert(stack_second_batch(&plan,&stats));assert(stats.stack_ok==3&&departed==1);++count;
  }
 }
 printf("station 123: %u cycles, tray mapping, next tray selection and same-colour stacking retained\n",count);
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
 source=Path(folder)/'rough.c';exe=Path(folder)/'rough.exe'
 source.write_text(fixture+code+suite,encoding='utf-8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I',str(ROOT/'firmware/app'),str(source),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
