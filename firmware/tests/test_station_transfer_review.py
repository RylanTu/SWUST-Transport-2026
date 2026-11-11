"""回放生产外圈路径与规则示例；仅主机C测试，不访问硬件。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import read_main, c_function

ROOT = Path(__file__).resolve().parents[2]
s = read_main(ROOT / 'firmware/app/main.c')
functions = '\n'.join(c_function(s, n) for n in (
    'arm_cross_tray', 'place_from_platform', 'parse_task_plan'))
harness = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#define ROBOT_CONFIG_DEFINE_PARAMETERS
#include "robot_config.h"
typedef struct {char raw_code[16];uint8_t color_order[2][3],rough_slot[2][3],temp_slot[3],temp_slot_by_color[7];} TaskPlan;
static uint8_t Serial_RxPacket[32];
static uint8_t held_alignment_ready,held_alignment_stage,held_alignment_slot;
static int match_stats,n,closed,placed;
static float p,l,y,positions[20],angles[20];
static void safe_stop(void *x,const char *m){(void)x;puts(m);assert(0);}

static void move_all(float np,int ps,int pa,float nl,int ls,int la,float ny,int ys){
 (void)ps;(void)pa;(void)ls;(void)la;(void)ys;
 /* 回转不能夹带下降；完整记录中间目标，而不只看末点。 */
 if(ny!=y)assert(l==0 && nl==0);
 positions[n]=np;angles[n++]=ny;p=np;l=nl;y=ny;
}
static void arm_tray_transition(float np,float yaw,float target,float edge,uint16_t ps,int departing){
 (void)yaw;(void)edge;(void)departing;assert(l==0);
 move_all(np,ps,STATION_TRANSFER_PUSH_ACCEL,0,3000,200,target,13);
}
static void set_wukuaipingtai_weizhi(int slot){assert(slot>=1 && slot<=3 && l==0);}
static void wait_tray_index(void){}
static void grip_close_and_wait(void){assert(p==placement_tray.push_mm && l==TRAY_PICKUP_LIFT_MM);closed++;}
static void place_slot(uint8_t slot,uint8_t stage,float next,uint8_t platform){
 (void)slot;(void)stage;(void)next;(void)platform;assert(closed);placed++;
}
'''
suite = r'''
static void reset(float push,float lift,float yaw){p=push;l=lift;y=yaw;n=0;}
int main(void){
 TaskPlan plan;
 /* 规则第6页：第二批粗加工2→3→1，暂存按同色为2→1→3。 */
 memcpy(Serial_RxPacket,"156+123+516+231",16);assert(parse_task_plan(&plan));
 assert(plan.rough_slot[1][0]==2 && plan.rough_slot[1][1]==3 && plan.rough_slot[1][2]==1);
 assert(plan.temp_slot_by_color[5]==2 && plan.temp_slot_by_color[1]==1 && plan.temp_slot_by_color[6]==3);
 for(int stage=0;stage<3;stage++)for(int slot=0;slot<3;slot++){
  const PlacementPose *poses=stage==0?placement_rough_flat:stage==1?placement_temp_flat:placement_temp_stack;
  float target=poses[slot].yaw_command_deg,outer=placement_tray.push_mm+RAW_TRAY_BYPASS_EXTRA_MM;
  reset(placement_tray.push_mm,24,ARM_TRAY_YAW_DEG);
  arm_cross_tray(p,y,target,1600,3000);
  assert(n==2 && p==outer && y==target && l==0);
  assert(positions[1]==outer);
  assert(angles[0]<angles[1]);
  reset(poses[slot].push_mm,poses[slot].lift_mm,target);
  arm_cross_tray(p,y,ARM_TRAY_YAW_DEG,1600,3000);
  assert(n==3 && p==placement_tray.push_mm && y==ARM_TRAY_YAW_DEG && l==0);
  assert(positions[1]==fmaxf(outer,poses[slot].push_mm));
  assert(angles[0]==angles[1] && angles[1]>angles[2]);
  /* 回车后下一件只有高位保持和下降，不能先回10mm再伸55mm。 */
  n=closed=placed=0;
  place_from_platform(2,slot+1,stage,ARM_TRAY_YAW_DEG,3);
  assert(n==2 && closed==1 && placed==1);
  for(int i=0;i<n;i++)assert(positions[i]==placement_tray.push_mm);
 }
 puts("PASS: rule example mapping; 9 bidirectional outer arcs; no 55->10->55 tray detour");
}
'''
with tempfile.TemporaryDirectory() as d:
    c = Path(d) / 'review.c'
    exe = Path(d) / 'review.exe'
    c.write_text(harness + functions + suite, encoding='utf8')
    subprocess.run(['gcc', '-std=c99', '-Wall', '-Wextra', '-Werror',
                    '-I', str(ROOT/'firmware/app'), str(c), '-lm', '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
