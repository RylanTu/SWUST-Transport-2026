"""回放真实取放函数，验证任务排列、同色码垛及原料错误颜色重试。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import read_main, c_function, read_inline

ROOT=Path(__file__).resolve().parents[2]
s=read_main(ROOT/'firmware/app/main.c')
functions='\n'.join(c_function(s,n) for n in ('tray_platform_for_slot','process_rough','place_first_batch','stack_second_batch','raw_height_collect_ordered'))
raw=read_inline(ROOT/'firmware/app/main.c','raw_color_first.h')
harness=r'''
#include <assert.h>
static unsigned char ground_depart_after_yaw;
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define ROBOT_CONFIG_DEFINE_PARAMETERS
#include "robot_config.h"
#define YAW_HOME_ANGLE_DEG 52.9f
#define PLACE_STAGE_ROUGH 0
#define PLACE_STAGE_TEMP_FLAT 1
#define PLACE_STAGE_TEMP_STACK 2
#define RAW_HEIGHT_FIRST_POSITION_READY(batch) prefetched
#define RAW_HEIGHT_LAST_GRASP_COMPLETE(...) 0
#define RAW_HEIGHT_WAIT_TRAY() ((void)0)
#define move_all(...) ((void)0)
#define arm_approach_pose(...) ((void)0)
#define arm_retract_pose_to_yaw(...) ((void)0)
static uint8_t prefetched,rough_first_pickup_slot,rough_pickup_prepared_slot,rough_pickup_transition_pending;
typedef struct { uint8_t color_order[2][3],rough_slot[2][3],temp_slot[3],temp_slot_by_color[7]; } TaskPlan;
typedef struct { unsigned rough_place_ok,grasp_ok,temp_flat_ok,stack_ok; } MatchStats;
static uint8_t Serial_RxPacket[16],request[4];
static unsigned request_bytes,requests;
static void check_request(void);
static void Serial_SendByte(uint8_t b) { request[request_bytes++]=b;if(b=='\n')check_request(); }
'''
stubs=r'''
static RawTrayInventory raw_tray_inventory;
static TaskPlan *active;
static unsigned active_batch,mode,step,departure,raw_grips,raw_releases,closed,tray,waits,solves;
static void hmi_show_stats(MatchStats *s,const char *text) {(void)s;(void)text;}
static void hmi_show_vision_state(const char *text) {(void)text;}
static int arm_lift_release_ready(void) {return 1;}
static int align_station(int a,int b) {(void)a;(void)b;return 1;}
static int station_prepare_first_piece(unsigned platform,unsigned slot,unsigned stage,unsigned coarse,unsigned fine) {assert(stage==mode && step==0 && platform==1 && slot>=1 && slot<=3 && coarse && fine);return 1;}
static int placement_stage_ready(int a) {(void)a;return 1;}
static uint8_t expected_slot(unsigned i) {
 if(mode==0) return active->rough_slot[active_batch][i];
 if(mode==1) return active->temp_slot[i];
 return active->temp_slot_by_color[active->color_order[1][i]];
}
static void nav_depart_after_last_piece(void) {
 assert(!ground_depart_after_yaw);
 assert(step==(mode==0?6:3));++departure;
}
static void place_from_platform(uint8_t platform,uint8_t slot,uint8_t stage,float next,uint8_t next_platform) {
 unsigned i=step;assert(i<3 && stage==mode && platform==i+1 && slot==expected_slot(i));
 assert(ground_depart_after_yaw==(mode!=0 && i==2));
 assert(next_platform==(i<2?i+2:1));
 if(mode==0 && i==2) assert(next==placement_rough_pickup[expected_slot(0)-1].yaw_command_deg);
 else assert(next==((mode==2 && i==2)?YAW_HOME_ANGLE_DEG:placement_tray.yaw_command_deg));
 ++step;
}
static void retrieve_to_platform(uint8_t platform,uint8_t slot,uint8_t last,float next) {
 unsigned i=step-3;assert(i<3 && platform==i+1 && slot==expected_slot(i) && last==(i==2));
 assert(next==(i<2?placement_rough_pickup[expected_slot(i+1)-1].yaw_command_deg:placement_tray.yaw_command_deg));++step;
}
static void check_request(void) {
 {
  uint8_t wanted=raw_colour_bit(active->color_order[active_batch][raw_releases]);
  static const char hex[]="0123456789ABCDEF";
  assert(request_bytes==4 && request[0]=='&' && request[1]==hex[wanted>>4] && request[2]==hex[wanted&15] && request[3]=='\n');
  ++requests;request_bytes=0;
 }
}
static void Serial_ClearRxPacket(void) { memset(Serial_RxPacket,0,sizeof Serial_RxPacket); }
static int raw_height_wait_prefetched(void) {
 uint8_t c=active->color_order[active_batch][raw_grips];
 assert(!closed && raw_grips==raw_releases);
 if(waits++==0)c=active->color_order[active_batch][1]; /* 先看到后面的颜色，不能夹。 */
 memcpy(Serial_RxPacket,"01000200",8);Serial_RxPacket[8]='0'+c;Serial_RxPacket[9]='F';return 1;
}
static int raw_position_failed(void) {return 0;}
static int raw_height_solve(float u,float v,float *p,float *y,float *l) {
 assert(u==100 && v==200);*p=40;*y=180;*l=45;return ++solves!=1; /* 首次不可达，仍请求当前颜色。 */
}
static void set_wukuaipingtai_weizhi(unsigned slot) {tray=slot;}
static void grip_close_and_wait(void) {
 assert(!closed && tray==raw_grips+1 && raw_grips==raw_releases);
 assert(Serial_RxPacket[8]=='0'+active->color_order[active_batch][raw_grips]);closed=1;++raw_grips;
}
static void set_zhuashou_kai(void) {if(closed){closed=0;++raw_releases;}}
'''
suite=r'''
int main(void) {
 const uint8_t perms[6][3]={{1,2,3},{1,3,2},{2,1,3},{2,3,1},{3,1,2},{3,2,1}};
 unsigned a,b,c,batch,m,pre;
 TaskPlan plan;MatchStats stats;
 active=&plan;
 for(a=0;a<6;++a)for(b=0;b<6;++b)for(c=0;c<6;++c) {
  memset(&plan,0,sizeof plan);
  for(unsigned i=0;i<3;++i) {
   plan.color_order[0][i]=perms[a][i];plan.color_order[1][i]=perms[b][i];
   plan.rough_slot[0][i]=perms[c][i];plan.rough_slot[1][i]=perms[(c+1)%6][i];
   plan.temp_slot[i]=plan.rough_slot[0][i];plan.temp_slot_by_color[plan.color_order[0][i]]=plan.temp_slot[i];
  }
  for(batch=0;batch<2;++batch) {
   active_batch=batch;mode=0;step=departure=0;memset(&stats,0,sizeof stats);
   assert(process_rough(batch,&plan,&stats));assert(departure==1 && stats.rough_place_ok==3 && stats.grasp_ok==3);
   assert(rough_first_pickup_slot==plan.rough_slot[batch][0]);
   for(pre=0;pre<2;++pre) {
    prefetched=pre;raw_grips=raw_releases=closed=waits=solves=requests=request_bytes=0;
    memset(&stats,0,sizeof stats);
    assert(raw_height_collect_ordered(batch,&plan,&stats));
    Serial_ClearRxPacket();assert(raw_grips==3 && raw_releases==3 && stats.grasp_ok==3 && requests>=4);
    assert(!raw_tray_inventory.remaining);
    for(unsigned i=0;i<3;++i)assert(raw_tray_inventory.loaded[i]==plan.color_order[batch][i]);
   }
  }
  for(m=1;m<=2;++m){mode=m;step=departure=0;memset(&stats,0,sizeof stats);
   assert(m==1?place_first_batch(&plan,&stats):stack_second_batch(&plan,&stats));assert(departure==1);
  }
 }
 puts("PASS: 216 task mappings, both batches, prefetched/non-prefetched raw requests; wrong colour and unreachable retries; flat/stack order");
}
'''
with tempfile.TemporaryDirectory() as directory:
 p=Path(directory);source=p/'order.c';exe=p/'order.exe'
 source.write_text(harness+raw+stubs+functions+suite,encoding='utf8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-I',str(ROOT/'firmware/app'),str(source),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
