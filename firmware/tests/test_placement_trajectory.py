"""用生产函数验证三种放置的动作次序；不声称是实体碰撞仿真。"""
from pathlib import Path
import subprocess,tempfile
from source_for_tests import read_main,c_function
ROOT=Path(__file__).resolve().parents[2]
s=read_main(ROOT/'firmware/app/main.c')
functions='\n'.join(c_function(s,n) for n in ('arm_approach_pose','arm_prepare_rough_pickup','arm_station_push_at_yaw','arm_stack_turn_push','arm_stack_place_push','arm_stack_retract_pose','arm_cross_tray','arm_retract_begin','arm_retract_overlap','arm_turn_to_place','place_slot',
    'hold_first_station_piece','station_prepare_first_piece'))
harness=r'''
#include <assert.h>
static unsigned char ground_depart_after_yaw;
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include "robot_config.h"
#define Serial_Printf(...) ((void)0)
#define PLACE_STAGE_ROUGH 0
#define PLACE_STAGE_TEMP_FLAT 1
#define PLACE_STAGE_TEMP_STACK 2
static int now,pe,le,ye,match_stats,released,advanced,descending,transfer;
static float p,l,y,pt,lt,yt,yfrom;
static unsigned rate_commands,clearance_stops,parallel_lift_push;
static float turn_floor,push_travel;
static uint8_t held_alignment_ready,held_alignment_stage,held_alignment_slot;
static unsigned held_grips,station_reads;
static uint8_t tray_slot;
typedef struct {uint8_t rough_slot[2][3];} TaskPlan;
static uint8_t rough_pickup_transition_pending,rough_first_pickup_slot=1,rough_pickup_prepared_slot;
static void tick(int t){if(t<now)return; if(t>=pe)p=pt;if(t>=le)l=lt;
 if(t>=ye)y=yt;else if(ye>now)y+=(yt-y)*(t-now)/(ye-now);now=t;}
static float arm_push_command_position(void){return pt;}
static float arm_lift_command_position(void){return lt;}
static void safe_stop(void *st,const char *why){(void)st;puts(why);assert(0);}
static int move_all1(float np,uint16_t ps,uint8_t pa,float nl,uint16_t ls,uint8_t la,float ny,float ys){
 (void)ps;(void)pa;(void)ls;(void)la;(void)ys;
 if(np>pt && nl<lt){assert(l<=TRAY_PICKUP_TURN_LIFT_MM);++parallel_lift_push;}
 if(transfer && (fabsf(np-pt)>.001f || fabsf(ny-yt)>.001f)) assert(l<=48);
 if(fabsf(np-pt)>.001f){push_travel+=fabsf(np-pt);assert(now>=pe);if(advanced && np>p && !released){assert(l<=TRAY_PICKUP_TURN_LIFT_MM);}
  pt=np;pe=now+200+(int)(fabsf(np-p)*3);}
 if(fabsf(nl-lt)>.001f){assert(now>=le);if(descending && nl>l){assert(now>=ye);}
  lt=nl;le=now+200+(int)(fabsf(nl-l)*3);}
 if(fabsf(ny-yt)>.001f){++rate_commands; assert(p>=turn_floor-.001f);assert(l<=ARM_YAW_START_LIFT_MM || released);yfrom=y;yt=ny;ye=now+(int)ceilf(fabsf(ny-y)*1000/(ARM_SERVO_RATE_DEG_S*(1-SERVO_RAMP_FRACTION)));}
 return 0;}
static int move_all(float p0,uint16_t ps,uint8_t pa,float l0,uint16_t ls,uint8_t la,float y0,float ys){
 move_all1(p0,ps,pa,l0,ls,la,y0,ys);int end=pe>le?pe:le;if(ye>end)end=ye;tick(end);return 0;}
static void arm_wait_push(void){tick(pe);}
static void arm_wait_lift(void){tick(le);}
static void arm_place_yaw(float yaw){move_all(pt,2000,220,0,3200,240,yaw,13);}
static void arm_retract_pose_to_yaw(float p0,int l0,float y0,float ny,uint16_t ps,uint16_t ls){
 (void)p0;(void)y0;(void)ps;(void)ls;assert(released);assert(l==l0);
 if(l0==ARM_YAW_START_LIFT_MM) assert(released && l<=24);
 p=pt=10;l=lt=0;y=yt=ny;pe=le=ye=now;}
static void arm_stack_approach_pose(float push,int lift,float yaw,uint16_t ps,uint16_t ls){
 assert(l==0 && now>=ye);move_all(push,ps,200,0,ls,200,yaw,13);
 descending=1;move_all(push,ps,200,lift,ls,200,yaw,13);}
static const PlacementPose *placement_slots(uint8_t stage){return stage==0?placement_rough_flat:stage==1?placement_temp_flat:placement_temp_stack;}
static int placement_stage_ready(uint8_t stage){(void)stage;return 1;}
static void set_wukuaipingtai_after_arm_yaw(int slot,float yaw){(void)slot;assert(yaw==TRAY_INDEX_ARM_CLEAR_YAW_DEG && l<=24);advanced=1;}
static int arm_lift_release_ready(void) { return 1; }
static void set_zhuashou_kai(void){assert(now>=pe && now>=le && now>=ye);++released;}
static void grip_close_and_wait(void){
 assert(p==placement_tray.push_mm && l==TRAY_PICKUP_LIFT_MM && y==ARM_TRAY_YAW_DEG && station_reads==1);++held_grips;}
static void set_wukuaipingtai_weizhi(uint8_t slot){
 assert(p==ARM_RETRACT_PUSH_MM && l==0);tray_slot=slot;}
static void wait_tray_index(void){assert(tray_slot);}
static int nav_station_visual_align(void){
 assert(p==placement_tray.push_mm && l==0 && y==ARM_TRAY_YAW_DEG && held_grips==0);++station_reads;return 1;}
'''
suite=r'''
static void reset(float push,float lift,float yaw){push_travel=0;now=pe=le=ye=0;p=pt=push;l=lt=lift;y=yt=yaw;released=advanced=descending=transfer=0;rough_pickup_transition_pending=0;}
int main(void){
 for(unsigned stage=0;stage<3;stage++)for(unsigned slot=1;slot<=3;slot++){
  reset(placement_tray.push_mm,TRAY_PICKUP_LIFT_MM,placement_tray.yaw_command_deg);
  turn_floor=fmaxf(placement_tray.push_mm,placement_slots(stage)[slot-1].push_mm);
  place_slot(slot,stage,placement_tray.yaw_command_deg,2);
  assert(released==1 && p==(stage==PLACE_STAGE_TEMP_STACK?placement_tray.push_mm:ARM_RETRACT_PUSH_MM) && l==0);
  reset(placement_tray.push_mm,0,placement_tray.yaw_command_deg);held_alignment_ready=1;
  turn_floor=fmaxf(placement_tray.push_mm,placement_slots(stage)[slot-1].push_mm);
  place_slot(slot,stage,placement_tray.yaw_command_deg,2);
  assert(!held_alignment_ready && released==1 && p==(stage==PLACE_STAGE_TEMP_STACK?placement_tray.push_mm:ARM_RETRACT_PUSH_MM) && l==0);
 }
 turn_floor=0;
 /* 全部工位先定位，再下降取首件。 */
 for(unsigned stage=0;stage<3;stage++){
  reset(ARM_RETRACT_PUSH_MM,0,ARM_TRAY_YAW_DEG);
  held_grips=station_reads=tray_slot=0;
  assert(station_prepare_first_piece(1,2,stage,'7','8'));
  assert(held_grips==1 && station_reads==1 && held_alignment_ready);
  assert(p==placement_tray.push_mm && l==TRAY_PICKUP_TURN_LIFT_MM);
  place_slot(2,stage,ARM_TRAY_YAW_DEG,2);
  assert(!held_alignment_ready && released==1);
 }
 /* 净空之前仅竖直上抬；之后地面3→1直接沿关节圆弧转移。 */
 reset(placement_rough_flat[2].push_mm,128,placement_rough_flat[2].yaw_command_deg);
 released=1;transfer=1;assert(arm_prepare_rough_pickup(&placement_rough_flat[2],&placement_rough_pickup[0]));
 assert(l==fminf(placement_rough_flat[2].lift_mm,placement_rough_pickup[0].lift_mm)-ROUGH_TRANSFER_BLOCK_HEIGHT_MM-ROUGH_TRANSFER_CLEARANCE_MM && p==placement_rough_pickup[0].push_mm);
 /* 比当前旋转门槛更高的标定姿态不能反而往下降。 */
 reset(114,10,134);released=1;arm_stack_retract_pose(114,10,134,52.9f,1600,3000);assert(l==0);
 /* 不经过120度的自定义角度沿用串行，不报错也不假装已经推出。 */
 reset(placement_tray.push_mm,24,placement_tray.yaw_command_deg);PlacementPose custom={46,128,200,1};
 assert(arm_turn_to_place(&custom,PLACE_STAGE_ROUGH)==fmaxf(46,placement_tray.push_mm) && y==200);
 PlacementPose rear={114,128,200,1};assert(!arm_prepare_rough_pickup(&rear,&placement_rough_pickup[0]));
 for(unsigned stage=0;stage<3;stage++)for(unsigned slot=0;slot<3;slot++){
  const PlacementPose *pose=&placement_slots(stage)[slot];
  reset(pose->push_mm,pose->lift_mm,pose->yaw_command_deg);
  turn_floor=fmaxf(pose->push_mm,placement_tray.push_mm);
  arm_cross_tray(p,y,placement_tray.yaw_command_deg,1600,3000);
  assert(p==placement_tray.push_mm && l==0 && y==placement_tray.yaw_command_deg);
 }
 /* 暂存最后一件：三种最后槽位均等待高位与回转，不等待中间径向收回。 */
 for(unsigned slot=0;slot<3;slot++) {
   const PlacementPose *pose=&placement_temp_flat[slot];
   reset(pose->push_mm,pose->lift_mm,pose->yaw_command_deg);
   turn_floor=fmaxf(pose->push_mm,placement_tray.push_mm);
   ground_depart_after_yaw=1;
   arm_retract_overlap(p,l,y,placement_tray.yaw_command_deg,ARM_PUSH_SPEED_RPM,ARM_EMPTY_LIFT_SPEED_RPM);
   assert(l==0 && y==placement_tray.yaw_command_deg && p==turn_floor);
   assert(now>=ye && now>=le);
   move_all1(ARM_RETRACT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,240,y,13);
   assert(pt==ARM_RETRACT_PUSH_MM && now<pe); /* 离站允许在收回未完成时启动。 */
   tick(pe);ground_depart_after_yaw=0;
 }
 /* 从车盘返回各取回位：验证完整外层调用，禁止86→10→86或55→10→21.5。 */
 for(unsigned slot=0;slot<3;slot++) {
   const PlacementPose *pose=&placement_rough_pickup[slot];
   reset(placement_tray.push_mm,TRAY_DROPOFF_LIFT_MM,placement_tray.yaw_command_deg);
   turn_floor=fmaxf(placement_tray.push_mm,pose->push_mm);
   arm_retract_overlap(p,l,y,pose->yaw_command_deg,ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
   assert(fabsf(p-pose->push_mm)<.001f && l==0);
   assert(fabsf(push_travel-fabsf(pose->push_mm-placement_tray.push_mm))<.001f);
 }
 for(unsigned slot=0;slot<3;slot++) {
   const PlacementPose *pose=&placement_temp_stack[slot];
   reset(pose->push_mm,pose->lift_mm,pose->yaw_command_deg);turn_floor=pose->push_mm;
   ground_depart_after_yaw=1;
   arm_cross_tray(p,y,73.1f,ARM_PUSH_SPEED_RPM,ARM_EMPTY_LIFT_SPEED_RPM);
   assert(l==0 && y==73.1f && p==pose->push_mm);
   ground_depart_after_yaw=0;
 }
 reset(55,0,placement_tray.yaw_command_deg);turn_floor=55;
 arm_retract_overlap(p,l,y,73.1f,ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
 assert(p==ARM_RETRACT_PUSH_MM && l==0);

 /* 车盘松爪后去外侧取料：净空后上抬/前推必须重叠，不能等全部抬完。 */
 reset(placement_tray.push_mm,TRAY_DROPOFF_LIFT_MM,placement_tray.yaw_command_deg);
 turn_floor=fmaxf(placement_tray.push_mm,placement_rough_pickup[0].push_mm);
 unsigned before_parallel=parallel_lift_push;
 arm_cross_tray(p,y,placement_rough_pickup[0].yaw_command_deg,3200,3200);
 assert(parallel_lift_push>before_parallel);
 assert(p==placement_rough_pickup[0].push_mm && l==0);
 assert(fabsf(push_travel-fabsf(placement_rough_pickup[0].push_mm-placement_tray.push_mm))<.001f);

 /* 三维判定：右槽下层可从上方到达，其他已码两层物块仍受保护。 */
 assert(fabsf(arm_stack_place_push(55,&placement_temp_stack[2])-89.5f)<.001f);
 for(unsigned i=0;i<3;i++) printf("stack slot%u turn push %.2f mm\n",i+1,
     arm_stack_place_push(55,&placement_temp_stack[i]));
 assert(parallel_lift_push>0);
 assert(ARM_SERVO_RATE_DEG_S==400);
 assert(rate_commands>0 && clearance_stops==0);
 printf("9 placement poses + rough transfer + custom angles passed; station 90deg profile %.1fms, 180deg %.1fms\n",90000/(STATION_TRANSFER_YAW_RATE_DEG_S*(1-SERVO_RAMP_FRACTION)),180000/(STATION_TRANSFER_YAW_RATE_DEG_S*(1-SERVO_RAMP_FRACTION)));
 return 0;}
'''
with tempfile.TemporaryDirectory() as d:
 c=Path(d)/'trajectory.c';exe=Path(d)/'trajectory.exe';c.write_text(harness+functions+suite,encoding='utf8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I'+str(ROOT/'firmware/app'),str(c),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
