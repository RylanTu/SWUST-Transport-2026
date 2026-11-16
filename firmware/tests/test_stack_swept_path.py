"""提取实际码垛函数并检查六种顺序的完整去/回路径；纯离线，无硬件接口。

三维高度分离+平面圆包络包含张开夹爪和被夹物块，不声称覆盖相机支架或舵机跟随误差。
目标槽位的径向进入/退出是有意接触，不与其他槽位混为一谈。
"""
from itertools import permutations
from pathlib import Path
import math
import subprocess
import tempfile
from source_for_tests import read_main, c_function

ROOT = Path(__file__).resolve().parents[2]
source = read_main(ROOT/'firmware/app/main.c')
functions = '\n'.join(c_function(source,n) for n in (
    'arm_stack_turn_push','arm_stack_place_push','arm_stack_approach_pose',
    'arm_stack_retract_pose','arm_turn_to_place'))
harness = r'''
#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include "robot_config.h"
#define PLACE_STAGE_TEMP_STACK 2
static int ground_depart_after_yaw;
static float p,l,y;
static float arm_push_command_position(void){return p;}
static float arm_lift_command_position(void){return l;}
static void move_all(float np,unsigned ps,unsigned pa,float nl,unsigned ls,unsigned la,float ny,unsigned ys){
 (void)ps;(void)pa;(void)ls;(void)la;(void)ys;
 printf("M %.6f %.6f %.6f %.6f %.6f %.6f\n",p,l,y,np,nl,ny);p=np;l=nl;y=ny;
}
static void arm_place_yaw(float ny){move_all(p,0,0,l,0,0,ny,0);}
'''
suite = r'''
int main(void){
 printf("G %.8f %.8f %.8f\n",RH_REACH_OFFSET_MM,RH_REACH_PER_PUSH,STACK_TRANSFER_CLEARANCE_MM);
 printf("H %d %d %d\n",placement_temp_flat[0].lift_mm,PLACEMENT_BLOCK_STACK_HEIGHT_MM,52);
 for(unsigned i=0;i<3;i++)printf("O %.6f %.6f\n",placement_temp_stack[i].push_mm,placement_temp_stack[i].yaw_command_deg);
 for(unsigned slot=0;slot<3;slot++)for(unsigned last=0;last<2;last++){
  const PlacementPose *q=&placement_temp_stack[slot];
  printf("S %u %u\n",slot,last);p=placement_tray.push_mm;l=TRAY_PICKUP_LIFT_MM;y=ARM_TRAY_YAW_DEG;
  ground_depart_after_yaw=last;
  arm_turn_to_place(q,PLACE_STAGE_TEMP_STACK);
  arm_stack_approach_pose(q->push_mm,q->lift_mm,q->yaw_command_deg,3200,3200);
  arm_stack_retract_pose(q->push_mm,q->lift_mm,q->yaw_command_deg,last?ARM_HOME_YAW_DEG:ARM_TRAY_YAW_DEG,3200,4000);
 }
 return 0;
}
'''

with tempfile.TemporaryDirectory() as d:
    c=Path(d)/'stack.c'; exe=Path(d)/'stack.exe'
    c.write_text(harness+functions+suite,encoding='utf8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I'+str(ROOT/'firmware/app'),
                    str(c),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
    rows=subprocess.check_output([str(exe)],text=True).splitlines()
base,scale,clearance=map(float,rows[0].split()[1:])
floor_lift,block_height,neck_bottom=map(float,next(r for r in rows if r.startswith('H ')).split()[1:])
obstacles=[tuple(map(float,r.split()[1:])) for r in rows if r.startswith('O ')]
paths={}
for row in rows:
    if row.startswith('S '):
        key=tuple(map(int,row.split()[1:]));paths[key]=[]
    if row.startswith('M '):paths[key].append(tuple(map(float,row.split()[1:])))

def xy(push,yaw):
    r=base+scale*push;a=math.radians(yaw)
    return r*math.cos(a),r*math.sin(a)

# 旧逻辑的可复现反例：3号位先码好，再去1号位，回转扫过3号角度。
old_turn_push=max(55.,obstacles[0][0])
old_distance=abs(scale*(old_turn_push-obstacles[2][0]))
assert old_distance < 50., old_distance  # 两个物块半径之和，尚未计张开夹爪。
minimum=float('inf')
for order in permutations(range(3)):
    for step,slot in enumerate(order):
        released=False
        for p0,l0,y0,p1,l1,y1 in paths[slot,int(step==2)]:
            if l0==60 and l1==0: released=True
            assert 1 <= p1 <= 200 and 0 <= l1 <= 135
            if y0!=y1:assert l0==l1==0  # 回转前完整升到最高位。
            for i in range(401):
                t=i/400;p=p0+(p1-p0)*t;y=y0+(y1-y0)*t
                x,z=xy(p,y)
                for other,(op,oy) in enumerate(obstacles):
                    # 本槽竖直抓放/径向接近不算与邻块干涉；转动时仍必须离开本槽。
                    if other==slot and y0==y1:continue
                    # 去程目标槽仅一层；回程本槽已两层。其他槽始终按两层。
                    bottom=floor_lift+(neck_bottom if released else 0)-(l0+(l1-l0)*t)
                    top=block_height if other==slot and not released else 2*block_height
                    if bottom>=top+10: continue
                    ox,oz=xy(op,oy);distance=math.hypot(x-ox,z-oz)
                    minimum=min(minimum,distance)
                    assert distance>=clearance-.002,(order,slot,other,distance,(p,y))
print(f'旧路径3→1最小中心间距 {old_distance:.2f}mm；新路径六种顺序及全部末件回程通过，最小 {minimum:.2f}mm')
