from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
name='main.c' if (ROOT/'firmware/app/main.c').read_text(encoding='utf-8').find('/* Rise 8 mm from the tray pickup pose')>=0 else 'robot_arm.c'
s=(ROOT/'firmware/app'/name).read_text(encoding='utf-8')
a=s.index('/* Rise 8 mm from the tray pickup pose');b=s.index('if (stage == PLACE_STAGE_TEMP_STACK)',a)
block=s[a:b]
harness=r'''
#include <assert.h>
#include <stdint.h>
#include "placement_config.h"
static int lift,raised,indexed,turns;
static float destination;
static int move_all(float p,int ps,int pa,int l,int ls,int la,float y,int ys) {
 (void)ps;(void)pa;(void)ls;(void)la;(void)ys;
 assert(p==placement_tray.push_mm && p==1.0f);
 if(!raised) {
  assert(y==placement_tray.yaw_command_deg && l==TRAY_PICKUP_TURN_LIFT_MM);
  assert(lift-l==8);raised=1;
 } else if(y==placement_tray.yaw_command_deg) {
  assert(l==ARM_YAW_START_LIFT_MM && l<=lift);
 } else {
  assert(y==destination && l==0 && lift<=ARM_YAW_START_LIFT_MM);turns++;
 }
 lift=l;return 0;
}
static void set_wukuaipingtai_after_arm_yaw(int p,float yaw) {
 assert(raised && p==2 && yaw==TRAY_INDEX_ARM_CLEAR_YAW_DEG);indexed=1;
}
static void run(unsigned next_platform,const PlacementPose *pose) {
 destination=pose->yaw_command_deg;
'''
suite=r'''
}
int main(void) {
 lift=TRAY_PICKUP_LIFT_MM;run(2,&placement_rough_flat[0]);
 assert(turns==1 && indexed);
 lift=TRAY_PICKUP_LIFT_MM;raised=indexed=0;run(0,&placement_temp_stack[0]);
 assert(turns==2 && raised && !indexed);
 return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
 c=Path(d)/'clear.c';exe=Path(d)/'clear.exe';c.write_text(harness+block+suite)
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I',str(ROOT/'firmware/app'),str(c),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
print('Tray pickup: slide stays at 1 mm throughout lift/yaw, rise 8 mm and rotation/indexing gates retained')
