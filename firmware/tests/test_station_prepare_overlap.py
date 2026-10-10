"""Station arrival starts slide retraction while arm yaw is pending."""
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
s=(ROOT/'firmware/app/main.c').read_text(encoding='utf-8')
a=s.index('static Station nav_arrival_target;');b=s.index('/* Called only after the last workpiece',a)
fixture=r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "placement_config.h"
#define BASIC_MOTION_ONLY 0
#define NAV_POINT_CALIBRATION_MODE 0
#define YAW_RAW_CENTER_ANGLE_DEG 178
#define YAW_PROCESS_CENTER_ANGLE_DEG 182
#define ST_RAW 1
#define ST_ROUGH 2
#define ST_TEMP 3
#define ST_START 4
typedef int Station;
static unsigned tray_clearance_pending,yaw_started,axis_started,warmup;
static float target_push,target_yaw;
static void set_yuantai_Angle(float y,float duration) {assert(duration==900);yaw_started++;target_yaw=y;}
static int move_all1(float p,int ps,int pa,int l,int ls,int la,float y,int ys) {
 (void)ps;(void)pa;(void)ls;(void)la;(void)ys;
 assert(yaw_started==1&&l==0&&y==target_yaw);axis_started++;target_push=p;return 0;
}
static void Serial_SendByte(char c) {assert(c=='p');warmup++;}
"""
suite=r"""
int main(void) {
 for(int station=ST_RAW;station<=ST_TEMP;station++) {
  nav_arrival_target=station;nav_arm_prepared=0;yaw_started=axis_started=warmup=0;
  nav_prepare_arrival();assert(yaw_started==1&&axis_started==1&&nav_arm_prepared);
  assert(target_push==(station==ST_RAW?40:1));
  assert(warmup==(station==ST_ROUGH?0:1));
  nav_prepare_arrival();assert(yaw_started==1&&axis_started==1);
 }
 nav_arm_prepared=0;tray_clearance_pending=1;nav_prepare_arrival();assert(!nav_arm_prepared);
 puts("station preparation: raw/rough/temp yaw and slide start together; pending tray clearance blocks replay");
}
"""
with tempfile.TemporaryDirectory() as d:
 c=Path(d)/'station.c';exe=Path(d)/'station.exe';c.write_text(fixture+s[a:b]+suite,encoding='utf-8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I',str(ROOT/'firmware/app'),str(c),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
