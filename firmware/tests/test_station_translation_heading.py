from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
p=ROOT/'firmware/app/main.c'
if (ROOT/'firmware/app/robot_navigation.c').exists():p=ROOT/'firmware/app/robot_navigation.c'
s=p.read_text(encoding='utf-8');a=s.index('static uint8_t nav_camera_adjust(float x, float y, int speed)\n{');b=s.index('\n}',a)+2
harness=r'''
#include <stdint.h>
#include <assert.h>
#include <math.h>
#include "navigation_config.h"
#include "motion_status.h"
static float nav_camera_x,nav_camera_y,nav_heading_target;
static unsigned calls,checks,heading_ok=1;
static float f,l,velocity;
static unsigned acceleration;
static void car_move_xy_position(float x,float y,uint16_t accel,uint16_t speed) {assert(checks==1);f=x;l=y;acceleration=accel;velocity=speed;calls++;}
static uint8_t station_heading_ready(void) {checks++;return heading_ok;}
'''
suite=r'''
static void check(float x,float y,float yaw,int speed) {
 calls=checks=0;nav_camera_x=nav_camera_y=0;nav_heading_target=yaw;
 assert(nav_camera_adjust(x,y,speed));
 assert(calls==1 && checks==2 && acceleration==70 && velocity==speed);
 /* Position movement preserves physical distance and checks yaw at both ends. */
 assert(fabsf(f-x)<.001f);
 assert(fabsf(l-y)<.001f);
 assert(nav_camera_x==x && nav_camera_y==y);
}
int main(void) {
 check(40,-30,-90,NAV_COARSE_ALIGN_SPEED);
 check(-3,2,-180,NAV_FINE_ALIGN_SPEED);
 check(0,25,90,NAV_COARSE_ALIGN_SPEED);
 check(-25,0,0,NAV_COARSE_ALIGN_SPEED);
 calls=checks=0;assert(nav_camera_adjust(0,0,60));assert(!calls && !checks);
 float saved_x=nav_camera_x,saved_y=nav_camera_y;
 heading_ok=0;assert(!nav_camera_adjust(1,2,60));
 assert(!calls && checks==1);
 assert(nav_camera_x==saved_x && nav_camera_y==saved_y);
 return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
 c=Path(d)/'align.c';exe=Path(d)/'align.exe';c.write_text(harness+s[a:b]+suite)
 for mode in (0,1):
  for scale in ([],['-DNAV_FORWARD_DISTANCE_SCALE=3.0f','-DNAV_LATERAL_DISTANCE_SCALE=2.1f']):
   subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',f'-DNAV_TRANSLATION_CONTROL_MODE={mode}']+scale+['-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/board'),str(c),'-lm','-o',str(exe)],check=True)
   subprocess.run([str(exe)],check=True)
print('Station translation: synchronized position path; heading checked before/after; no velocity PID overlay')
