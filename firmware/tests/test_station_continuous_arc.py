"""生产工位回转的虚拟时钟测试；不连接设备、不证明实物避碰。"""
from pathlib import Path
import subprocess, tempfile
from source_for_tests import c_function, read_main
root=Path(__file__).resolve().parents[2]
pwm=(root/'firmware/drivers/board/PWM.c').read_text(encoding='gbk')
main=read_main(root/'firmware/app/main.c')
harness=r'''
#include <assert.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#define ROBOT_CONFIG_DEFINE_PARAMETERS
#include "robot_config.h"
#include "axis_motion_timing.h"
#include "station_arc_profile.h"
static AxisMotionTiming push_motion;
static uint32_t clock_ms;
static float p,y,l,edge_angle,start_y,end_y,old_y;
static int departing,samples,radial_count;
static uint32_t last_sample;
static float max_delta;
static uint32_t pwm_millis(void){return clock_ms;}
static void delay_ms1(unsigned ms){clock_ms+=ms;}
static void arm_wait_push(void){clock_ms+=axis_motion_remaining(&push_motion,clock_ms);}
static float arm_push_command_position(void){return p;}
static float arm_yaw_estimated_deg(void){return y;}
static double shengjiang_move_delay(float pulses,uint16_t a,uint16_t speed){
 (void)speed;assert(a==STATION_TRANSFER_PUSH_ACCEL);return pulses/25.465f*5+200;
}
static double pingtui_control(float target,uint16_t speed,uint8_t a){
 assert(!axis_motion_remaining(&push_motion,clock_ms));
 assert(target>=0 && target<=200);assert(a==STATION_TRANSFER_PUSH_ACCEL);
 if(!departing)assert(y<=edge_angle+0.01f);
 double duration=fabsf(p-target)<.01?0:shengjiang_move_delay(floorf(fabsf(p-target)*25.465f),a,speed);
 p=target;radial_count++;clock_ms+=10;return duration;
}
static void arm_yaw_path_sample(float next){
 assert(l==0);assert((next-y)*(end_y-start_y)>=-0.001f);
 if(departing && next>=edge_angle)assert(!axis_motion_remaining(&push_motion,clock_ms));
 if(samples && next!=end_y){
  assert(clock_ms-last_sample<=30); /* 单次径向CAN发送可占用10ms。 */
  assert(fabsf(next-old_y)<=STATION_TRANSFER_YAW_RATE_DEG_S*(clock_ms-last_sample)/1000.f+.001f);
 }
 float d=fabsf(next-y);if(d>max_delta)max_delta=d;
 y=old_y=next;last_sample=clock_ms;samples++;
}
static int yuantai_motion_done(void){return 1;}
static void set_yuantai_rate(float target,float rate){(void)rate;y=target;}
static void move_all(float np,int ps,int pa,float nl,int ls,int la,float ny,int ys){
 (void)ps;(void)pa;(void)ls;(void)la;(void)ys;p=np;l=nl;y=ny;
}
'''
suite=r'''
int main(void){
 for(int j=0;j<3;j++)for(int i=0;i<3;i++)for(int direction=0;direction<2;direction++){
  const PlacementPose *poses=j==0?placement_rough_flat:j==1?placement_temp_flat:placement_temp_stack;
  departing=direction;clock_ms=0;push_motion.valid=0;samples=radial_count=0;max_delta=0;
  p=direction?placement_tray.push_mm:poses[i].push_mm;l=35;
  y=start_y=direction?ARM_TRAY_YAW_DEG:poses[i].yaw_command_deg;
  end_y=direction?poses[i].yaw_command_deg:ARM_TRAY_YAW_DEG;
  edge_angle=ARM_TRAY_YAW_DEG+20;
  arm_cross_tray(p,y,end_y,1600,3000);
  assert(fabsf(y-end_y)<.001 && l==0 && radial_count==1 && samples>10);
  assert(!axis_motion_remaining(&push_motion,clock_ms));
  assert(max_delta<=STATION_TRANSFER_YAW_RATE_DEG_S*.0301f);
  assert(fabsf(p-(direction?placement_tray.push_mm+RAW_TRAY_BYPASS_EXTRA_MM:placement_tray.push_mm))<.001);
 }
 for(int i=1;i<100;i++){
  float f=i/100.f,g=station_arc_gate_time(f);
  assert(fabsf(station_arc_progress(g)-f)<.00001f);
 }
 /* Dense numerical sweep: shared edge has nonzero speed; no overshoot,
    reverse or peak-speed violation under strongly radial-limited timing. */
 for(int side=0;side<2;side++)for(int f=1;f<100;f+=3)for(int r=0;r<=1200;r+=200){
  float gate=station_arc_gate_time(f/100.f),a,b,v;
  station_arc_times(140,300,(float)r,gate,side,&a,&b,&v);
  float total=a+b,prev=0;
  for(float ms=1;ms<total;ms+=1){
   float next=station_arc_sample(ms,140,300,(float)r,gate,side);
   assert(next>=prev-.001f && next-prev<=.303f);prev=next;
  }
  float before=station_arc_sample(a-.5f,140,300,(float)r,gate,side);
  float edge=station_arc_sample(a,140,300,(float)r,gate,side);
  float after=station_arc_sample(a+.5f,140,300,(float)r,gate,side);
  assert(edge>before && after>edge);
  assert(fabsf((edge-before)-(after-edge))<.002f);
 }
 {float gate=station_arc_gate_time(20.f/140.f);
  float old=fmaxf(1875.f*140/240,(700.f+40)/gate);
  float current=station_arc_duration(140,300,700,gate,1);
  assert(current<old);
  printf("Model example 140deg / 700ms radial: %.0f -> %.0f ms (not hardware timing)\n",old,current);
 }
 puts("PASS: 18 continuous station arcs; gate clearance; one radial command; peak speed; endpoints; inverse profile");
}
'''
with tempfile.TemporaryDirectory() as d:
    c=Path(d)/'arc.c';exe=Path(d)/'arc.exe'
    c.write_text(harness+c_function(pwm,'arm_tray_transition')+c_function(main,'arm_cross_tray')+suite,encoding='utf8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-I'+str(root/'firmware/app'),'-I'+str(root/'firmware/drivers/board'),str(c),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
