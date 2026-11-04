"""合并后的生产函数：固定航向积分、随切线倒车与光流世界坐标一致。"""
from pathlib import Path
import subprocess,tempfile
from source_for_tests import c_function
ROOT=Path(__file__).resolve().parents[2]
stream=(ROOT/'firmware/drivers/board/chassis_position_stream.h').read_text(encoding='utf8')
pid=(ROOT/'firmware/drivers/board/pid.c').read_text(encoding='utf8')
a=stream.index('static FlowSample stream_flow_origin;');b=stream.index('static void stream_flow_begin(',a)
variables=stream[a:b]
functions='\n'.join(c_function(stream,n) for n in ('stream_flow_begin','stream_flow_update','stream_flow_ready'))
heading=c_function(pid,'translation_heading_output')
harness=r'''
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include "robot_config.h"
#include "optical_flow.h"
#include "heading_pd.h"
#undef NAV_OPTICAL_FLOW_MODE
#define NAV_OPTICAL_FLOW_MODE 2
static FlowSample sample;
static uint32_t now=1000;
static uint32_t pwm_sample_millis(void){return now;}
void optical_flow_snapshot(FlowSample *s){*s=sample;}
static struct {float kp,kd,maxOutput;} heading_pid;
static HeadingPD translation_pd;
static float translation_heading_integral;
static int route_path_face_heading;
static int route_path_active,route_curve_active;
static float vx,vy;
static float targetValue,translation_pd_target;
static uint8_t center_cross_heading;
'''
suite=r'''
static void begin(void){memset(&sample,0,sizeof sample);sample.valid=1;sample.sequence=1;sample.stamp_ms=sample.valid_stamp_ms=now;stream_flow_begin();assert(stream_flow_enabled);}
int main(void){
 float ff,fl;
 heading_pid.kp=NAV_HEADING_KP;heading_pid.kd=NAV_HEADING_KD;heading_pid.maxOutput=NAV_HEADING_MAX_OUTPUT;
 heading_pd_reset(&translation_pd,1);
 for(unsigned i=0;i<400;i++)translation_heading_output(1,25);
 assert(fabsf(translation_heading_integral-0)<.01f);
 assert(fabsf(translation_heading_output(1,25)-NAV_HEADING_KP)<.01f);
 route_path_face_heading=1;
 assert(fabsf(translation_heading_output(1,25)-NAV_HEADING_KP)<.01f && translation_heading_integral==0);
 route_path_face_heading=0;
 center_cross_heading=1;
 heading_pd_reset(&translation_pd,1);
 for(unsigned i=0;i<400;i++)translation_heading_output(1,25);
 assert(fabsf(translation_heading_integral-0)<.01f);
 assert(fabsf(translation_heading_output(1,25)-NAV_HEADING_KP)<.01f);
 center_cross_heading=0;
 assert(fabsf(translation_heading_output(1,25)-NAV_HEADING_KP)<.01f);
 begin();now+=25;sample.stamp_ms=sample.valid_stamp_ms=now;sample.world_y_mm=6;
 sample.sequence++;stream_flow_update(10,0,0,&ff,&fl);assert(ff>0 && fabsf(fl)<.001f);
 begin();now+=25;sample.stamp_ms=sample.valid_stamp_ms=now;sample.world_x_mm=-6;
 sample.sequence++;stream_flow_update(10,0,90,&ff,&fl);assert(ff>0 && fabsf(fl)<.001f);
 begin();now+=25;sample.stamp_ms=sample.valid_stamp_ms=now;sample.world_y_mm=6;
 sample.sequence++;stream_flow_update(-10,0,-180,&ff,&fl);assert(ff<0 && fabsf(fl)<.001f);
 begin();
 for(unsigned i=0;i<200;i++){
  float yaw=-90.0f*i/199.0f,theta=yaw*.01745329252f;
  now+=25;sample.stamp_ms=sample.valid_stamp_ms=now;sample.sequence++;
  sample.world_x_mm-=sinf(theta);sample.world_y_mm+=cosf(theta);
  stream_flow_update(1,0,yaw,&ff,&fl);
  assert(fabsf(ff)<.001f && fabsf(fl)<.001f);
 }
 /* A large slip must accumulate beyond the old +/-100 mm cap,
    while each update still respects the correction speed limit. */
 begin();now+=25;sample.stamp_ms=sample.valid_stamp_ms=now;
 stream_flow_update(150,-150,0,&ff,&fl);
 for(unsigned i=0;i<200;i++){
  float old_ff=ff,old_fl=fl;
  now+=25;sample.stamp_ms=sample.valid_stamp_ms=now;sample.sequence++;
  stream_flow_update(0,0,0,&ff,&fl);
  assert(hypotf(ff-old_ff,fl-old_fl)<=FLOW_CORRECTION_SPEED_MM_S*.025f+.001f);
 }
 assert(ff>100 && fl< -100);
 sample.valid=0;now+=FLOW_MAX_AGE_MS+1;stream_flow_update(1,0,-90,&ff,&fl);
 assert(stream_flow_degraded && !stream_flow_enabled);
 puts("PASS: PI/D straight hold, curve integral reset, forward/reverse optical axes, curved no-slip path, feedback-loss degradation");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as temp:
 p=Path(temp);source=p/'flow.c';exe=p/'flow.exe'
 source.write_text(harness+variables+functions+heading+suite,encoding='utf8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-I'+str(ROOT/'firmware/app'),'-I'+str(ROOT/'firmware/drivers/board'),'-I'+str(ROOT/'firmware/drivers/hmi_uart'),str(source),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
