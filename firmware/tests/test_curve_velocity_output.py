"""Exercise the production output switch for the isolated curve trial."""
from source_for_tests import c_function
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[2]
function=c_function((root/'firmware/drivers/board/pid.c').read_text(encoding='utf8'),'navigation_wheel_output')
prefix=r"""
#include <math.h>
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include "robot_config.h"
#include "route_facing_profile.h"
#include "route_feed_profile.h"
static RoutePathProfile route_path;
static RouteFeedProfile route_feed;
static float stream_preview_rotation,route_path_fixed_start_mm;
static int route_path_active=1,route_path_face_heading=1,stream_active;
static unsigned motion_error,real_time,delay_time=1000,motion_tick_ms=25,stream_poll_wheel;
static float targetValue;
static double stream_travel[4],stream_origin[4];
static int32_t stream_last[4];
static int stream_sign[4]={1,-1,1,-1};
static uint8_t stream_address[4]={2,1,3,4};
static uint16_t stop_trace_rpm[4];
static float stop_trace_target,stop_trace_correction;
static int got_l,got_f,got_w,calls,polls,traces,position_calls;
#define S_CPOS 1
#define MOTION_POSITION_FEEDBACK 9
static void car_move(int l,int f,int w){got_l=l;got_f=f;got_w=w;calls++;}
static void Emm_V5_Read_Sys_Params(unsigned a,unsigned p){assert(a==2 && p==S_CPOS);polls++;}
static void stop_trace_capture(unsigned phase){assert(phase==0);traces++;}
static void navigation_preview(float*f,float*l){*f=*l=0;}
static void chassis_stream_output(int a,int b,float c,unsigned d,unsigned e,float f,float g,float h){position_calls++;}
"""
suite=r"""
int main(void){
 navigation_wheel_output(0,200,30);
 assert(calls==0 && motion_error==MOTION_POSITION_FEEDBACK && position_calls==0);
 stream_active=1;route_path_active=0;
 navigation_wheel_output(0,200,30);
 assert(position_calls==1 && calls==0);
 stream_active=0;navigation_wheel_output(0,0,0);
 assert(calls==1 && got_f==0 && got_w==0);
 puts("Current position stream: reject missing feedback, synchronized output, stop passed");
}
"""
with tempfile.TemporaryDirectory(dir=root/'tmp') as d:
 p=Path(d);c=p/'test.c';exe=p/'test.exe';c.write_text(prefix+function+suite)
 subprocess.run(['gcc','-std=c99','-I'+str(root/'firmware/app'),'-I'+str(root/'firmware/drivers/board'),str(c),str(root/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
