"""Exercise the placement-only production controller without moving hardware."""
from pathlib import Path
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parents[2]
source=(ROOT/'firmware/app/vision_mechanical_calibration.h').read_text(encoding='utf-8')
start=source.index('#define PLACEMENT_PARALLEL_TOLERANCE_DEG')
end=source.index('static void calibration_reply',start)
fixture=r"""
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#define RAW_GRAB_DEBUG_MODE 1
#define SERIAL_MSG_POSITION 0
#define VISION_TIMEOUT_MS 3000
#define STATION_FINE_TOLERANCE_MM 2
static char Serial_RxPacket[16];
static uint8_t station_prefetched_command;
static float nav_heading_target,x_origin,y_origin;
static float angle,response=1,post_xy_angle,final_x;
static int turns,xy_calls,images,broken,xy_ok=1;
static uint8_t vision_position_valid(void) {
 for(int i=0;i<8;i++) if(Serial_RxPacket[i]<'0'||Serial_RxPacket[i]>'9')return 0;
 return 1;
}
static void packet(void) {
 int value=(int)roundf(fabsf(angle)*10);
 snprintf(Serial_RxPacket,16,"000000002A%c%04d",angle<0?'-':'+',value);
 if(broken)Serial_RxPacket[12]='x';
 images++;
}
static uint8_t station_acquire_position(uint8_t c,uint8_t *ready) {
 assert(c=='7'||c=='9');*ready=1;packet();return 1;
}
static uint8_t align_station_once(uint8_t c,uint8_t f) {
 assert((c=='7'&&f=='8')||(c=='9'&&f=='0'));
 xy_calls++;angle+=post_xy_angle;post_xy_angle=0;return xy_ok;
}
static uint8_t wait_serial_message(uint8_t c,int type,int timeout) {
 assert(c=='8'||c=='0');packet();return 1;
}
static void transfer_position_sehuan(int a,int b) {x_origin=final_x;y_origin=0;final_x=0;}
static float station_fine_x_mm(float x) {return x;}
static float station_fine_y_mm(float y) {return y;}
static float station_step(float x,float limit) {return fmaxf(-limit,fminf(limit,x));}
static uint8_t nav_turn_checked(float target) {
 angle+=response*(target-nav_heading_target);nav_heading_target=target;turns++;return 1;
}
"""
suite=r"""
static void reset(void) {
 angle=post_xy_angle=final_x=nav_heading_target=0;response=1;
 turns=xy_calls=images=broken=0;xy_ok=1;
}
int main(void) {
 reset();angle=3;assert(calibration_align_station('7','8'));assert(turns==2&&xy_calls==1&&images>=4);
 reset();angle=3;response=-1;assert(calibration_align_station('9','0'));assert(turns>=2&&fabsf(angle)<=1);
 reset();post_xy_angle=3;assert(calibration_align_station('7','8'));assert(turns>0&&xy_calls==2);
 reset();final_x=4;assert(calibration_align_station('7','8'));assert(xy_calls==2);
 reset();broken=1;assert(!calibration_align_station('7','8'));assert(!turns&&!xy_calls);
 reset();angle=3;response=0;assert(!calibration_align_station('7','8'));assert(turns==1);
 reset();xy_ok=0;assert(!calibration_align_station('7','8'));
 reset();angle=16;assert(!calibration_align_station('7','8'));assert(!turns);
 puts("placement parallel: signed turn feedback, fresh final angle/XY checks, malformed/no-response failures passed");
}
"""
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as directory:
    c=Path(directory)/'parallel.c';exe=Path(directory)/'parallel.exe'
    c.write_text(fixture+source[start:end]+suite,encoding='utf-8')
    subprocess.run(['gcc','-std=c99',str(c),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
