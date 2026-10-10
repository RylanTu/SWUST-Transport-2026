"""Reuse a confirmed coarse packet only when no later yaw correction moved it."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
main = (ROOT/'firmware/app/main.c').read_text(encoding='utf-8')
start = main.index('static uint8_t station_align_line(uint8_t coarse_command,uint8_t *position_ready,uint8_t align_parallel)\n{')
function = main[start:main.index('static uint8_t nav_camera_adjust(',start)]
harness = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#define SERIAL_MSG_POSITION 0
#define VISION_TIMEOUT_MS 8000
#define STATION_PAIR_SEARCH_MAX 3
#define STATION_PAIR_SEARCH_STEP_MM 80
#define STATION_LINE_TOLERANCE_DEG 0.5f
#define STATION_LINE_STEP_DEG 2.5f
#define STATION_LINE_TOTAL_DEG 12.0f
#ifndef NAV_STATION_NO_RING_RETREAT_ENABLED
#define NAV_STATION_NO_RING_RETREAT_ENABLED 1
#endif
#define NAV_STATION_NO_RING_RETREAT_MM 25.0f
static uint8_t station_heading_corrections,station_prefetched_corrections,station_prefetched_command;
static uint8_t Serial_RxPacket[16];
static unsigned reads,headings,moves,correct_on_heading;
static uint32_t pwm_millis(void) {return reads*1000;}
#include "station_parallel_control.h"
static unsigned search_reads,search_moves,search_vertical;
static unsigned blank_reads,blank_moves,generic_failure;
static uint8_t turn_ok;
static uint8_t station_search_distance(float *distance,uint8_t *vertical) {*distance=30;*vertical=search_vertical;return 1;}
static uint8_t nav_camera_adjust(float x,float y,int speed) {
    assert(speed==100);
    if(x==0 && y==-25) {++blank_moves;return 1;}
    assert(x==(search_vertical?0:30) && y==(search_vertical?30:0));++search_moves;return 1;
}
#define NAV_COARSE_ALIGN_SPEED 100
static float angles[5],nav_heading_target;
static char tjcstr[64];
static uint8_t station_heading_ready(void) {
    ++headings;
    if(headings==correct_on_heading)++station_heading_corrections;
    return 1;
}
static uint8_t wait_serial_message(uint8_t command,int type,int timeout) {
    assert(command=='7' && type==SERIAL_MSG_POSITION && timeout==VISION_TIMEOUT_MS);
    assert(reads<5);++reads;Serial_RxPacket[8]='2';Serial_RxPacket[9]='A';if(reads<=search_reads){Serial_RxPacket[8]='3';Serial_RxPacket[9]='S';}if(reads<=blank_reads){Serial_RxPacket[8]='4';Serial_RxPacket[9]=generic_failure?0:'N';}return 1;
}
static uint8_t station_line_angle(float *angle) {*angle=angles[reads-1];return 1;}
static void hmi_show_vision_state(const char *text) {(void)text;}
static float station_step(float error,float limit) {
    return error>limit ? limit:error< -limit ? -limit:error;
}
static uint8_t nav_turn_checked(float yaw) {++moves;nav_heading_target=yaw;return turn_ok;}
static void reset(void) {
    reads=headings=moves=correct_on_heading=search_reads=search_moves=search_vertical=0;
    blank_reads=blank_moves=generic_failure=0;
    station_heading_corrections=station_prefetched_corrections=station_prefetched_command=0;
    nav_heading_target=0;turn_ok=1;
    angles[0]=.5f;angles[1]=.4f;
}
'''
suite = r'''
int main(void) {
    uint8_t ready;
    reset();blank_reads=1;angles[2]=0;
    if(NAV_STATION_NO_RING_RETREAT_ENABLED) {
        assert(station_align_line('7',&ready,1)==1 && ready==1 && reads==2 && blank_moves==1);
    } else {
        assert(station_align_line('7',&ready,1)==0 && !ready && reads==1 && !blank_moves);
    }
    reset();blank_reads=2;
    assert(station_align_line('7',&ready,1)==0 && !ready);
    assert(blank_moves==NAV_STATION_NO_RING_RETREAT_ENABLED);
    reset();blank_reads=1;generic_failure=1;
    assert(station_align_line('7',&ready,1)==0 && !ready && blank_moves==0);
    reset();search_reads=1;angles[2]=0;
    assert(station_align_line('7',&ready,1)==1 && ready==1);
    assert(reads==2 && search_moves==1 && moves==0);
    reset();search_reads=1;search_vertical=1;angles[2]=0;
    assert(station_align_line('7',&ready,1)==1 && ready==1 && search_moves==1);
    reset();search_reads=4;
    assert(station_align_line('7',&ready,1)==0 && !ready && search_moves==3);
    reset();assert(station_align_line('7',&ready,1)==1 && ready==1);
    assert(reads==1 && moves==0);
    reset();correct_on_heading=1;station_prefetched_command='7';
    assert(station_align_line('7',&ready,1)==1 && ready==1);
    assert(reads==1 && station_prefetched_command==0); /* Heading moved before the request: discard any prefetched packet. */
    reset();angles[0]=5;angles[1]=4;angles[2]=.4f;angles[3]=.3f;
    assert(station_align_line('7',&ready,1)==1 && ready==1);
    assert(reads==3 && moves==2);
    reset();angles[0]=5;turn_ok=0;
    assert(station_align_line('7',&ready,1)==0 && ready==0);
    assert(reads==1 && moves==1);
    reset();angles[0]=18;
    assert(station_align_line('7',&ready,0)==1 && ready && reads==1 && moves==0);
    puts("line/coarse reuse: stable packet reused, yaw-changed packet invalidated, failed turn returns");
    return 0;
}
'''
with tempfile.TemporaryDirectory() as directory:
    source=Path(directory)/'line.c';binary=Path(directory)/'line.exe'
    source.write_text(harness+function+suite,encoding='utf-8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(source),
                    '-I',str(ROOT/'firmware/app'),'-lm','-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)

    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',
                    '-DNAV_STATION_NO_RING_RETREAT_ENABLED=0',str(source),
                    '-I',str(ROOT/'firmware/app'),'-lm','-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
