"""Reuse a confirmed coarse packet only when no later yaw correction moved it."""
from source_for_tests import read_main
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
main = read_main(ROOT/'firmware/app/main.c')
start = main.index('static uint8_t station_align_line(')
function = main[start:main.index('static uint8_t nav_camera_adjust(',start)]
harness = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#define SERIAL_MSG_POSITION 0
#define VISION_TIMEOUT_MS 8000
#define STATION_LINE_TOLERANCE_DEG 1.0f
#define STATION_LINE_STEP_DEG 2.5f
#define STATION_LINE_TOTAL_DEG 12.0f
static uint8_t station_heading_corrections,station_prefetched_corrections,station_prefetched_command;
static uint8_t Serial_RxPacket[16];
static unsigned reads,headings,moves,correct_on_heading;
static uint8_t turn_ok;
static float angles[5],nav_heading_target;
static char tjcstr[64];
static uint8_t station_heading_ready(void) {
    ++headings;
    if(headings==correct_on_heading)++station_heading_corrections;
    return 1;
}
static uint8_t wait_serial_message(uint8_t command,int type,int timeout) {
    assert(command=='7' && type==SERIAL_MSG_POSITION && timeout==VISION_TIMEOUT_MS);
    assert(reads<5);++reads;Serial_RxPacket[8]='2';Serial_RxPacket[9]='A';return 1;
}
static uint8_t station_line_angle(float *angle) {*angle=angles[reads-1];return 1;}
static void hmi_show_vision_state(const char *text) {(void)text;}
static float station_step(float error,float limit) {
    return error>limit ? limit:error< -limit ? -limit:error;
}
static uint8_t nav_turn_checked(float yaw) {++moves;nav_heading_target=yaw;return turn_ok;}
static void reset(void) {
    reads=headings=moves=correct_on_heading=0;
    station_heading_corrections=station_prefetched_corrections=station_prefetched_command=0;
    nav_heading_target=0;turn_ok=1;
    angles[0]=.5f;angles[1]=.4f;
}
'''
suite = r'''
int main(void) {
    uint8_t ready;
    reset();assert(station_align_line('7',&ready)==1 && ready==1);
    assert(reads==2 && moves==0);
    reset();correct_on_heading=3;
    assert(station_align_line('7',&ready)==1 && ready==0);
    assert(reads==2); /* Caller must request fresh coarse data after this yaw move. */
    reset();angles[0]=5;angles[1]=4;angles[2]=.4f;angles[3]=.3f;
    assert(station_align_line('7',&ready)==1 && ready==1);
    assert(reads==4 && moves==2);
    reset();angles[0]=5;turn_ok=0;
    assert(station_align_line('7',&ready)==0 && ready==0);
    assert(reads==1 && moves==1);
    puts("line/coarse reuse: stable packet reused, yaw-changed packet invalidated, failed turn returns");
    return 0;
}
'''
with tempfile.TemporaryDirectory() as directory:
    source=Path(directory)/'line.c';binary=Path(directory)/'line.exe'
    source.write_text(harness+function+suite,encoding='utf-8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(source),
                    '-lm','-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
