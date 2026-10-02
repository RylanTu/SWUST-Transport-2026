"""Exercise production rough retrieval, including the next yaw and last piece."""
from source_for_tests import read_main
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
main = read_main(ROOT / 'firmware/app/main.c')
start = main.index('static void na_impl(uint8_t task,uint8_t last,float next_yaw)\n{')
function = main[start:main.index('\nvoid na(', start)]
harness = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "placement_config.h"
#define PLACE_STAGE_ROUGH 0
#define PENDING_TRAY_ROUGH 2
static int match_stats,closed,released,returns,deferred;
static float expected_next;
static int placement_stage_ready(int stage) { (void)stage; return 1; }
static void safe_stop(void *s,const char *why) { (void)s;(void)why;assert(0); }
static void move_all(float p,int ps,int pa,int l,int ls,int la,float y,int ys)
{ (void)p;(void)ps;(void)pa;(void)l;(void)ls;(void)la;(void)y;(void)ys; }
static void arm_approach_pose(float start,float p,int l,float y,int ps,int ls)
{ (void)start;(void)p;(void)l;(void)y;(void)ps;(void)ls;assert(!closed); }
static void grip_close_and_wait(void) { ++closed; }
static void wait_tray_index(void) { assert(closed && !released); }
static void set_zhuashou_kai(void) { assert(closed && !released); ++released; }
static void arm_retract_pose_to_yaw(float p,int l,float y,float next,int ps,int ls)
{
    (void)ps;(void)ls;
    assert(closed);
    if (!released) { assert(next==placement_tray.yaw_command_deg); return; }
    assert(p==placement_tray.push_mm && l==TRAY_DROPOFF_LIFT_MM);
    assert(y==placement_tray.yaw_command_deg && next==expected_next);
    ++returns;
}
static void defer_tray_transfer(int kind,float p,int l,float y)
{
    (void)p;(void)l;(void)y;
    assert(kind==PENDING_TRAY_ROUGH && closed && !released && !returns);
    ++deferred;
}
'''
suite = r'''
int main(void) {
    unsigned slot;
    for(slot=1;slot<=3;++slot) {
        closed=released=returns=deferred=0;
        expected_next=placement_rough_pickup[slot%3].yaw_command_deg;
        na_impl(slot,0,expected_next);
        assert(closed==1 && released==1 && returns==1 && deferred==0);
    }
    closed=released=returns=deferred=0;
    na_impl(3,1,placement_tray.yaw_command_deg);
    assert(closed==1 && released==0 && returns==0 && deferred==1);
    puts("rough pickup: turn directly to next slot after tray release; last stays deferred");
    return 0;
}
'''
with tempfile.TemporaryDirectory() as directory:
    source = Path(directory) / 'rough.c'
    binary = Path(directory) / 'rough.exe'
    source.write_text(harness + function + suite, encoding='utf-8')
    subprocess.run(['gcc', '-std=c99', '-Wall', '-Wextra', '-Werror', '-I',
                    str(ROOT / 'firmware/app'), str(source), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
