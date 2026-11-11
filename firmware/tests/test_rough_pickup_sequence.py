"""Exercise production rough retrieval, including the next yaw and last piece."""
from source_for_tests import read_main, c_function
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
main = read_main(ROOT / 'firmware/app/main.c')
function = c_function(main,'na_impl')
harness = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#define ROBOT_CONFIG_DEFINE_PARAMETERS
#include "robot_config.h"
#define PLACE_STAGE_ROUGH 0
#define PENDING_TRAY_ROUGH 2
static int match_stats,closed,released,returns,deferred;
static uint8_t rough_pickup_prepared_slot;
static void delay_ms1(int time) {(void)time;}
static float expected_next;
static int placement_stage_ready(int stage) { (void)stage; return 1; }
static void safe_stop(void *s,const char *why) { (void)s;(void)why;assert(0); }
static void move_all(float p,int ps,int pa,int l,int ls,int la,float y,int ys)
{ (void)p;(void)ps;(void)pa;(void)l;(void)ls;(void)la;(void)y;(void)ys; }
static float arm_push_command_position(void) { return placement_tray.push_mm+RAW_TRAY_BYPASS_EXTRA_MM; }
static void arm_stack_approach_pose(float p,int l,float y,int ps,int ls)
{ (void)p;(void)l;(void)y;(void)ps;(void)ls;assert(!closed); }
static void arm_approach_pose(float start,float p,int l,float y,uint16_t ps,uint16_t ls){(void)start;arm_stack_approach_pose(p,l,y,ps,ls);}
static void grip_close_and_wait(void) { ++closed; }
static void wait_tray_index(void) { assert(closed && !released); }
static int arm_lift_release_ready(void) { return 1; }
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
static void complete_last_tray_transfer(float p,int l,float y)
{
    (void)p;(void)l;(void)y;
    assert(closed && !released && !returns);
    ++released;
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
    assert(closed==1 && released==1 && returns==0 && deferred==1);
    puts("rough pickup: turn directly to next slot after tray release; last block is released onto tray before departure");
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
