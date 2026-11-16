"""Exercise the actual final-grasp/departure functions without motor I/O."""
from source_for_tests import prepare_test_headers
prepare_test_headers()
from source_for_tests import read_main, c_function
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
MAIN = read_main(ROOT / 'firmware/app/main.c')
FUNCTIONS = c_function(MAIN,'complete_last_tray_transfer') + c_function(MAIN,'finish_empty_tray_clearance')
HARNESS = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#define ROBOT_CONFIG_DEFINE_PARAMETERS
#include "robot_config.h"
static float current_push,current_yaw;
static int current_lift,match_stats;
static uint8_t tray_clearance_pending,nav_tray_center_stowed;
static uint8_t ground_depart_after_yaw;
#define YAW_HOME_ANGLE_DEG 90

static unsigned tray_slot,releases,slide_retracts;
static float arm_push_command_position(void){return current_push;}
static void delay_ms1(int time) { (void)time; }
static int yuantai_motion_done(void) { return 1; }
static void safe_stop(const void *stats,const char *why)
{ (void)stats; (void)why; assert(0); }
static void wait_tray_index(void) { assert(tray_slot == 3); }
static int arm_lift_release_ready(void) { return 1; }
static void set_zhuashou_kai(void) { assert(tray_slot == 3); ++releases; }
static void set_wukuaipingtai_weizhi(int slot)
{
    /* Slot 1 becomes eligible only after the final block is released and
     * the gripper has lifted off the tray; slide retraction overlaps. */
    assert(slot == 1 && releases == 1);
    assert(current_lift == 0 && current_push == ARM_RETRACT_PUSH_MM);
    tray_slot = (unsigned)slot;
}
static int move_all(float push,uint16_t ps,uint8_t pa,float lift,
                    uint16_t ls,uint8_t la,float yaw,float ys)
{
    (void)pa; (void)la; (void)ys;
    if (yaw != current_yaw) {
        assert(current_push <= ARM_PARALLEL_PUSH_WAYPOINT_MM);
        assert(current_lift <= ARM_YAW_START_LIFT_MM);
    }
    if (push < current_push && current_push > ARM_PARALLEL_PUSH_WAYPOINT_MM) {
        assert(current_lift <= ARM_YAW_START_LIFT_MM);
        /* 55mm料盘位也高于旧的收臂路点：松爪后的空载收回用普通轴速度。 */
        assert(ps == (releases ? ARM_PUSH_SPEED_RPM : ARM_FINAL_RETRACT_SPEED_RPM));
        assert(ls == ARM_LIFT_SPEED_RPM);
        if (releases) assert(current_lift == 0 && lift == 0);
        ++slide_retracts;
    }
    if(releases && push<current_push) assert(current_lift==0);
    current_push=push; current_lift=(int)lift; current_yaw=yaw;
    return 0;
}
#include "arm_motion_boundary.h"
static void arm_retract_begin(float push,int lift,float yaw,float target,
                              uint16_t ps,uint16_t ls)
{ arm_retract_pose_to_yaw(push,lift,yaw,target,ps,ls); }
'''
SUITE = r'''
int main(void)
{
    unsigned kind;
    (void)arm_approach_pose;
    (void)arm_stack_approach_pose;
    (void)arm_stack_retract_pose;
    for (kind=1;kind<=2;kind++) {
        current_push=114; current_lift=kind==1?45:127; current_yaw=180;
        tray_slot=3; releases=0; slide_retracts=0;
        complete_last_tray_transfer(current_push,current_lift,current_yaw);
        assert(tray_slot==3 && releases==1 && tray_clearance_pending);
        assert(slide_retracts==1 && current_push==placement_tray.push_mm);
        assert(current_lift==TRAY_DROPOFF_LIFT_MM); /* 松爪即放行，上抬留给行驶回调。 */
        finish_empty_tray_clearance();
        assert(current_lift==0 && !tray_clearance_pending);
        assert(releases==1 && tray_slot==1);
    }
    /* 已进入中心横移后，延后收回不能把料盘从0度转回首槽。 */
    current_push=55;current_lift=0;current_yaw=placement_tray.yaw_command_deg;
    nav_tray_center_stowed=1;tray_slot=0;tray_clearance_pending=1;
    finish_empty_tray_clearance();
    assert(tray_slot==0 && !tray_clearance_pending && current_push==ARM_RETRACT_PUSH_MM);
    puts("Final tray release permits departure; lift precedes retract in the driving callback");
    return 0;
}
'''


def test_final_destination():
    with tempfile.TemporaryDirectory(prefix='swust-final-tray-') as directory:
        source = Path(directory) / 'final_tray.c'
        executable = Path(directory) / 'final_tray.exe'
        source.write_text(HARNESS + FUNCTIONS + SUITE, encoding='utf-8')
        subprocess.run(['gcc', '-std=c99', '-Wall', '-Wextra', '-Werror',
                        '-I', str(ROOT / 'firmware/app'), str(source),
                        '-o', str(executable)], check=True)
        subprocess.run([str(executable)], check=True)


if __name__ == '__main__':
    test_final_destination()

assert "finish_pending_tray_transfer" not in MAIN
assert "pending_tray_load" not in MAIN
