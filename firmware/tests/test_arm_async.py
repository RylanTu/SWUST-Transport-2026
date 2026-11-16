"""Compile the actual PWM axis scheduler and retract policy with a virtual clock."""
from source_for_tests import prepare_test_headers
prepare_test_headers()
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
PWM = (ROOT / 'firmware/drivers/board/PWM.c').read_text(encoding='gbk')
FUNCTIONS = PWM[PWM.index('static AxisMotionTiming push_motion='):PWM.index('float arm_yaw_estimated_deg')]
HARNESS = r'''
#include <assert.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include "robot_config.h"
#include "axis_motion_timing.h"
typedef struct { float from,target; uint32_t end; } Model;
static uint32_t now,yaw_end,yaw_last_motion_ms;
static uint8_t ground_depart_after_yaw;
static float yaw_target,yaw_position;
static Model push_axis,lift_axis;
static unsigned push_commands,lift_commands,yaw_overlap;
static uint16_t last_push_speed,last_lift_speed;
static uint8_t last_push_accel,last_lift_accel;
static uint32_t pwm_millis(void) { return now; }
static float position(Model *axis) { return now>=axis->end ? axis->target:axis->from; }
static void delay_ms1(int ms) { now+=(uint32_t)ms; }
static float arm_push_command_position(void) { return push_axis.target; }
static float arm_lift_command_position(void) { return lift_axis.target; }
static double pingtui_control(float target,uint16_t speed,uint8_t accel) {
    float old=position(&push_axis); unsigned duration;
    last_push_speed=speed;last_push_accel=accel;
    (void)speed; (void)accel;
    assert(now>=push_axis.end); /* Never overwrite a relative command. */
    if(target==old) return 0;
    if(now<lift_axis.end) {
        assert((old>20 && target>20) ||
               (position(&lift_axis)>30 && lift_axis.target>30));
    }
    duration=(unsigned)fabsf(target-old)*9+200;
    push_axis.from=old; push_axis.target=target; push_axis.end=now+duration;
    ++push_commands; return duration;
}
static double shengjiang_control(int target,uint16_t speed,uint8_t accel) {
    float old=position(&lift_axis); unsigned duration;
    last_lift_speed=speed;last_lift_accel=accel;
    (void)speed; (void)accel;
    assert(now>=lift_axis.end);
    if(target==old) return 0;
    if(now<push_axis.end) {
        assert((position(&push_axis)>20 && push_axis.target>20) ||
               (old>30 && target>30));
    }
    duration=(unsigned)fabsf(target-old)*5+200;
    lift_axis.from=old; lift_axis.target=(float)target; lift_axis.end=now+duration;
    ++lift_commands; return duration;
}
static double yuantai_move_time(float target) {
    if(now>=yaw_end) yaw_position=yaw_target;
    if(target==yaw_target) return now<yaw_end ? yaw_end-now:0;
    assert(position(&push_axis)<=21 && position(&lift_axis)<=24);
    if(now<lift_axis.end) ++yaw_overlap;
    yaw_target=target; yaw_end=now+600; return 600;
}
static int yuantai_motion_done(void) { return now>=yaw_end; }
'''
MAIN = r'''
#include "arm_motion_async.h"
static void run(float push,int lift) {
    push_axis.from=push_axis.target=push; push_axis.end=now;
    lift_axis.from=lift_axis.target=(float)lift; lift_axis.end=now;
    yaw_position=yaw_target=180; yaw_end=now;
    push_motion.valid=lift_motion.valid=0;
    arm_retract_overlap(push,lift,180,90,ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
    assert(position(&push_axis)==10 && position(&lift_axis)==0);
    assert(now>=yaw_end);
}
int main(void) {
    unsigned commands; uint32_t started;
    run(114,127); run(45,45); run(10,32); run(1,32); run(20,30);
    assert(yaw_overlap>0);
    /* A departure returns with both steppers finished at the exact safe
     * pose, while yaw can still be running. Do not delay chassis movement
     * merely to finish this rotation. */
    push_axis.from=push_axis.target=114; push_axis.end=now;
    lift_axis.from=lift_axis.target=24; lift_axis.end=now;
    yaw_position=yaw_target=180; yaw_end=now;
    push_motion.valid=lift_motion.valid=0;
    arm_retract_begin(114,24,180,61.8f,ARM_FINAL_RETRACT_SPEED_RPM,ARM_LIFT_SPEED_RPM);
    assert(position(&push_axis)==ARM_RETRACT_PUSH_MM && position(&lift_axis)==0);
    assert(now>=push_axis.end && now>=lift_axis.end && now<yaw_end);
    /* Tray descent still waits for the pending yaw before it begins. */
    move_all(ARM_RETRACT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,61.8f,13);
    assert(now>=yaw_end);
    push_axis.from=push_axis.target=21; push_axis.end=now;
    lift_axis.from=lift_axis.target=0; lift_axis.end=now;
    push_motion.valid=lift_motion.valid=0;
    yaw_target=90; yaw_end=now;
    move_all1(100,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,90,13);
    started=now; commands=push_commands;
    assert(move_all1(100,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,90,13)>0);
    assert(now==started && push_commands==commands);
    /* Lift starts without waiting for the pending slide. */
    move_all1(100,ARM_PUSH_SPEED_RPM,200,24,ARM_LIFT_SPEED_RPM,200,90,13);
    assert(now==started);
    move_all(100,ARM_PUSH_SPEED_RPM,200,24,ARM_LIFT_SPEED_RPM,200,90,13);
    assert(now>=push_axis.end && now>=lift_axis.end);
    assert(last_push_speed==ARM_PUSH_SPEED_RPM && last_lift_speed==ARM_LIFT_SPEED_RPM);
    assert(last_push_accel==200 && last_lift_accel==200);
    /* 超上限请求必须在下发前钳制，两轴普通动作使用同一软件上限。 */
    assert(ARM_FINAL_RETRACT_SPEED_RPM==3200);
    assert(ARM_PUSH_SPEED_RPM==3200);
    assert(ARM_LIFT_SPEED_RPM==3200);
    move_all(101,5000,220,25,5000,240,90,13);
    assert(last_push_speed==ARM_AXIS_SPEED_LIMIT_RPM && last_lift_speed==ARM_LIFT_SPEED_LIMIT_RPM);
    { AxisMotionTiming wrap={0}; axis_motion_record(&wrap,10,0xfffffff0U,100);
      assert(axis_motion_remaining(&wrap,0xfffffff0U)==100);
      assert(axis_motion_remaining(&wrap,84)==0); }
    puts("arm async: independent waits, pending target retention and clearance");
    return 0;
}
'''
with tempfile.TemporaryDirectory() as directory:
    source = Path(directory) / 'arm.c'
    binary = Path(directory) / 'arm.exe'
    source.write_text(HARNESS + FUNCTIONS + MAIN, encoding='utf-8')
    subprocess.run(['gcc', '-std=c99', '-Wall', '-Wextra', '-Werror',
                    '-I', str(ROOT / 'firmware/app'),
                    '-I', str(ROOT / 'firmware/drivers/board'),
                    str(source), str(ROOT / 'firmware/app/robot_parameters.c'), '-lm', '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
