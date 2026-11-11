"""Exercise the legacy arrival path with the shared preparation disabled."""
from source_for_tests import read_main,c_function
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
MAIN = read_main(ROOT / 'firmware/app/main.c')
START = MAIN.index('static Station nav_arrival_target;')
PREP = 'static Station nav_arrival_target;static uint8_t nav_arm_prepared;\n'+c_function(MAIN,'nav_prepare_arrival')
HARNESS = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "robot_config.h"
#undef BASIC_MOTION_ONLY
#define BASIC_MOTION_ONLY 0
#undef NAV_ARM_PREPARATION_ENABLED
#define NAV_ARM_PREPARATION_ENABLED 0
#undef NAV_MOTION_STATION_VISION
#define NAV_MOTION_STATION_VISION 0
#define NAV_POINT_CALIBRATION_MODE 0
#define YAW_RAW_CENTER_ANGLE_DEG 187.9f
#define YAW_PROCESS_CENTER_ANGLE_DEG 189.9f
typedef enum { ST_START,ST_QR,ST_RAW,ST_ROUGH,ST_TEMP } Station;
static unsigned tray_clearance_pending,yaw_commands,push_commands,camera_commands;
static float push_target,lift_target,yaw_target;
static void set_yuantai_Angle(float yaw,float time)
{ assert(time==900); yaw_target=yaw; ++yaw_commands; }
static void Serial_SendByte(uint8_t byte)
{ assert(byte=='p'); ++camera_commands; }
static int move_all1(float push,uint16_t ps,uint8_t pa,float lift,
                    uint16_t ls,uint8_t la,float yaw,float ys)
{
    (void)ps; (void)pa; (void)ls; (void)la; (void)ys;
    assert(yaw==yaw_target);
    push_target=push; lift_target=lift; ++push_commands;
    return 900;
}
'''
SUITE = r'''
int main(void)
{
    /* No task/colour response is available or consulted by preparation. */
    nav_arrival_target=ST_RAW;
    nav_prepare_arrival();
    assert(push_commands==1 && push_target==40 && lift_target==0);
    assert(yaw_commands==1 && camera_commands==1 && nav_arm_prepared);
    nav_prepare_arrival();
    assert(push_commands==1 && yaw_commands==1); /* Do not restart motion. */
    nav_arm_prepared=0; nav_arrival_target=ST_ROUGH;
    nav_prepare_arrival();
    assert(push_commands==2 && yaw_commands==2); /* Only raw extends to 40. */
    nav_arm_prepared=0; nav_arrival_target=ST_RAW; tray_clearance_pending=1;
    nav_prepare_arrival();
    assert(!nav_arm_prepared && push_commands==2);
    tray_clearance_pending=0;
    nav_prepare_arrival();
    assert(nav_arm_prepared && push_commands==3);
    puts("raw arrival: 40 mm preparation starts before QR, without restart");
    return 0;
}
'''
with tempfile.TemporaryDirectory() as directory:
    source = Path(directory) / 'prepare.c'
    binary = Path(directory) / 'prepare.exe'
    source.write_text(HARNESS + PREP + SUITE, encoding='utf-8')
    subprocess.run(['gcc', '-std=c99', '-Wall', '-Wextra', '-Werror',
                    '-I', str(ROOT / 'firmware/app'), str(source),str(ROOT/'firmware/app/robot_parameters.c'), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
