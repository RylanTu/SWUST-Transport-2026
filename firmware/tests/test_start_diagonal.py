"""Exercise both start-zone connectors using the actual motor-axis mapping."""
from source_for_tests import read_main,c_function
from pathlib import Path
import subprocess
import tempfile
ROOT=Path(__file__).resolve().parents[2]
MAIN=read_main(ROOT/'firmware/app/main.c')
START=MAIN.index('static void nav_start_diagonal(')
FUNC=c_function(MAIN,'nav_road_axes')+c_function(MAIN,'nav_start_diagonal')
HARNESS=r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "robot_config.h"
#include "nav_body_geometry.h"
static float nav_heading_target=0,x_command,y_command;
static unsigned calls;
static void nav_require_motion(void) {}
static void PID_car_move_distance(float x,float y,float yaw,float speed) {
    assert(yaw==0 && speed==NAV_START_SPEED);
    x_command=x; y_command=y; ++calls;
}
'''
SUITE=r'''
int main(void) {
    /* Zone 1: start (2250,150) -> road (2125,275). */
    nav_start_diagonal(-125,125);
    assert(calls==1 && x_command==-125 && y_command==-125);
    nav_start_diagonal(125,-125);
    assert(calls==2 && x_command==125 && y_command==125);
    /* Zone 2: start (2250,2250) -> road (2125,2125). */
    nav_start_diagonal(-125,-125);
    assert(calls==3 && x_command==125 && y_command==-125);
    nav_start_diagonal(125,125);
    assert(calls==4 && x_command==-125 && y_command==125);
    nav_start_diagonal(0,0);
    assert(calls==4);
    assert(sqrtf(125*125+125*125)<250);
    puts("start connectors: diagonal out/return for both zones, unchanged endpoints");
    return 0;
}
'''
with tempfile.TemporaryDirectory() as directory:
    source=Path(directory)/'start.c'; binary=Path(directory)/'start.exe'
    source.write_text(HARNESS+FUNC+SUITE,encoding='utf-8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I',
                    str(ROOT/'firmware/app'),'-I'+str(ROOT/'firmware/drivers/board'),str(source),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
