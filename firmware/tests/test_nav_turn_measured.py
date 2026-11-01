"""Check production nav_turn against measured yaw, including repeated targets."""
from source_for_tests import read_main
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
source = read_main(ROOT/'firmware/app/main.c')
start = source.index('static uint8_t nav_turn_checked(float yaw)\n{')
end = source.index('static void nav_face_arrival(Station target)\n{',start)
function = source[start:end]
harness = r'''
#include <assert.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include "robot_config.h"
#define STATION_HEADING_TOLERANCE_DEG 0.3f
#define USART2 0
#define USART_IT_RXNE 0
#define ENABLE 1
static float nav_heading_target,fAcc[3],fGyro[3],fAngle[3],last_tolerance;
static int match_stats,calls,last_mode;
static int force_heading_failure,degraded;
static unsigned PID_motion_feedback_degraded(void){return degraded;}
static float initial_error,initial_last_error;
static float residual;
static struct { float integral,error,lastError; } mypid;
static float station_heading_error(float measured) {
    float error=nav_heading_target-measured;
    while(error>180)error-=360;
    while(error< -180)error+=360;
    return error;
}
static void Serial_SendString(const char *text) {(void)text;}

static void imu_scan(float *a,float *g,float *angle) {(void)a;(void)g;(void)angle;}
static void USART_ITConfig(int u,int it,int enable) {(void)u;(void)it;(void)enable;}
static void delay_ms1(int ms) {(void)ms;}
static void safe_stop(const void *stats,const char *why) {(void)stats;(void)why;assert(0);}
static void PID_move(int x,int y,int w,int duration,float yaw,int mode) {
    (void)x;(void)y;(void)w;(void)duration;
    ++calls;last_mode=mode;
    initial_error=mypid.error;initial_last_error=mypid.lastError;fAngle[2]=yaw+residual;
}
static uint8_t station_heading_ready_limit(float tolerance) {
    last_tolerance=tolerance;
    return !force_heading_failure && fabsf(station_heading_error(fAngle[2]))<=tolerance;
}
'''
suite = r'''
int main(void) {
    nav_heading_target=0;fAngle[2]=-3;calls=0;
    nav_turn(0);
    assert(calls==1 && fAngle[2]==0 && last_tolerance==NAV_ROAD_HEADING_TOLERANCE_DEG);
    calls=0;fAngle[2]=.08f;nav_turn(0);assert(calls==0);
    calls=0;fAngle[2]=.2f;nav_turn(0);assert(calls==1);
    calls=0;fAngle[2]=1.5f;nav_turn(0);assert(calls==1);
    calls=0;nav_heading_target=90;fAngle[2]=0;nav_turn(90);
    assert(calls==1 && fAngle[2]==90 && last_tolerance==.3f);
    /* Attempt fine control at .2 deg, but accept stable .2 after bounded attempts. */
    calls=0;nav_heading_target=0;fAngle[2]=0;residual=.2f;
    assert(nav_turn_checked(90));assert(calls==2 && last_mode==3);
    residual=.4f;calls=0;nav_heading_target=0;fAngle[2]=0;
    assert(!nav_turn_checked(90));assert(calls==2);
    residual=0;
    calls=0;nav_heading_target=180;fAngle[2]=-180;nav_turn(180);assert(calls==0);
    calls=0;nav_heading_target=0;fAngle[2]=0;nav_turn(180);
    assert(calls==1 && last_mode==5);
    /* A station turn must discard the previous translation PID error. */
    calls=0;nav_heading_target=0;fAngle[2]=0;mypid.error=-7;mypid.lastError=-8;
    nav_turn(90);
    assert(calls==1 && last_mode==0 && initial_error==90 && initial_last_error==90);
    calls=0;nav_heading_target=0;fAngle[2]=0;mypid.error=7;mypid.lastError=8;
    nav_turn(-90);
    assert(calls==1 && last_mode==0 && initial_error==-90 && initial_last_error==-90);
    force_heading_failure=1;nav_heading_target=0;fAngle[2]=0;
    assert(nav_turn_checked(90)==0); /* Alignment may retry instead of blocking. */
    force_heading_failure=0;fAngle[2]=NAN;
    assert(nav_turn_checked(0)==1); /* Invalid feedback logs and continues. */
    degraded=1;force_heading_failure=1;fAngle[2]=0;assert(nav_turn_checked(90));
    puts("nav turn: seeded PID, measured yaw and half-turn preserved; alignment turn failure returns");
    return 0;
}
'''
with tempfile.TemporaryDirectory() as directory:
    code=Path(directory)/'turn.c'; binary=Path(directory)/'turn.exe'
    code.write_text(harness+function+suite,encoding='utf-8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I',str(ROOT/'firmware/app'),
                    str(code),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
