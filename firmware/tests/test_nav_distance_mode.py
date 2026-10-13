"""Exercise the standalone distance-test workflow without real hardware."""
from source_for_tests import prepare_test_headers
prepare_test_headers()
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
prefix=r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <setjmp.h>
#define __CAN_H
#include "robot_config.h"
#include "motion_status.h"
#define S_CPOS 10
static jmp_buf finished;
static unsigned presses,moves,sequence,wheel_sequence[4],fail_move,imu_enabled=1,feedback=1;
static int32_t positions[4];
static float fAcc[3],fGyro[3],fAngle[3];
static int match_stats;
static char final_reason[40];
static unsigned error;
static void delay_ms1(unsigned ms) {(void)ms;if(imu_enabled) ++sequence;}
typedef struct { uint8_t kind;uint16_t sequence,token;uint8_t start_zone;uint32_t obstacle_mask; } HMI_RoutePacket;
static unsigned nonce,locked,screen_step;
static void HMI_UnlockRouteConfig(void) {locked=0;screen_step=0;}
static void HMI_LockRouteConfig(void) {locked=1;++presses;}
static void hmi_number(const char *name,unsigned value) {if(!strcmp(name,"acknonce")) nonce=value;}
static int HMI_TakeRoutePacket(HMI_RoutePacket *p) {
    /* A stale frozen start before confirmation and one after request must be ignored. */
    static const unsigned kinds[6]={2,1,2,3,2,2};
    assert(!locked && screen_step<6);
    p->kind=kinds[screen_step];p->sequence=12;p->start_zone=2;p->obstacle_mask=0;
    p->token=screen_step==1?0:(screen_step==2 || screen_step==4?nonce-1:nonce);
    ++screen_step;return 1;
}
static uint32_t imu_angle_sequence(void) {return sequence;}
static void imu_scan(float*a,float*g,float*f) {(void)a;(void)g;(void)f;}
static uint32_t chassis_position_snapshot(unsigned addr,int32_t *p) {*p=positions[addr-1];return wheel_sequence[addr-1];}
static void Emm_V5_Read_Sys_Params(unsigned addr,int param) {assert(param==S_CPOS);if(feedback) ++wheel_sequence[addr-1];}
static void car_move(int x,int y,int w) {assert(x==0 && y==0 && w==0);}
static void hmi_command(const char*s) {(void)s;}
static void hmi_show_stats(const void*p,const char*s) {(void)p;(void)s;}
static void hmi_set_text(const char*p,const char*s) {(void)p;(void)s;}
static void safe_stop(const void*p,const char*s) {(void)p;snprintf(final_reason,sizeof(final_reason),"%s",s);longjmp(finished,1);}
static unsigned PID_motion_error(void) {return error;}
#include "car_xy_steps.h"
static void PID_car_move_distance(float f,float l,float yaw,float speed) {
    static const unsigned address[4]={2,1,3,4};static const int sign[4]={1,-1,1,-1};
    assert(presses==moves+1 && locked && screen_step==6); /* One validated screen start per move. */
    assert(yaw==fAngle[2] && speed==NAV_DISTANCE_TEST_SPEED);
    ++moves; error=moves==fail_move ? MOTION_POSITION_TIMEOUT:0;
    CarXYSteps steps=car_xy_steps(f*NAV_POSITION_FORWARD_PULSES_PER_MM/CAR_Y_PULSES_PER_MM,
                                 l*NAV_POSITION_LATERAL_PULSES_PER_MM/CAR_X_PULSES_PER_MM);
    for(unsigned i=0;i<4;i++) positions[address[i]-1]+=(int32_t)round(steps.wheel[i]*sign[i]*65536.0/NAV_POSITION_PULSES_PER_REV);
    fAngle[2]+=.25;
}
#include "nav_distance_test.h"
'''
# The public getter declaration requires external linkage in the mock too.
prefix=prefix.replace('static unsigned PID_motion_error','unsigned PID_motion_error')
suite=r'''
int main(void) {
    if(!setjmp(finished)) nav_distance_test_run();
    assert(moves==4 && presses==4 && !strcmp(final_reason,"DISTANCE TEST DONE"));
    for(unsigned i=0;i<4;i++) {
        assert(nav_distance_test_records[i].completed && nav_distance_test_records[i].encoder_valid);
        assert(!nav_distance_test_records[i].motion_error);
        assert(fabs(nav_distance_test_records[i].yaw_end_deg-nav_distance_test_records[i].yaw_start_deg-.25)<.001);
    }
    assert(fabs(nav_distance_test_records[0].encoder_forward_mm-1000*NAV_POSITION_FORWARD_PULSES_PER_MM/CAR_Y_PULSES_PER_MM)<1);
    assert(fabs(nav_distance_test_records[1].encoder_forward_mm+1000*NAV_POSITION_FORWARD_PULSES_PER_MM/CAR_Y_PULSES_PER_MM)<1);
    assert(fabs(nav_distance_test_records[2].encoder_lateral_mm+1000*NAV_POSITION_LATERAL_PULSES_PER_MM/CAR_X_PULSES_PER_MM)<1);
    assert(fabs(nav_distance_test_records[3].encoder_lateral_mm-1000*NAV_POSITION_LATERAL_PULSES_PER_MM/CAR_X_PULSES_PER_MM)<1);
    moves=presses=0;fail_move=2;
    if(!setjmp(finished)) nav_distance_test_run();
    assert(moves==2 && !strcmp(final_reason,"TEST POS TIMEOUT"));
    moves=presses=0;imu_enabled=0;
    if(!setjmp(finished)) nav_distance_test_run();
    assert(moves==0 && !strcmp(final_reason,"TEST IMU MISSING"));
    puts("distance test: screen handshake, stale packet rejection, manual steps, four directions, preserved gains, encoder/yaw records, failure gates passed");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
    code=Path(d)/'test.c';exe=Path(d)/'test.exe';code.write_text(prefix+suite)
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/motor'),'-I',str(ROOT/'firmware/drivers/board'),str(code),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
