from build_profile import profile_flags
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
#include "../drivers/hmi_uart/optical_flow.h"
static unsigned flow_ok=1;
static uint32_t pwm_sample_millis(void) {return 100;}
void optical_flow_snapshot(FlowSample *s) {memset(s,0,sizeof(*s));s->valid=flow_ok;s->sequence=flow_ok?1:0;s->stamp_ms=100;s->valid_stamp_ms=100;s->status=100;}
void PID_stop_trace_dump(void) {}
void optical_flow_diagnostics(void) {}
void PID_test_log(const char *format,...) {(void)format;}
void PID_flow_test_status(float*x,float*y,unsigned*d) {*x=*y=0;*d=0;}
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
    p->token=(screen_step==1 || screen_step==3)?0:(screen_step==2 || screen_step==4?nonce-1:nonce);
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
    assert(presses==(FLOW_AXIS_AUTO_TEST && !FLOW_FORWARD_BACK_CALIBRATION?1:moves+1) && locked && screen_step==6); /* One validated screen start per move. */
    static float first_heading;
    if(moves==0) first_heading=fAngle[2];
    assert((FLOW_AXIS_AUTO_TEST ? yaw==first_heading : yaw==fAngle[2]) && speed==NAV_DISTANCE_TEST_SPEED);
    if(FLOW_FORWARD_BACK_CALIBRATION && FLOW_CALIBRATION_AXIS==2 && FLOW_AXIS_AUTO_TEST) {
        assert(f==0 && (moves==0 ? l<0:l>0)); /* Left first, then right. */
    }
    ++moves; error=moves==fail_move ? MOTION_POSITION_TIMEOUT:0;
    CarXYSteps steps=car_xy_steps(f*NAV_POSITION_FORWARD_PULSES_PER_MM/CAR_Y_PULSES_PER_MM,
                                 l*NAV_POSITION_LATERAL_PULSES_PER_MM/CAR_X_PULSES_PER_MM);
    for(unsigned i=0;i<4;i++) positions[address[i]-1]+=(int32_t)round(steps.wheel[i]*sign[i]*65536.0/NAV_POSITION_PULSES_PER_REV);
    fAngle[2]+=.25;
}
#include "route_path_profile.h"
uint8_t PID_car_move_path_with_work(const RoutePathPoint *points,unsigned count,
        float radius,float yaw,float speed,void (*work)(void),void (*arrival)(void)) {
    assert(count==2 && radius==NAV_CURVE_RADIUS_MM && speed==NAV_START_SPEED);
    assert(points[0].x==0 && points[0].y==0 && !work && !arrival);
    PID_car_move_distance(points[1].x,points[1].y,yaw,speed);
    return 1;
}
static unsigned curve_calls;
uint8_t PID_car_move_path_facing_with_corner(const RoutePathPoint *p,unsigned n,
        float radius,float yaw,float speed,unsigned corner,int direction,
        void (*work)(void),void (*arrival)(void)) {
    float h=yaw*.01745329252f;
    float leg=NAV_CURVE_DEBUG_STRAIGHT_MM+route_smooth_extent(radius);
    float entry_leg=leg-NAV_CURVE_DEBUG_TURN_ADVANCE_MM;
    assert(fabsf(entry_leg+leg-2*route_smooth_extent(radius)+1.5f*radius*ROUTE_PATH_HALF_PI-NAV_CURVE_DEBUG_TOTAL_MM)<.01f);
    assert(n==3 && radius==150 && speed==NAV_ROUTE_SPEED && !corner && direction==NAV_CURVE_DEBUG_DRIVE_DIRECTION);
    assert(!work && !arrival && presses==1 && locked);
    assert(fabsf(p[1].x-entry_leg*cosf(h))<.01f && fabsf(p[1].y+entry_leg*sinf(h))<.01f);
    assert(fabsf(p[2].x-p[1].x-NAV_CURVE_DEBUG_TURN_SIGN*leg*sinf(h))<.01f);
    assert(fabsf(p[2].y-p[1].y-NAV_CURVE_DEBUG_TURN_SIGN*leg*cosf(h))<.01f);
    ++curve_calls;fAngle[2]=yaw-90*NAV_CURVE_DEBUG_TURN_SIGN;return 1;
}
void PID_set_scan_vertex(unsigned vertex) {assert(vertex==0);}
#include "nav_distance_test.h"
'''
# The public getter declaration requires external linkage in the mock too.
prefix=prefix.replace('static unsigned PID_motion_error','unsigned PID_motion_error')
suite=r'''
int main(void) {
#if NAV_CURVE_DEBUG_MODE
    fAngle[2]=37;
    if(!setjmp(finished)) nav_distance_test_run();
    assert(curve_calls==1 && moves==0 && presses==1);
    assert(!strcmp(final_reason,"CURVE TEST DONE"));
    puts("isolated curve: one start, relative signed 90 geometry, stop and complete PASS");
    return 0;
#endif

    unsigned first=FLOW_FORWARD_BACK_CALIBRATION && FLOW_CALIBRATION_AXIS==2 ? 2:0;
    if(!setjmp(finished)) nav_distance_test_run();
    assert(moves==(FLOW_FORWARD_BACK_CALIBRATION?2:4) && presses==(FLOW_AXIS_AUTO_TEST && !FLOW_FORWARD_BACK_CALIBRATION?1:(FLOW_FORWARD_BACK_CALIBRATION?2:4)) && !strcmp(final_reason,"DISTANCE TEST DONE"));
    for(unsigned i=0;i<(FLOW_FORWARD_BACK_CALIBRATION?2U:4U);i++) {
        assert(nav_distance_test_records[i+first].completed && nav_distance_test_records[i+first].encoder_valid);
        assert(!nav_distance_test_records[i+first].motion_error);
        assert(fabs(nav_distance_test_records[i+first].yaw_end_deg-nav_distance_test_records[i+first].yaw_start_deg-.25)<.001);
    }
    assert(fabs((first ? (FLOW_AXIS_AUTO_TEST?1:-1)*nav_distance_test_records[0+first].encoder_lateral_mm : nav_distance_test_records[0].encoder_forward_mm)-NAV_DISTANCE_TEST_DISTANCE_MM*NAV_POSITION_FORWARD_PULSES_PER_MM/CAR_Y_PULSES_PER_MM)<1);
    assert(fabs((first ? (FLOW_AXIS_AUTO_TEST?1:-1)*nav_distance_test_records[1+first].encoder_lateral_mm : nav_distance_test_records[1].encoder_forward_mm)+NAV_DISTANCE_TEST_DISTANCE_MM*NAV_POSITION_FORWARD_PULSES_PER_MM/CAR_Y_PULSES_PER_MM)<1);
    if(!FLOW_FORWARD_BACK_CALIBRATION) {
    assert(fabs(nav_distance_test_records[2].encoder_lateral_mm+(FLOW_AXIS_AUTO_TEST?-1:1)*NAV_DISTANCE_TEST_DISTANCE_MM*NAV_POSITION_LATERAL_PULSES_PER_MM/CAR_X_PULSES_PER_MM)<1);
    assert(fabs(nav_distance_test_records[3].encoder_lateral_mm-(FLOW_AXIS_AUTO_TEST?-1:1)*NAV_DISTANCE_TEST_DISTANCE_MM*NAV_POSITION_LATERAL_PULSES_PER_MM/CAR_X_PULSES_PER_MM)<1);
    }
    moves=presses=0;fail_move=2;
    if(!setjmp(finished)) nav_distance_test_run();
    assert(moves==2 && !strcmp(final_reason,"TEST POS TIMEOUT"));
    moves=presses=0;imu_enabled=0;
    if(!setjmp(finished)) nav_distance_test_run();
    assert(moves==0 && !strcmp(final_reason,"TEST IMU MISSING"));
    if(FLOW_TEST_MODE==2 || FLOW_AXIS_AUTO_TEST) {
        imu_enabled=1;flow_ok=0;moves=presses=0;
        if(!setjmp(finished)) nav_distance_test_run();
        assert(moves==0 && !strcmp(final_reason,"FLOW NOT READY"));
    }
    puts("distance test: screen handshake, stale packet rejection, manual steps, four directions, preserved gains, encoder/yaw records, failure gates passed");
}
'''
for mode,auto,debug in ((0,0,0),(1,0,0),(2,0,0),(1,1,0),(2,1,0),(1,0,1)):
 with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
     code=Path(d)/'test.c';exe=Path(d)/'test.exe';code.write_text(prefix+suite)
     subprocess.run(['gcc']+profile_flags(d)+['-DBASIC_MOTION_ONLY=0','-DFLOW_TEST_MODE='+str(mode),'-DFLOW_AXIS_AUTO_TEST='+str(auto),'-DNAV_CURVE_DEBUG_MODE='+str(debug),'-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/motor'),'-I',str(ROOT/'firmware/drivers/board'),str(code),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
     subprocess.run([str(exe)],check=True)
