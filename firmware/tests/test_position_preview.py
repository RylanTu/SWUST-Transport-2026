"""Run the production route preview and wheel targets through braking/bends."""
from pathlib import Path
import subprocess
import tempfile

root=Path(__file__).resolve().parents[2]
pid=(root/'firmware/drivers/board/pid.c').read_text(encoding='utf-8')
start=pid.index('static void navigation_plan_position(') if 'static void navigation_plan_position(' in pid else pid.index('static void navigation_preview(')
from source_for_tests import c_function, prepare_test_headers
prepare_test_headers()
preview=c_function(pid,'navigation_route_step')+c_function(pid,'navigation_preview')
start=pid.index('static uint32_t translation_imu_sequence')
heading=pid[start:pid.index('\n#if NAV_TRANSLATION_CONTROL_MODE',start)]
fixture=(root/'firmware/tests/chassis_position_stream_test.c').read_text()
fixture=fixture[:fixture.index('int main(void)')]
fixture=fixture.replace('"../app/', '"').replace('"../drivers/board/', '"')
harness=r'''
#define plan_tick_ms motion_tick_ms

#include "motion_status.h"
#include "heading_pd.h"
#include "pid_angle_error.h"
#include "turn_pd.h"
#include "route_facing_profile.h"
#include "route_curve_profile.h"
#include "route_path_profile.h"
#include "route_feed_profile.h"
static unsigned real_time,delay_time,route_ramp_ms,route_brake_ms;
static int vx,vy,route_path_active,route_curve_active,route_path_face_heading,route_path_drive_direction=1,center_cross_heading;
static float route_path_fixed_start_mm,targetValue;
static unsigned motion_tick_ms=NAV_HEADING_CONTROL_PERIOD_MS,motion_error;
static RoutePathProfile route_path;
static RouteFeedProfile route_feed;
static float curve_total_mm,curve_first_mm,curve_second_mm,curve_radius_mm;
static float curve_first_x,curve_first_y,curve_second_x,curve_second_y;
static unsigned curve_total_ms,curve_ramp_ms;
static unsigned imu_sequence,now;
static float fAngle[3];
static struct { float output,kp,kd,maxOutput; } heading_pid;
static uint32_t imu_angle_sequence(void) { return imu_sequence; }
static uint32_t pwm_millis(void) { return now; }
static void imu_yaw_sample(float*a,uint32_t*s,uint32_t*t){*a=fAngle[2];*s=imu_sequence;*t=now;}
'''
suite=r'''
static void braking(int direction) {
    for(unsigned i=0;i<4;i++) actual[i]=0;
    assert(chassis_stream_begin());
    delay_time=600;route_ramp_ms=1;route_brake_ms=600;vy=direction*200;vx=0;
    float rounding=0,pf,pl;
    for(real_time=0;real_time<=600;real_time+=NAV_HEADING_CONTROL_PERIOD_MS) {
        float a=route_stop_progress_ms(real_time,600,1,600);
        float b=route_stop_progress_ms(real_time+NAV_HEADING_CONTROL_PERIOD_MS,600,1,600);
        float command=vy*(b-a)/NAV_HEADING_CONTROL_PERIOD_MS+rounding;
        int rpm=(int)roundf(command);rounding=command-rpm;
        navigation_preview(&pf,&pl);
        chassis_stream_output(0,rpm,0,real_time,600,pf,pl,0);
        /* No target outside the endpoint, allowing quantization of this tick. */
        double endpoint=route_stop_progress_ms(600,600,1,600)*2.5f/NAV_FORWARD_DISTANCE_SCALE*NAV_POSITION_FORWARD_PULSES_PER_MM;
        assert(direction*target[1]<=endpoint+2);
        float expected=route_stop_progress_ms(wheel_preview_end(real_time,600,motion_tick_ms,150,route_brake_ms),600,1,600)*2.5f/NAV_FORWARD_DISTANCE_SCALE*NAV_POSITION_FORWARD_PULSES_PER_MM;
        assert(fabs(direction*target[1]-expected)<2);
    }
    route_ramp_ms=0;
}
static unsigned hold_calls;
static int hold(void) {
    ++hold_calls;
    for(unsigned i=0;i<4;i++)
        actual[stream_address[i]-1]=(int32_t)round(stream_last[i]*65536.0/NAV_POSITION_PULSES_PER_REV);
    return hold_calls>=3;
}
int main(void) {
    /* 横移两种入口必须使用相同P；前后、斜移和弯道不得误用。 */
    heading_pid.kp=3;heading_pid.kd=6;heading_pid.maxOutput=30;
    vx=1;vy=0;
    assert(fabsf(translation_heading_output(1,0)-NAV_LATERAL_HEADING_KP)<.001f);
    RoutePathPoint lateral_points[2]={{0,0},{0,1000}};
    assert(route_path_build(&route_path,lateral_points,2,150));
    route_path_active=1;vx=vy=1;
    assert(fabsf(translation_heading_output(1,0)-NAV_LATERAL_HEADING_KP)<.001f);
    RoutePathPoint diagonal_points[2]={{0,0},{100,1000}};
    assert(route_path_build(&route_path,diagonal_points,2,150));
    assert(fabsf(translation_heading_output(1,0)-3)<.001f);
    RoutePathPoint forward_points[2]={{0,0},{1000,0}};
    assert(route_path_build(&route_path,forward_points,2,150));
    assert(fabsf(translation_heading_output(1,0)-3)<.001f);
    route_path_active=0;vx=vy=0;
    heading_pd_reset(&translation_pd,0);
    heading_pid_sequence=0; assert(PID_motion_error()==MOTION_OK);
    imu_sequence=1;now=0;assert(translation_heading_valid());
    now=waited_ms=249;assert(translation_heading_valid());
    now=waited_ms=251;heading_pid.output=40;assert(!translation_heading_valid() && heading_pid.output==0);
    imu_sequence=2;assert(translation_heading_valid());
    fAngle[2]=NAN;assert(!translation_heading_valid());fAngle[2]=0;
    braking(1);braking(-1);
    RoutePathPoint points[3]={{0,0},{500,0},{500,500}};
    assert(route_path_build(&route_path,points,3,100));
    assert(route_feed_build_scan_braking(&route_feed,&route_path,200,100,300,1,60,0,130,600));
    route_path_active=1;delay_time=(unsigned)ceilf(route_feed.total_ms);
    for(real_time=0;real_time<delay_time;real_time+=NAV_HEADING_CONTROL_PERIOD_MS) {
        float pf,pl,x0,y0,x1,y1;
        navigation_preview(&pf,&pl);
        route_path_position_adjusted(&route_path,route_feed_distance(&route_feed,fminf(real_time+NAV_HEADING_CONTROL_PERIOD_MS,delay_time)),NAV_CURVE_TRACK_OFFSET_MM,&x0,&y0);
        route_path_position_adjusted(&route_path,route_feed_distance(&route_feed,wheel_preview_end(real_time,delay_time,motion_tick_ms,150,NAV_ROUTE_BRAKE_MS)),NAV_CURVE_TRACK_OFFSET_MM,&x1,&y1);
        assert(fabsf(pf-(x1-x0))<.001f);
        assert(fabsf(pl-(y1-y0))<.001f);
    }
    /* Unknown future yaw is not extrapolated along with the path preview. */
    assert(chassis_stream_begin());
    chassis_stream_output(0,0,12,0,1000,0,0,0);
    assert(fabs(stream_travel[0]+12*NAV_POSITION_PULSES_PER_REV*NAV_HEADING_CONTROL_PERIOD_MS/60000.0)<.01 && target[1]==(int)round(stream_travel[0]));
    stream_hold_heading=hold;
    chassis_stream_finish();assert(hold_calls>=3 && !stream_finish_timeouts);
    puts("preview: forward/reverse braking stays at planned targets, curved preview follows geometry, yaw is measured only, finish keeps heading active");
}
'''
with tempfile.TemporaryDirectory() as directory:
    c=Path(directory)/'preview.c';exe=Path(directory)/'preview.exe'
    c.write_text(fixture+harness+heading+preview+suite,encoding='utf-8')
    subprocess.run(['gcc','-std=c99','-DCHASSIS_TEST_CUSTOM_IMU','-Wall','-Wextra','-Wno-unused-function','-Werror','-Wno-unused-variable','-Wno-sign-compare','-Wno-unused-function','-I',str(root/'firmware/app'),'-I',str(root/'firmware/drivers/board'),str(c),str(root/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
