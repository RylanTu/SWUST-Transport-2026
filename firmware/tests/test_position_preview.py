"""Run the production route preview and wheel targets through braking/bends."""
from pathlib import Path
import subprocess
import tempfile

root=Path(__file__).resolve().parents[2]
pid=(root/'firmware/drivers/board/pid.c').read_text(encoding='utf-8')
start=pid.index('static void navigation_plan_position(') if 'static void navigation_plan_position(' in pid else pid.index('static void navigation_preview(')
preview=pid[start:pid.index('\n#endif',start)]
start=pid.index('static uint32_t translation_imu_sequence')
heading=pid[start:pid.index('\n#if NAV_TRANSLATION_CONTROL_MODE',start)]
# This fixture exercises translation only; stationary-turn state is unrelated.
heading='\n'.join(line for line in heading.splitlines() if not any(
    name in line for name in ('static TurnPD rotation_pd;', 'static uint8_t rotation_pd_active;',
                              'static uint32_t rotation_sample_stamp;')))

fixture=(root/'firmware/tests/chassis_position_stream_test.c').read_text()
fixture=fixture[:fixture.index('int main(void)')]
fixture=fixture.replace('"../app/', '"').replace('"../drivers/board/', '"')
harness=r'''
#include "motion_status.h"
#include "heading_pd.h"
#include "route_curve_profile.h"
#include "route_path_profile.h"
#include "route_feed_profile.h"
static unsigned real_time,delay_time,route_ramp_ms,route_brake_ms;
static unsigned motion_tick_ms=NAV_HEADING_CONTROL_PERIOD_MS;
static int vx,vy,route_path_active,route_curve_active;
static RoutePathProfile route_path;
static RouteFeedProfile route_feed;
static float curve_total_mm,curve_first_mm,curve_second_mm,curve_radius_mm;
static float curve_first_x,curve_first_y,curve_second_x,curve_second_y;
static unsigned curve_total_ms,curve_ramp_ms;
static unsigned imu_sequence,now;
static float fAngle[3];
static void imu_yaw_sample(float *y,uint32_t *seq,uint32_t *stamp) {
    static uint32_t last,received;
    if(last!=imu_sequence) {last=imu_sequence;received=now;}
    *y=fAngle[2];*seq=imu_sequence;*stamp=received;
}

static struct { float output; } heading_pid;
static uint32_t imu_angle_sequence(void) { return imu_sequence; }
static uint32_t pwm_sample_millis(void) { return now; }
'''
suite=r'''
static void braking(int direction) {
    for(unsigned i=0;i<4;i++) actual[i]=0;
    assert(chassis_stream_begin());
    delay_time=600;route_ramp_ms=1;route_brake_ms=600;vy=direction*200;vx=0;
    float rounding=0,pf,pl;
    for(real_time=0;real_time<=600;real_time+=motion_tick_ms) {
        float a=route_stop_progress_ms(real_time,600,1,600);
        float b=route_stop_progress_ms(real_time+motion_tick_ms,600,1,600);
        float command=vy*(b-a)/motion_tick_ms+rounding;
        int rpm=(int)roundf(command);rounding=command-rpm;
        navigation_preview(&pf,&pl);
        chassis_stream_output(0,rpm,0,real_time,600,pf,pl);
        /* No target outside the endpoint, allowing quantization of this tick. */
        double endpoint=route_stop_progress_ms(600,600,1,600)*2.5f/NAV_FORWARD_DISTANCE_SCALE*NAV_POSITION_FORWARD_PULSES_PER_MM;
        assert(direction*target[1]<=endpoint+2);
        float expected=route_stop_progress_ms(fminf(real_time+150,600),600,1,600)*2.5f/NAV_FORWARD_DISTANCE_SCALE*NAV_POSITION_FORWARD_PULSES_PER_MM;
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
    heading_pd_reset(&translation_pd,0);
    heading_pid_sequence=0; assert(PID_motion_error()==MOTION_OK);
    imu_sequence=1;now=0;assert(translation_heading_valid());
    now=249;assert(translation_heading_valid());
    now=251;heading_pid.output=40;assert(!translation_heading_valid() && heading_pid.output==0);
    imu_sequence=2;assert(translation_heading_valid());
    fAngle[2]=NAN;assert(!translation_heading_valid());fAngle[2]=0;
    braking(1);braking(-1);
    RoutePathPoint points[3]={{0,0},{500,0},{500,500}};
    assert(route_path_build(&route_path,points,3,100));
    assert(route_feed_build_scan_braking(&route_feed,&route_path,200,100,300,1,60,0,130,600));
    route_path_active=1;delay_time=(unsigned)ceilf(route_feed.total_ms);
    for(real_time=0;real_time<delay_time;real_time+=motion_tick_ms) {
        float pf,pl,x0,y0,x1,y1;
        navigation_preview(&pf,&pl);
        route_path_position_adjusted(&route_path,route_feed_distance(&route_feed,fminf(real_time+motion_tick_ms,delay_time)),20,&x0,&y0);
        route_path_position_adjusted(&route_path,route_feed_distance(&route_feed,fminf(real_time+150,delay_time)),20,&x1,&y1);
        assert(fabsf(pf-(x1-x0))<.001f);
        assert(fabsf(pl-(y1-y0))<.001f);
    }
    /* Unknown future yaw is not extrapolated along with the path preview. */
    assert(chassis_stream_begin());
    chassis_stream_output(0,0,12,0,1000,0,0);
    assert(stream_travel[0]==-32*NAV_HEADING_CONTROL_PERIOD_MS/50.0 && target[1]==-32*NAV_HEADING_CONTROL_PERIOD_MS/50);
    stream_hold_heading=hold;
    chassis_stream_finish();assert(hold_calls==3 && !stream_finish_timeouts);
    puts("preview: forward/reverse braking stays at planned targets, curved preview follows geometry, yaw is measured only, finish keeps heading active");
}
'''
with tempfile.TemporaryDirectory() as directory:
    c=Path(directory)/'preview.c';exe=Path(directory)/'preview.exe'
    c.write_text(fixture+harness+heading+preview+suite,encoding='utf-8')
    for period in (25,50):
     subprocess.run(['gcc','-std=c99','-DNAV_HEADING_CONTROL_PERIOD_MS='+str(period),'-Wall','-Wextra','-Wno-unused-function','-Werror','-I',str(root/'firmware/app'),'-I',str(root/'firmware/drivers/board'),str(c),'-lm','-o',str(exe)],check=True)
     subprocess.run([str(exe)],check=True)
