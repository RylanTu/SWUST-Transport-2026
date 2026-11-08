"""生产路径函数离线回归：四个转向、前后行驶、理想/落后/超前反馈。"""
from pathlib import Path
import subprocess, tempfile
from source_for_tests import c_function, prepare_test_headers
from build_profile import profile_flags
root=Path(__file__).resolve().parents[2]
prepare_test_headers()
s=(root/'firmware/drivers/board/pid.c').read_text(encoding='utf8')
fixture=(root/'firmware/tests/chassis_position_stream_test.c').read_text(encoding="utf8").split('int main(void)')[0]
fixture=fixture.replace('"../app/', '"').replace('"../drivers/board/', '"')
harness=r'''
#define plan_tick_ms motion_tick_ms
static unsigned common_active;
static float common_preview_end;

#include "route_facing_profile.h"
#include "route_curve_profile.h"
#ifndef HISTORICAL_PROFILE
#define HISTORICAL_PROFILE 0
#endif
static unsigned real_time,delay_time,route_ramp_ms,route_brake_ms;
static float vx,vy;
static int route_path_active,route_curve_active,route_path_face_heading,route_path_drive_direction=1;
static float route_path_fixed_start_mm;
static unsigned motion_tick_ms=NAV_HEADING_CONTROL_PERIOD_MS;
static RoutePathProfile route_path;
static RouteFeedProfile route_feed;
static float curve_total_mm,curve_first_mm,curve_second_mm,curve_radius_mm;
static float curve_first_x,curve_first_y,curve_second_x,curve_second_y;
static unsigned curve_total_ms,curve_ramp_ms;
'''
functions=''.join(c_function(s,n) for n in ('navigation_route_step','navigation_planned_wheel_step','navigation_wheel_preview'))
suite=r'''
int main(void) {
    unsigned clipped_count=0,legacy_wrong=0;
    for(int direction=-1;direction<=1;direction+=2)
    for(int side=-1;side<=1;side+=2)
    for(int lag=-200;lag<=200;lag+=200) {
        RoutePathPoint points[3]={{0,0},{1400,0},{1400,side*1400}};
        assert(route_path_build(&route_path,points,3,150));
        route_path_upgrade_motion_adjusted(&route_path,direction,0,NAV_CURVE_DISTANCE_COMP_ENABLED,0,0,0);
        assert(route_feed_build_scan_corner_soft(&route_feed,&route_path,NAV_ROUTE_SPEED,HISTORICAL_PROFILE ? 70 : NAV_CURVE_SPEED,
            HISTORICAL_PROFILE ? 900 : NAV_ROUTE_RAMP_MS,0,NAV_CENTER_CURVE_SPEED,0,NAV_QR_SPEED,HISTORICAL_PROFILE ? 600 : NAV_ROUTE_BRAKE_MS,
            NAV_CENTER_CURVE_BRAKE_MS,NAV_CENTER_CURVE_RAMP_MS));
        route_path_active=route_path_face_heading=1;route_path_drive_direction=direction;
        delay_time=(unsigned)ceilf(route_feed.total_ms);
        memset(actual,0,sizeof(actual));assert(chassis_stream_begin());
        double expected[4]={0};
        for(real_time=0;real_time<delay_time;real_time+=motion_tick_ms) {
            double step[4],future[4],before[4];float a=fminf(real_time+motion_tick_ms,delay_time);
            navigation_planned_wheel_step(real_time,a,step);
            navigation_planned_wheel_step(a,fminf(real_time+150,delay_time),future);
            for(unsigned i=0;i<4;i++) {
                before[i]=stream_origin[i]+stream_sign[i]*stream_travel[i];
                actual[stream_address[i]-1]=(int32_t)round((before[i]-lag)*65536/3200);
                ++sequence[stream_address[i]-1];expected[i]+=step[i];
                if(step[i]*future[i]<-1) legacy_wrong++;
            }
            waited_ms=real_time;navigation_wheel_preview();
            int planned_direction[4];
            for(unsigned i=0;i<4;i++) {
                int direction=wheel_preview_direction(stream_sign[i]*step[i]);
                if(direction) assert(stream_motion_direction[i]==direction);
                planned_direction[i]=stream_motion_direction[i];
            }
            WheelPreview p=stream_wheel_preview;
            for(unsigned j=1;j<4;j++) assert(p.horizon_ms[j]==p.horizon_ms[0]);
            for(unsigned i=0;i<4;i++) {
                assert(step[i]*p.offset[i]>=-0.001);
                if(p.clipped&(1U<<i)) clipped_count++;
            }
            double f=(step[0]+step[1]+step[2]+step[3])/4;
            double l=(step[0]-step[1]-step[2]+step[3])/4;
            double r=(-step[0]+step[1]-step[2]+step[3])/4;
            float dt=a-real_time;
            chassis_stream_output(l*200/dt/CAR_X_PULSES_PER_MM,f*200/dt/CAR_Y_PULSES_PER_MM,
                r*60000/dt/3200,real_time,delay_time,0,0,0);
            for(unsigned i=0;i<4;i++) {
                assert(stream_motion_direction[i]==planned_direction[i]);
                assert(fabs(stream_travel[i]-expected[i])<.1);
                assert(fabs(stream_last[i]-(stream_origin[i]+stream_sign[i]*(stream_travel[i]+p.offset[i])))<.51);
                if(stream_preview_guard_mask&(1U<<i)) assert(stream_preview_feedback_mask&(1U<<i));
                if(HISTORICAL_PROFILE && motion_tick_ms==25 && direction==1 && side==1 && lag==0 && real_time==2000 && i==1)
                {
                    assert(fabs(step[i]-9.062702)<.001);
                    assert(fabs(step[i]+future[i]+33.202252)<.001);
                    printf("t2000 W%u current=%.6f legacy=%.6f clipped=%.6f rpm=%u horizon=%.1f\n",
                        stream_address[i],step[i],future[i],p.offset[i],commanded_speed[stream_address[i]-1],p.horizon_ms[i]);
                }
            }
        }
        chassis_stream_output(0,0,0,delay_time,delay_time,0,0,0);
        for(unsigned i=0;i<4;i++) assert(fabs(stream_last[i]-stream_sign[i]*expected[i])<.6);
    }
    assert(clipped_count>0 && legacy_wrong>0);
    assert(wheel_preview_limit(100,0,95,100,7,1,3200,60)>7);
    assert(wheel_preview_limit(100,200,95,100,7,1,3200,60)>7);
    assert(wheel_preview_limit(100,0,95,100,7,0,3200,60)<=7);
    assert(wheel_preview_limit(100,100,95,100,7,1,3200,60)==1);
    /* 过期反馈只触发诊断，不拿旧CPOS加速追赶、不停止整车。 */
    {
        double d[4]={1,1,1,1};
        assert(chassis_stream_begin());
        for(unsigned i=0;i<4;i++) stream_sample_tick[i]=waited_ms-101U;
        wheel_preview_begin(&stream_wheel_preview,d,25);
        stream_wheel_preview.clipped=15;stream_wheel_preview_valid=1;
        unsigned old_commands=commands;
        chassis_stream_output(0,20,0,0,1000,0,0,0);
        assert(stream_preview_guard_mask==15 && stream_preview_feedback_mask==0);
        assert(commands==old_commands+4);
    }
    /* 25ms结束后先前进再回退、净位移仍为正，也必须检测到首次换向。 */
    {
        WheelPreview p;double d[4]={1,1,1,1};wheel_preview_begin(&p,d,25);
        d[0]=10;wheel_preview_append(&p,d,30);
        d[0]=-2;wheel_preview_append(&p,d,35);
        d[0]=100;wheel_preview_append(&p,d,40);
        assert(p.clipped==15 && p.offset[0]==10 && p.horizon_ms[0]==30);
        for(unsigned j=1;j<4;j++) assert(p.offset[j]==1 && p.horizon_ms[j]==30);
    }
    /* 普通直线和平移的完整预览不变；末周期不足一个控制周期仍只积分一次。 */
    route_path_active=0;route_curve_active=0;
    delay_time=1613;route_ramp_ms=900;route_brake_ms=600;
    for(int axis=0;axis<2;axis++) for(int direction=-1;direction<=1;direction+=2) {
        vx=axis?200*direction:0;vy=axis?0:200*direction;
        for(real_time=0;real_time<delay_time;real_time+=motion_tick_ms) {
            double full[4];
            navigation_planned_wheel_step(fminf(real_time+motion_tick_ms,delay_time),wheel_preview_end(real_time,delay_time,motion_tick_ms,150,route_brake_ms),full);
            navigation_wheel_preview();assert(!stream_wheel_preview.clipped);
            for(unsigned i=0;i<4;i++) assert(fabs(stream_wheel_preview.offset[i]-full[i])<.001);
        }
    }
    printf("PASS: %u clipped previews, %u legacy conflicts; final pulse totals unchanged\n",clipped_count,legacy_wrong);
}
'''
with tempfile.TemporaryDirectory() as directory:
    c=Path(directory)/'reversal.c';exe=Path(directory)/'reversal.exe'
    c.write_text(fixture+harness+functions+suite,encoding='utf8')
    # 同时保留旧900/600ms下的精确复现值及当前缓启停时序的完整目标/限速验证。
    for tick,historical in ((20,0),(25,0),(25,1)):
        switches=dict(FLOW_TEST_MODE=0)
        if historical:
            switches['NAV_CURVE_DISTANCE_COMP_ENABLED']=1  # 历史精确复现采用当时的补偿配置。
        flags=profile_flags(directory,**switches)
        subprocess.run(['gcc',f'-DHISTORICAL_PROFILE={historical}',f'-DNAV_HEADING_CONTROL_PERIOD_MS={tick}','-std=c99','-Wall','-Werror','-Wno-unused-function','-Wno-unused-variable',
                        '-I',str(root/'firmware/app'),'-I',str(root/'firmware/drivers/board'),
                        *flags,str(c),'-lm','-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)
