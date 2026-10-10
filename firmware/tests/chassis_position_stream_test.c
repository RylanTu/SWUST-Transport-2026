#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <math.h>
#define __CAN_H
#include "../app/navigation_config.h"
#define S_CPOS 10
static int32_t actual[4];
static uint32_t sequence[4];
static unsigned commands,syncs,respond=1,waited_ms,follow_after_ms;
static unsigned staggered;
static uint16_t commanded_speed[4];
static int32_t target[4];
static void delay_ms(unsigned ms) {
    waited_ms+=ms;
    if(follow_after_ms && waited_ms>=follow_after_ms)
        for(unsigned i=0;i<4;i++) actual[i]=(int32_t)round(target[i]*65536.0/NAV_POSITION_PULSES_PER_REV);
}
static uint32_t chassis_position_snapshot(uint8_t addr,int32_t *position)
{ *position=actual[addr-1];return sequence[addr-1]; }
static void Emm_V5_Read_Sys_Params(uint8_t addr,int param)
{ assert(addr>=1 && addr<=4 && param==S_CPOS);if(respond && (!staggered || (waited_ms/25)%4==(unsigned)(addr-1))) ++sequence[addr-1]; }
static void Emm_V5_Pos_Control(uint8_t addr,uint8_t dir,uint16_t speed,uint8_t accel,
                              uint32_t pulses,bool absolute,bool sync)
{
    assert(addr>=1 && addr<=4 && absolute && sync && accel==0);
    assert(speed>=1 && speed<=1000);
    target[addr-1]=dir ? -(int32_t)pulses:(int32_t)pulses;
    commanded_speed[addr-1]=speed;
    ++commands;
}
static void Emm_V5_Synchronous_motion(unsigned addr)
{ assert(addr==0);assert(commands==4*(syncs+1));++syncs; }
#include "../drivers/board/chassis_position_stream.h"

int main(void)
{
    unsigned i;
    for(i=0;i<4;i++) actual[i]=65536; /* Existing nonzero motor coordinates. */
    assert(chassis_stream_begin());
    chassis_stream_output(0,200,0,0,1000,100,0);
    /* First target looks ahead three ticks, not a 50 ms stop waypoint. */
    double first=200*NAV_HEADING_CONTROL_PERIOD_MS/200.0*CAR_Y_PULSES_PER_MM+
        100*NAV_POSITION_FORWARD_PULSES_PER_MM;
    assert(fabs(target[1]-(3200+first))<.51 && fabs(target[0]-(3200-first))<.51);
    for(unsigned t=NAV_HEADING_CONTROL_PERIOD_MS;t<1000;t+=NAV_HEADING_CONTROL_PERIOD_MS) chassis_stream_output(0,200,0,t,1000,fminf(100,1000-t-NAV_HEADING_CONTROL_PERIOD_MS),0);
    chassis_stream_output(0,0,0,1000,1000,0,0);
    for(i=0;i<4;i++) {
        double pulses=200*1000/200.0*CAR_Y_PULSES_PER_MM;
        assert(fabs(stream_travel[i]-pulses)<.01);
        assert(fabs(target[stream_address[i]-1]-(3200+stream_sign[i]*pulses))<.51);
        assert(commanded_speed[i]>10); /* Zero tail does not force speed 1. */
        actual[stream_address[i]-1]=(int32_t)round(stream_last[i]*65536.0/NAV_POSITION_PULSES_PER_REV);
    }
    assert(chassis_stream_finish());assert(!stream_active && !stream_finish_timeouts);
    assert(chassis_stream_begin());
    chassis_stream_output(0,0,12,0,50,0,0);
    if(NAV_HEADING_CONTROL_PERIOD_MS==25) chassis_stream_output(0,0,12,25,50,0,0);
    assert(stream_travel[0]==-32 && stream_travel[1]==32);
    assert(stream_travel[2]==-32 && stream_travel[3]==32);
    chassis_stream_output(0,0,12,50,50,0,0); /* No PID pulse beyond total duration. */
    assert(stream_travel[0]==-32);
    respond=0;
    assert(!chassis_stream_finish());assert(stream_finish_timeouts==1);
    assert(!chassis_stream_begin() && !stream_active && stream_feedback_fallbacks==1);
    respond=1;
    assert(chassis_stream_begin());
    {
        /* Catch-up is optional; default preserves wheel speed ratios. */
        double pulse=200*NAV_HEADING_CONTROL_PERIOD_MS/200.0*CAR_Y_PULSES_PER_MM;
        unsigned base=(unsigned)ceil(pulse*60000.0/NAV_HEADING_CONTROL_PERIOD_MS/NAV_POSITION_PULSES_PER_REV);
        unsigned wheel=0;
        stream_follow_error[wheel]=1000; /* Physical direction of wheel 2. */
        chassis_stream_output(0,200,0,0,1000,100,0);
        if(NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED)
            assert(commanded_speed[1]>base && commanded_speed[1]<=base+60);
        else assert(commanded_speed[1]==base);
        assert(fabs(target[1]-(stream_origin[0]+pulse+100*NAV_POSITION_FORWARD_PULSES_PER_MM))<.51);
        assert(commanded_speed[0]==base); /* Other wheel does not speed up. */
        /* Late arrival succeeds during the additional finite retry window. */
        waited_ms=0;follow_after_ms=NAV_POSITION_FINISH_TIMEOUT_MS+50;
        assert(chassis_stream_finish());
        assert(waited_ms>=follow_after_ms && !stream_active);
        follow_after_ms=0;
    }
    /* Each wheel replies on a different polling round: fresh replies must
     * accumulate instead of requiring all four in the same 25 ms window. */
    assert(chassis_stream_begin());
    for(i=0;i<4;i++) {
        stream_last[i]=(int32_t)round(stream_origin[i]);
        actual[stream_address[i]-1]=(int32_t)round(stream_last[i]*65536.0/NAV_POSITION_PULSES_PER_REV);
    }
    staggered=1;
    assert(chassis_stream_finish());
    assert(stream_finish_feedback_mask==15 && stream_finish_ready_mask==15);
    staggered=0;
    assert(chassis_stream_begin());
    stream_last[0]+=100;
    assert(!chassis_stream_finish()); /* Fresh feedback cannot hide real error. */
    assert(stream_finish_feedback_mask==15 && !(stream_finish_ready_mask&1));
    assert(fabs(stream_finish_error[0])>99);
    assert(chassis_stream_begin());
    for(i=0;i<4;i++) stream_last[i]=(int32_t)round(stream_origin[i])+11;
    assert(chassis_stream_finish()); /* ~1 mm residual must not freeze the route. */
    assert(chassis_stream_begin());
    for(i=0;i<4;i++) stream_last[i]=(int32_t)round(stream_origin[i])+17;
    assert(chassis_stream_finish()); /* This run's borderline 16.x pulse error. */
    assert(chassis_stream_begin());
    stream_last[3]=(int32_t)round(stream_origin[3])+33;
    assert(!chassis_stream_finish()); /* Deadline remains observable above tolerance. */
    assert(stream_finish_feedback_mask==15 && stream_finish_ready_mask==7);
    puts("position stream: signed origins, lookahead, integrated distance/PID, fresh feedback and bounded fallback passed");
    return 0;
}
