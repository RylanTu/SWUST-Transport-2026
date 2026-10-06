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
static unsigned commands,syncs,respond=1;
static uint16_t commanded_speed[4];
static int32_t target[4];
static void delay_ms(unsigned ms) { (void)ms; }
static uint32_t chassis_position_snapshot(uint8_t addr,int32_t *position)
{ *position=actual[addr-1];return sequence[addr-1]; }
static void Emm_V5_Read_Sys_Params(uint8_t addr,int param)
{ assert(addr>=1 && addr<=4 && param==S_CPOS);if(respond) ++sequence[addr-1]; }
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
    assert(target[1]>3200+1400 && target[0]<3200-1400);
    for(unsigned t=50;t<1000;t+=50) chassis_stream_output(0,200,0,t,1000,fminf(100,1000-t-50),0);
    chassis_stream_output(0,0,0,1000,1000,0,0);
    for(i=0;i<4;i++) {
        double pulses=200*.25*2.5/NAV_FORWARD_DISTANCE_SCALE*CAR_Y_PULSES_PER_MM*20;
        assert(fabs(stream_travel[i]-pulses)<.01);
        assert(fabs(target[stream_address[i]-1]-(3200+stream_sign[i]*pulses))<.51);
        assert(commanded_speed[i]>10); /* Zero tail does not force speed 1. */
        actual[stream_address[i]-1]=(int32_t)round(stream_last[i]*65536.0/NAV_POSITION_PULSES_PER_REV);
    }
    chassis_stream_finish();assert(!stream_active && !stream_finish_timeouts);
    assert(chassis_stream_begin());
    chassis_stream_output(0,0,12,0,50,0,0);
    assert(stream_travel[0]==-32 && stream_travel[1]==32);
    assert(stream_travel[2]==-32 && stream_travel[3]==32);
    chassis_stream_output(0,0,12,50,50,0,0); /* No PID pulse beyond total duration. */
    assert(stream_travel[0]==-32);
    respond=0;
    chassis_stream_finish();assert(stream_finish_timeouts==1);
    assert(!chassis_stream_begin() && !stream_active && stream_feedback_fallbacks==1);
    puts("position stream: signed origins, lookahead, integrated distance/PID, fresh feedback and bounded fallback passed");
    return 0;
}
