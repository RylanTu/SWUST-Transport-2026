#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <math.h>
#define __CAN_H
#include "../app/robot_config.h"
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
#include <string.h>
#include "../drivers/hmi_uart/optical_flow.h"
static uint32_t pwm_sample_millis(void) {return waited_ms;}
void optical_flow_snapshot(FlowSample *s) {memset(s,0,sizeof(*s));}
static void imu_yaw_sample(float *yaw,uint32_t *seq,uint32_t *stamp)
{ *yaw=0;*seq=1;*stamp=pwm_sample_millis(); }
#include "../drivers/motor/can_position_trace.h"
uint32_t chassis_position_timed_snapshot(uint8_t addr,int32_t *position,uint32_t *stamp)
{ *stamp=pwm_sample_millis();return chassis_position_snapshot(addr,position); }
void chassis_position_tx_snapshot(uint8_t addr,CanPositionTrace *out)
{ memset(out,0,sizeof(*out));out->target=target[addr-1];out->rpm=commanded_speed[addr-1];out->batch=syncs;out->sent_ms=pwm_sample_millis(); }
static uint32_t zero_batch;
uint32_t chassis_zero_speed_tx_snapshot(void){return zero_batch;}
static void car_move(int x,int y,int w){assert(!x && !y && !w);++zero_batch;}
#include "../drivers/board/chassis_position_stream.h"

int main(void) {
    assert(chassis_stream_begin());
    stream_preview_rotation=80;
    chassis_stream_output(0,200,-30,0,1000,100,0,-10);
    double f=200*NAV_HEADING_CONTROL_PERIOD_MS/200.0*CAR_Y_PULSES_PER_MM;
    double r=-30*NAV_POSITION_PULSES_PER_REV*NAV_HEADING_CONTROL_PERIOD_MS/60000.0;
    double pf=100*NAV_POSITION_FORWARD_PULSES_PER_MM;
    for(unsigned i=0;i<4;i++) {
        double sign=(i==0 || i==2)?-1:1;
        assert(fabs(stream_travel[i]-(f+sign*r))<.01);
        assert(fabs(stream_last[i]-stream_sign[i]*(f+sign*r+pf+sign*80))<.51);
    }
    assert(commands==4 && syncs==1);
    /* Removing preview changes the target, not accumulated pulse travel. */
    stream_preview_rotation=0;
    chassis_stream_output(0,0,0,1000,1000,0,0,-90);
    for(unsigned i=0;i<4;i++)
        assert(fabs(stream_last[i]-stream_sign[i]*stream_travel[i])<.51);
    assert(commands==8 && syncs==2);
    assert(chassis_stream_begin() && stream_preview_rotation==0);
    puts("synchronized translation/yaw preview: pulse signs, no double integration, four commands then sync PASS");
}
