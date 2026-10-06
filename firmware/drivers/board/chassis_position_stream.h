#ifndef CHASSIS_POSITION_STREAM_H
#define CHASSIS_POSITION_STREAM_H
#include <stdint.h>
#include <math.h>
#include "../motor/car_xy_steps.h"
#include "../motor/can.h"

/* Experimental moving absolute target. A lookahead keeps drivers from
 * reaching every 50 ms waypoint; firmware blending still needs a road test.
 * Absolute origins are read, never reset, and angular PID is part of the
 * wheel target instead of a competing velocity command. */
static const uint8_t stream_address[4]={2,1,3,4};
static const int stream_sign[4]={1,-1,1,-1};
static double stream_origin[4],stream_travel[4];
static int32_t stream_last[4];
static uint16_t stream_speed[4];
static uint8_t stream_active;
static volatile unsigned stream_feedback_fallbacks,stream_finish_timeouts;

static int chassis_stream_begin(void)
{
    uint32_t before[4];
    int32_t position[4];
    unsigned i,wait;
    stream_active=0;
    for(i=0;i<4;i++) {
        before[i]=chassis_position_snapshot(stream_address[i],&position[i]);
        Emm_V5_Read_Sys_Params(stream_address[i],S_CPOS);
        delay_ms(1);
    }
    for(wait=0;wait<150;wait++) {
        unsigned fresh=0;
        for(i=0;i<4;i++)
            if(chassis_position_snapshot(stream_address[i],&position[i])!=before[i]) ++fresh;
        if(fresh==4) {
            for(i=0;i<4;i++) {
                stream_origin[i]=(double)position[i]*NAV_POSITION_PULSES_PER_REV/65536.0;
                stream_travel[i]=0;
                stream_speed[i]=10;
            }
            stream_active=1;
            return 1;
        }
        delay_ms(1);
    }
    ++stream_feedback_fallbacks;
    return 0; /* Keep original velocity mode if any wheel has no feedback. */
}

static void chassis_stream_output(int lateral_rpm,int forward_rpm,float yaw_rpm,
                                 uint32_t elapsed,uint32_t total)
{
    double forward=forward_rpm*0.25*2.5/2.440*CAR_Y_PULSES_PER_MM;
    double lateral=lateral_rpm*0.25*2.5/2.590*CAR_X_PULSES_PER_MM;
    double dt=elapsed<total ? fmin(50.0,(double)(total-elapsed)):0;
    double rotation=yaw_rpm*NAV_POSITION_PULSES_PER_REV*dt/60000.0;
    double step[4]={forward+lateral-rotation,forward-lateral+rotation,
                    forward-lateral-rotation,forward+lateral+rotation};
    unsigned i;
    /* The current interval is already integrated, including a partial final
     * tick. Prediction is clipped so the final target has no lookahead. */
    float extra=total>elapsed+50 ? (float)(total-elapsed-50):0;
    if(extra>NAV_POSITION_LOOKAHEAD_MS-50) extra=NAV_POSITION_LOOKAHEAD_MS-50;
    for(i=0;i<4;i++) {
        double target;
        int32_t value;
        uint16_t speed;
        stream_travel[i]+=step[i];
        target=stream_origin[i]+stream_sign[i]*(stream_travel[i]+step[i]*extra/50);
        value=(int32_t)round(target);
        /* RPM is derived from pulse demand, not the time-calibration factor. */
        speed=(uint16_t)fmin(1000.0,fmax(1.0,ceil(fabs(step[i])*1200/NAV_POSITION_PULSES_PER_REV)));
        if(fabs(step[i])>.001) stream_speed[i]=speed;
        else speed=stream_speed[i];
        stream_last[i]=value;
        Emm_V5_Pos_Control(stream_address[i],value<0,speed,0,
                          value<0 ? (uint32_t)(-(int64_t)value):(uint32_t)value,true,true);
        delay_ms(1);
    }
    Emm_V5_Synchronous_motion(0);
}

static void chassis_stream_finish(void)
{
    unsigned i,wait;
    uint32_t before[4];
    int32_t position;
    if(!stream_active) return;
    for(wait=0;wait<NAV_POSITION_FINISH_TIMEOUT_MS;wait+=25) {
        unsigned ready=0;
        for(i=0;i<4;i++) {
            before[i]=chassis_position_snapshot(stream_address[i],&position);
            Emm_V5_Read_Sys_Params(stream_address[i],S_CPOS);
            delay_ms(1);
        }
        delay_ms(21);
        for(i=0;i<4;i++) {
            uint32_t sequence=chassis_position_snapshot(stream_address[i],&position);
            double actual=(double)position*NAV_POSITION_PULSES_PER_REV/65536.0;
            if(sequence!=before[i] && fabs(actual-stream_last[i])<=8.0) ++ready;
        }
        if(ready==4) { stream_active=0;return; }
    }
    ++stream_finish_timeouts;
    stream_active=0;
}
#endif
