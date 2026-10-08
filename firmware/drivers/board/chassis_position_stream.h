#ifndef CHASSIS_POSITION_STREAM_H
#define CHASSIS_POSITION_STREAM_H
#include <stdint.h>
#include <math.h>
#include "../motor/can.h"

/* Experimental moving absolute target. A lookahead keeps drivers from
 * reaching every control-period waypoint; firmware blending still needs a road test.
 * Absolute origins are read, never reset, and angular PID is part of the
 * wheel target instead of a competing velocity command. */
static const uint8_t stream_address[4]={2,1,3,4};
static const int stream_sign[4]={1,-1,1,-1};
static double stream_origin[4],stream_travel[4];
static int32_t stream_last[4];
static uint16_t stream_speed[4];
static uint8_t stream_active;
static int (*stream_hold_heading)(void);
static volatile unsigned stream_feedback_fallbacks,stream_finish_timeouts;
static uint32_t stream_sequence[4],stream_sample_tick[4];
static double stream_requested_position[4],stream_follow_error[4];
static unsigned stream_poll_wheel;
static volatile unsigned stream_feedback_stale;
static unsigned stream_finish_feedback_mask,stream_finish_ready_mask;
static int stream_finish_heading_ready;
static double stream_finish_error[4];

/* Compare feedback with the plan at request time, not a future lookahead.
 * Otherwise a normal 150 ms preview looks like a permanent wheel lag. */
static void stream_update_feedback(uint32_t elapsed)
{
    unsigned i;
    for(i=0;i<4;i++) {
        int32_t position;
        uint32_t sequence=chassis_position_snapshot(stream_address[i],&position);
        if(sequence!=stream_sequence[i]) {
            stream_follow_error[i]=stream_requested_position[i]-
                (double)position*NAV_POSITION_PULSES_PER_REV/65536.0;
            stream_sequence[i]=sequence;
            stream_sample_tick[i]=elapsed;
        }
    }
}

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
    for(wait=0;wait<NAV_POSITION_START_TIMEOUT_MS;wait++) {
        unsigned fresh=0;
        for(i=0;i<4;i++)
            if(chassis_position_snapshot(stream_address[i],&position[i])!=before[i]) ++fresh;
        if(fresh==4) {
            for(i=0;i<4;i++) {
                stream_origin[i]=(double)position[i]*NAV_POSITION_PULSES_PER_REV/65536.0;
                stream_travel[i]=0;
                stream_speed[i]=10;
                stream_sequence[i]=chassis_position_snapshot(stream_address[i],&position[i]);
                stream_requested_position[i]=stream_origin[i];
                stream_follow_error[i]=0;
                stream_sample_tick[i]=0;
            }
            stream_active=1;
            stream_poll_wheel=0;
            return 1;
        }
        delay_ms(1);
    }
    ++stream_feedback_fallbacks;
    return 0; /* Keep original velocity mode if any wheel has no feedback. */
}

static void chassis_stream_output(int lateral_rpm,int forward_rpm,float yaw_rpm,
                                 uint32_t elapsed,uint32_t total,
                                 float preview_forward_mm,float preview_lateral_mm)
{
    double dt=elapsed<total ? fmin((double)NAV_HEADING_CONTROL_PERIOD_MS,(double)(total-elapsed)):0;
    /* The route profile already contains scale/reference. Integrate using
     * the baseline pulse conversion so the coefficient is applied once. */
    double forward=forward_rpm*dt/200.0*CAR_Y_PULSES_PER_MM;
    double lateral=lateral_rpm*dt/200.0*CAR_X_PULSES_PER_MM;
    double rotation=yaw_rpm*NAV_POSITION_PULSES_PER_REV*dt/60000.0;
    double step[4]={forward+lateral-rotation,forward-lateral+rotation,
                    forward-lateral-rotation,forward+lateral+rotation};
    double pf=preview_forward_mm*NAV_POSITION_FORWARD_PULSES_PER_MM;
    double pl=preview_lateral_mm*NAV_POSITION_LATERAL_PULSES_PER_MM;
    double preview[4]={pf+pl,pf-pl,pf-pl,pf+pl};
    unsigned i;
    stream_update_feedback(elapsed);
    /* Preview is the actual future path displacement, supplied by the route
     * profile. Do not extrapolate the current speed through braking/bends,
     * or predict future yaw corrections that have not been measured. */
    for(i=0;i<4;i++) {
        double target;
        int32_t value;
        uint16_t speed;
        stream_travel[i]+=step[i];
        target=stream_origin[i]+stream_sign[i]*(stream_travel[i]+preview[i]);
        value=(int32_t)round(target);
        /* RPM is derived from pulse demand, not the time-calibration factor. */
        speed=(uint16_t)fmin(1000.0,fmax(1.0,ceil(fabs(step[i])*60000.0/NAV_HEADING_CONTROL_PERIOD_MS/NAV_POSITION_PULSES_PER_REV)));
        if(fabs(step[i])>.001) stream_speed[i]=speed;
        else speed=stream_speed[i];
        if(elapsed-stream_sample_tick[i]<=NAV_POSITION_FEEDBACK_STALE_MS) {
            double direction=stream_sign[i]*step[i];
            double lag=direction>=0 ? stream_follow_error[i]:-stream_follow_error[i];
            double extra=fmax(0.0,lag-NAV_POSITION_TOLERANCE_PULSES)*60000.0 /
                         (NAV_POSITION_PULSES_PER_REV*NAV_POSITION_CATCHUP_MS);
            /* Speed only: never add lag to the absolute distance target. */
            if(NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED && fabs(direction)>.001)
                speed=(uint16_t)fmin(1000.0,speed+fmin(extra,
                    fmin(NAV_POSITION_CATCHUP_MAX_RPM,speed*0.3)));
        } else ++stream_feedback_stale;
        stream_last[i]=value;
        Emm_V5_Pos_Control(stream_address[i],value<0,speed,0,
                          value<0 ? (uint32_t)(-(int64_t)value):(uint32_t)value,true,true);
        delay_ms(1);
    }
    Emm_V5_Synchronous_motion(0);
    /* One query per tick lets CAN RX drain after TIM4 returns. All four
     * wheels are sampled every four control ticks without a blocking read in the ISR. */
    i=stream_poll_wheel;
    stream_requested_position[i]=stream_origin[i]+stream_sign[i]*(stream_travel[i]-step[i]);
    Emm_V5_Read_Sys_Params(stream_address[i],S_CPOS);
    stream_poll_wheel=(stream_poll_wheel+1)%4;
}

static int chassis_stream_finish(void)
{
    unsigned i,wait;
    uint32_t observed[4],last_seen[4]={0};
    int32_t position;
    unsigned seen=0;
    int heading_ready=1;
    if(!stream_active) return 1;
    stream_finish_feedback_mask=stream_finish_ready_mask=0;
    stream_finish_heading_ready=1;
    for(i=0;i<4;i++)
        observed[i]=chassis_position_snapshot(stream_address[i],&position);
    for(wait=0;wait<NAV_POSITION_FINISH_TIMEOUT_MS*(1+NAV_POSITION_FINISH_RETRIES);wait+=25) {
        unsigned ready=0,fresh_mask=0,ready_mask=0;
        if(stream_hold_heading && wait%NAV_HEADING_CONTROL_PERIOD_MS==0)
            heading_ready=stream_hold_heading();
        if(!stream_active) return 0;
        for(i=0;i<4;i++) {
            Emm_V5_Read_Sys_Params(stream_address[i],S_CPOS);
            delay_ms(1);
        }
        delay_ms(21);
        for(i=0;i<4;i++) {
            uint32_t sequence=chassis_position_snapshot(stream_address[i],&position);
            double actual=(double)position*NAV_POSITION_PULSES_PER_REV/65536.0;
            /* Replies can span polling rounds. Do not discard a late reply
             * by taking a new baseline before every request. */
            if(sequence!=observed[i]) {
                observed[i]=sequence;
                last_seen[i]=wait;
                seen|=1U<<i;
            }
            stream_finish_error[i]=stream_last[i]-actual;
            if((seen&(1U<<i)) && wait-last_seen[i]<=NAV_POSITION_FEEDBACK_STALE_MS) {
                fresh_mask|=1U<<i;
                if(fabs(stream_finish_error[i])<=NAV_POSITION_TOLERANCE_PULSES) {
                    ready_mask|=1U<<i;
                    ++ready;
                }
            }
        }
        stream_finish_feedback_mask=fresh_mask;
        stream_finish_ready_mask=ready_mask;
        stream_finish_heading_ready=heading_ready;
        if(ready==4 && heading_ready) { stream_active=0;return 1; }
    }
    ++stream_finish_timeouts;
    stream_active=0;
    return 0;
}

#endif
