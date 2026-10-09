#ifndef TURN_PD_H
#define TURN_PD_H
#include <math.h>
#include <stdint.h>
#include "../../app/navigation_config.h"
/* Coarse-turn state is independent of the translation controller.
 * D gain retains the original units: angle change per reference 50 ms. */
typedef struct { float previous_error, derivative; uint32_t stamp; } TurnPD;
static __inline void turn_pd_reset(TurnPD *s,float error,uint32_t stamp)
{ s->previous_error=error; s->derivative=0; s->stamp=stamp; }
static __inline float turn_pd_output(TurnPD *s,float error,float kp,float kd,
                                     float limit,uint32_t stamp)
{
    uint32_t dt=stamp-s->stamp;
    float delta=error-s->previous_error;
    float p=kp*error, d, output;
    if(delta>180) delta-=360;
    else if(delta< -180) delta+=360;
    if(dt>250) turn_pd_reset(s,error,stamp);
    else if(dt) {
        float alpha=(float)dt/((float)dt+50.0f*(1.0f-NAV_TURN_D_FILTER_ALPHA)/NAV_TURN_D_FILTER_ALPHA);
        float rate=delta*50.0f/(float)dt;
        s->derivative+=alpha*(rate-s->derivative);
        s->previous_error=error; s->stamp=stamp;
    }
    d=kd*s->derivative;
    /* Keep drive outside the brake zone; allow braking/reversal near target. */
    if(fabsf(error)>NAV_TURN_BRAKE_ZONE_DEG && p*d<0 &&
       fabsf(d)>fabsf(p)*NAV_TURN_D_BRAKE_FRACTION)
        d=-p*NAV_TURN_D_BRAKE_FRACTION;
    output=p+d;
    /* A slow approach must not stall. Never override fast-motion braking
     * or force a minimum speed inside the final brake zone. */
    if(fabsf(error)>NAV_TURN_BRAKE_ZONE_DEG &&
       fabsf(s->derivative)<=NAV_TURN_APPROACH_SLOW_RATE &&
       error*output>=0 && fabsf(output)<NAV_TURN_APPROACH_MIN_OUTPUT)
        output=copysignf(NAV_TURN_APPROACH_MIN_OUTPUT,error);
    return fmaxf(-limit,fminf(limit,output));
}
#endif
