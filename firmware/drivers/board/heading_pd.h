#ifndef HEADING_PD_H
#define HEADING_PD_H
#include <math.h>
#include <stdint.h>
#include "../../app/navigation_config.h"
/* Kd retains its original units: degrees changed per reference 50 ms.
 * Only translation uses this filter; stationary turns have separate state. */
typedef struct { float previous_error,derivative; } HeadingPD;
static __inline void heading_pd_reset(HeadingPD *s,float error)
{ s->previous_error=error;s->derivative=0; }
static __inline float heading_pd_output_timed(HeadingPD *s,float error,float kp,
                                             float kd,float limit,uint32_t elapsed_ms)
{
    float delta=error-s->previous_error;
    float alpha,rate,output;
    if(delta>180) delta-=360;
    else if(delta< -180) delta+=360;
    if(elapsed_ms>250) {
        heading_pd_reset(s,error); /* No derivative across a stale interval. */
    } else if(elapsed_ms) {
        rate=delta*50.0f/(float)elapsed_ms;
        /* Preserve alpha at 50 ms, with the same filter time constant at
         * other sample intervals: tau=50*(1-alpha)/alpha. */
        alpha=(float)elapsed_ms/((float)elapsed_ms+
            50.0f*(1.0f-NAV_HEADING_D_FILTER_ALPHA)/NAV_HEADING_D_FILTER_ALPHA);
        s->previous_error=error;
        s->derivative+=alpha*(rate-s->derivative);
    }
    output=kp*error+kd*s->derivative;
    return fmaxf(-limit,fminf(limit,output));
}
/* Legacy 50 ms test/caller compatibility. Production uses actual frame time. */
static __inline float heading_pd_output(HeadingPD *s,float error,float kp,float kd,float limit)
{ return heading_pd_output_timed(s,error,kp,kd,limit,50); }
#endif
