#ifndef HEADING_PD_H
#define HEADING_PD_H
#include <math.h>
#include "../../app/navigation_config.h"
/* Translation-only derivative state. Stationary turns retain their PID. */
typedef struct { float previous_error,derivative; } HeadingPD;
static __inline void heading_pd_reset(HeadingPD *s,float error)
{ s->previous_error=error;s->derivative=0; }
static __inline float heading_pd_output(HeadingPD *s,float error,float kp,float kd,float limit)
{
    float delta=error-s->previous_error;
    float output;
    if(delta>180) delta-=360;
    else if(delta< -180) delta+=360;
    s->previous_error=error;
    s->derivative+=NAV_HEADING_D_FILTER_ALPHA*(delta-s->derivative);
    output=kp*error+kd*s->derivative;
    return fmaxf(-limit,fminf(limit,output));
}
#endif
