#ifndef STATION_PARALLEL_CONTROL_H
#define STATION_PARALLEL_CONTROL_H
#include <stdint.h>
#include <math.h>
#include "navigation_config.h"
/* Visual line-angle bias only. This state is local to one alignment attempt,
 * independent of chassis navigation and stationary-turn PID histories. */
typedef struct { float integral,previous; uint32_t stamp; uint8_t valid; } StationParallelControl;
static __inline float station_parallel_error(StationParallelControl *s,float angle,uint32_t now)
{
    uint32_t dt=now-s->stamp;
    if(!s->valid || angle*s->previous<0 || fabsf(angle)>NAV_STATION_LINE_I_ACTIVE_DEG || dt>4000)
        s->integral=0;
    else if(dt) {
        if(dt>1000) dt=1000; /* Long detection time must not create a large turn. */
        s->integral+=NAV_STATION_LINE_KI*angle*(float)dt/1000.0f;
        s->integral=fmaxf(-NAV_STATION_LINE_I_MAX_DEG,
                         fminf(NAV_STATION_LINE_I_MAX_DEG,s->integral));
    }
    s->stamp=now;s->previous=angle;s->valid=1;
    return angle+s->integral;
}
#endif
