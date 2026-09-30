#ifndef TURN_SETTLE_H
#define TURN_SETTLE_H
#include <stdint.h>
#include <math.h>
typedef struct {
    uint32_t sequence,last_ms,stable_ms;
    float last_angle;
    unsigned samples;
    unsigned valid;
} TurnSettle;
static int turn_settle_update(TurnSettle *s,uint32_t sequence,uint32_t now,
                              float angle,float error)
{
    float delta,rate;
    uint32_t dt;
    if(sequence==s->sequence) return 0; /* Cached IMU data cannot prove rest. */
    s->sequence=sequence;
    dt=now-s->last_ms;
    delta=angle-s->last_angle;
    if(delta>180) delta-=360;
    if(delta<-180) delta+=360;
    rate=dt>0 ? fabsf(delta)*1000.0f/dt : 10000.0f;
    if(s->valid && dt<=150 && fabsf(error)<=2.0f && rate<=6.0f) {
        if(!s->samples) s->stable_ms=now;
        ++s->samples;
    } else s->samples=0;
    s->last_ms=now; s->last_angle=angle; s->valid=1;
    return s->samples>=3 && now-s->stable_ms>=100;
}
#endif
