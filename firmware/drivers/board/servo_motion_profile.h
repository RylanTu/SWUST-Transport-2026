#ifndef SERVO_MOTION_PROFILE_H
#define SERVO_MOTION_PROFILE_H
#include <math.h>
#include "robot_config.h"
static float servo_profile_duration_ramp(float delta,float rate,float minimum,float ramp)
{
    float ms=1000.0f*delta/(rate*(1.0f-ramp));
    return ms<minimum ? minimum:ms;
}
static float servo_profile_duration(float delta,float rate,float minimum)
{ return servo_profile_duration_ramp(delta,rate,minimum,SERVO_RAMP_FRACTION); }
/* 中段匀速，两端使用短加速和减速区间。 */
static float servo_profile_position_ramp(float t,float r)
{
    if(t<=0) return 0;
    if(t>=1) return 1;
    if(t<r) return t*t/(2*r*(1-r));
    if(t>1-r) return 1-(1-t)*(1-t)/(2*r*(1-r));
    return (t-r/2)/(1-r);
}

static float servo_profile_position(float t)
{ return servo_profile_position_ramp(t,SERVO_RAMP_FRACTION); }

/* 流式回转保留上一周期速度，按剩余距离制动。换目标也不重启曲线。 */
static float servo_tracking_step(float delta,float *speed,float rate,float accel,float dt)
{
    float remaining=fabsf(delta);
    float dv=accel*dt;
    float braking=sqrtf(dv*dv+2.0f*accel*remaining)-dv;
    float wanted=copysignf(fminf(rate,braking),delta);
    float next=fminf(*speed+dv,fmaxf(*speed-dv,wanted));
    float step=next*dt;
    if(remaining<=0.02f || (delta*step>0.0f && fabsf(step)>=remaining)) {
        *speed=0.0f;
        return delta;
    }
    *speed=next;
    return step;
}
#endif
