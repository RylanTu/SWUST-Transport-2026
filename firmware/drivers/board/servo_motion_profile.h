#ifndef SERVO_MOTION_PROFILE_H
#define SERVO_MOTION_PROFILE_H
#include <math.h>
#include "robot_config.h"
static float servo_profile_duration_ramp(float delta,float rate,float minimum,float ramp)
{
    float ms=1000.0f*delta/(rate*(1.0f-ramp));
    return ms<minimum ? minimum:ms;
}
/* smoothstep速度的峰值加速度为1.5*角度/[r*(1-r)*T^2]。
 * 同时满足速度与加速度上限，单位：角度deg，返回ms。 */
static inline float servo_place_duration(float delta)
{
    float r=ARM_PLACE_RAMP_FRACTION;
    float speed_ms=servo_profile_duration_ramp(delta,ARM_PLACE_RATE_DEG_S,100.0f,r);
    float accel_ms=1000.0f*sqrtf(1.5f*delta/(ARM_PLACE_ACCEL_DEG_S2*r*(1.0f-r)));
    return fmaxf(speed_ms,accel_ms);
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

/* 放置专用：速度用smoothstep升降，端点和匀速接点加速度均为零。
 * 加速段平均速度仍为峰值的一半，因此与原时长公式兼容。 */
static inline float servo_place_position(float t,float r)
{
    float u;
    if(t<=0) return 0;
    if(t>=1) return 1;
    if(t<r) {u=t/r;return r*(u*u*u-0.5f*u*u*u*u)/(1-r);}
    if(t>1-r) {u=(1-t)/r;return 1-r*(u*u*u-0.5f*u*u*u*u)/(1-r);}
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
