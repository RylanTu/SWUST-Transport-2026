#ifndef TURN_PD_H
#define TURN_PD_H
#include <math.h>
#include <stdint.h>
#include "robot_config.h"
/* 粗旋转状态独立于平移；微分单位保持每50ms角度变化。 */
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
    /* 制动区外保持驱动力，目标附近允许制动和反向。 */
    if(fabsf(error)>NAV_TURN_BRAKE_ZONE_DEG && p*d<0 &&
       fabsf(d)>fabsf(p)*NAV_TURN_D_BRAKE_FRACTION)
        d=-p*NAV_TURN_D_BRAKE_FRACTION;
    output=p+d;
    /* 低速接近不能停滞，但不得覆盖高速制动或在最后制动区强制最低速度。 */
    if(fabsf(error)>NAV_TURN_BRAKE_ZONE_DEG &&
       fabsf(s->derivative)<=NAV_TURN_APPROACH_SLOW_RATE &&
       error*output>=0 && fabsf(output)<NAV_TURN_APPROACH_MIN_OUTPUT)
        output=copysignf(NAV_TURN_APPROACH_MIN_OUTPUT,error);
    return fmaxf(-limit,fminf(limit,output));
}
/* 原地转向速度接口只接受整数 rpm。容差外、与误差同向的小纠偏
 * 至少下发1 rpm，避免(-1,1)被截成0而一直无法到位。
 * 反向微分制动不强行放大；容差内输出0，由原停稳逻辑继续验收。
 * 大输出保留原有截断方式，不改变粗转速度曲线。 */
static int turn_motor_command(float output,float error,float tolerance)
{
    if(!isfinite(output) || !isfinite(error) || fabsf(error)<=tolerance) return 0;
    if(fabsf(output)<1.0f && output*error>0)
        return output>0 ? 1:-1;
    return (int)output;
}

#endif
