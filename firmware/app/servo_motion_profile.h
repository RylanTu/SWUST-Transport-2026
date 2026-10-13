#ifndef SERVO_MOTION_PROFILE_H
#define SERVO_MOTION_PROFILE_H
/* 单位是指令角速度，不是轴实测速度；PWM周期保持20ms。 */
extern const float ARM_SERVO_RATE_DEG_S;
extern const float TRAY_SERVO_RATE_DEG_S;
extern const float SERVO_RAMP_FRACTION;
extern const float GRIP_CLOSE_TIME_MS;
static float servo_profile_duration(float delta,float rate,float minimum)
{
    float ms=1000.0f*delta/(rate*(1.0f-SERVO_RAMP_FRACTION));
    return ms<minimum ? minimum:ms;
}
/* 中段匀速，两端使用短加速和减速区间。 */
static float servo_profile_position(float t)
{
    const float r=SERVO_RAMP_FRACTION;
    if(t<=0) return 0;
    if(t>=1) return 1;
    if(t<r) return t*t/(2*r*(1-r));
    if(t>1-r) return 1-(1-t)*(1-t)/(2*r*(1-r));
    return (t-r/2)/(1-r);
}
#endif
