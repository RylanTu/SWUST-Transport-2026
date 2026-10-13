#ifndef SERVO_MOTION_PROFILE_H
#define SERVO_MOTION_PROFILE_H
/* Command rates, not measured shaft speeds. PWM period remains 20 ms. */
extern const float ARM_SERVO_RATE_DEG_S;
extern const float TRAY_SERVO_RATE_DEG_S;
extern const float SERVO_RAMP_FRACTION;
extern const float GRIP_CLOSE_TIME_MS;
static float servo_profile_duration(float delta,float rate,float minimum)
{
    float ms=1000.0f*delta/(rate*(1.0f-SERVO_RAMP_FRACTION));
    return ms<minimum ? minimum:ms;
}
/* Continuous velocity with short acceleration/deceleration regions. */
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
