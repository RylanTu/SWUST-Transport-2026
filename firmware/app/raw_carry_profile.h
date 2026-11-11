#ifndef RAW_CARRY_PROFILE_H
#define RAW_CARRY_PROFILE_H
#include <math.h>
/* 带料回车：转角与伸缩共用进度。中间不回零、不停转、不逐点重启S曲线。
 * 这里只描述关节轨迹，不宣称CAD/实物的扫掠空间已经验收。 */
static float raw_carry_ease(float t)
{
    double u=t;
    if(t<=0) return 0;
    if(t>=1) return 1;
    return (float)(u*u*u*(10.0+u*(-15.0+6.0*u)));
}
static void raw_carry_sample(float t,float start_push,float start_yaw,
                             float drop_push,float drop_yaw,float gate_yaw,
                             float bypass,float *push,float *yaw)
{
    float s=raw_carry_ease(t);
    float span=fabsf(start_yaw-drop_yaw);
    float gate=span>.1f ? fabsf(start_yaw-gate_yaw)/span : 0;
    /* 前段到外绕半径，最后20度逐渐收至落点。拼接处一、二阶导数连续。 */
    float finish=span>20 ? 1-20/span : 0;
    if(gate<0) gate=0;
    if(gate>finish) gate=finish;
    if(gate<.001f) bypass=start_push;
    *yaw=start_yaw+(drop_yaw-start_yaw)*s;
    if(s<gate && gate>.001f)
        *push=start_push+(bypass-start_push)*raw_carry_ease(s/gate);
    else if(s<finish)
        *push=bypass;
    else if(finish<.999f)
        *push=bypass+(drop_push-bypass)*raw_carry_ease((s-finish)/(1-finish));
    else *push=drop_push;
    /* 已在落点角附近时直接插值，不从当前半径跳到外绕半径。 */
    if(gate<.001f && finish<.001f)
        *push=start_push+(drop_push-start_push)*s;
}
#endif
