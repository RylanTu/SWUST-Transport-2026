#ifndef HEADING_PD_H
#define HEADING_PD_H
#include <math.h>
#include <stdint.h>
#include "robot_config.h"
/* 微分增益保持每50ms角度变化的原单位；只对平移滤波，原地旋转使用独立状态。 */
typedef struct
{
    float previous_error, derivative;
} HeadingPD;
static __inline void heading_pd_reset(HeadingPD *s, float error)
{
    s->previous_error = error;
    s->derivative = 0;
}
static __inline float heading_pd_output_target_timed(HeadingPD *s, float error, float target_delta,
                                                     float kp, float kd, float limit,
                                                     uint32_t elapsed_ms)
{
    float delta = error - s->previous_error;
    float alpha, rate, output;
    if (delta > 180)
        delta -= 360;
    else if (delta < -180)
        delta += 360;
    if (elapsed_ms > 250)
    {
        heading_pd_reset(s, error); /* 反馈陈旧期间不计算跨间隔微分。 */
    }
    else if (elapsed_ms)
    {
        /* 从误差变化中扣除目标变化，使 D 响应车身运动，避免圆角目标更新引起冲击。 */
        rate = (delta - target_delta) * 50.0f / (float)elapsed_ms;
        /* 按实际采样间隔保持滤波时间常数；50ms时保留原平滑系数。 */
        alpha =
            (float)elapsed_ms / ((float)elapsed_ms + 50.0f * (1.0f - NAV_HEADING_D_FILTER_ALPHA) /
                                                         NAV_HEADING_D_FILTER_ALPHA);
        s->previous_error = error;
        s->derivative += alpha * (rate - s->derivative);
    }
    output = kp * error + kd * s->derivative;
    return fmaxf(-limit, fminf(limit, output));
}
static __inline float heading_pd_output_timed(HeadingPD *s, float error, float kp, float kd,
                                              float limit, uint32_t elapsed_ms)
{
    return heading_pd_output_target_timed(s, error, 0, kp, kd, limit, elapsed_ms);
}
/* 保留50ms调用兼容入口，正式控制使用实际帧间隔。 */
static __inline float heading_pd_output(HeadingPD *s, float error, float kp, float kd, float limit)
{
    return heading_pd_output_timed(s, error, kp, kd, limit, 50);
}

static __inline float heading_integral_step(float integral, float error, float ki, float active,
                                            float limit, uint32_t elapsed_ms)
{
    if (!elapsed_ms || elapsed_ms > 250)
        return integral;
    if (fabsf(error) > active)
        return 0;
    integral += ki * error * (float)elapsed_ms / 1000.0f;
    return fmaxf(-limit, fminf(limit, integral));
}
#endif
