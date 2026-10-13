#ifndef STATION_ONE_PASS_H
#define STATION_ONE_PASS_H

#include <math.h>

/* 首次粗移使用保守增益；精移根据本轮粗移前后图像估计实际位移倍率。 */
#define STATION_INITIAL_MOTION_GAIN 1.7f

static float station_one_pass_limit(float value, float maximum)
{
    if (value > maximum) return maximum;
    if (value < -maximum) return -maximum;
    return value;
}

static float station_one_pass_command(float error_mm, float gain,
                                      float tolerance_mm, float limit_mm)
{
    if (fabsf(error_mm) <= tolerance_mm) return 0.0f;
    return station_one_pass_limit(error_mm / gain, limit_mm);
}

/* 小于10mm的试探不更新增益；较大且合理的读数只向实测倍率更新一半，异常读数触发重试。 */
static float station_one_pass_gain(float before_mm, float after_mm,
                                   float command_mm)
{
    float gain;
    if (fabsf(command_mm) < 10.0f) return STATION_INITIAL_MOTION_GAIN;
    gain = (before_mm - after_mm) / command_mm;
    if (gain < 0.35f || gain > 3.0f || gain != gain) return 0.0f;
    return 0.5f * STATION_INITIAL_MOTION_GAIN + 0.5f * gain;
}

#endif
