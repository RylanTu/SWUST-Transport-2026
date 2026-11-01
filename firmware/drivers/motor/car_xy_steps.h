#ifndef CAR_XY_STEPS_H
#define CAR_XY_STEPS_H

#include <stdint.h>
#include <math.h>

/* 使用car_xy_scale.h中的轮脉冲/mm；第一参数前后，第二参数左右。 */
#include "car_xy_scale.h"

typedef struct {
    int32_t wheel[4]; /* 四轮CAN地址依次为2、1、3、4。 */
    uint32_t longest;
} CarXYSteps;

static CarXYSteps car_xy_steps(float forward_mm, float lateral_mm)
{
    CarXYSteps result;
    float forward = forward_mm * CAR_Y_PULSES_PER_MM;
    float lateral = lateral_mm * CAR_X_PULSES_PER_MM;
    float wheel[4];
    unsigned i;
    wheel[0] = forward + lateral;
    wheel[1] = forward - lateral;
    wheel[2] = forward - lateral;
    wheel[3] = forward + lateral;
    result.longest = 0;
    for (i = 0; i < 4; ++i) {
        uint32_t count = (uint32_t)(fabsf(wheel[i]) + 0.5f);
        result.wheel[i] = wheel[i] < 0 ? -(int32_t)count : (int32_t)count;
        if (count > result.longest) result.longest = count;
    }
    return result;
}

#endif
