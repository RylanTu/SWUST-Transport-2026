#ifndef CAR_XY_STEPS_H
#define CAR_XY_STEPS_H

#include <stdint.h>
#include <math.h>

/* Measured over a 1000 mm chassis translation. The first argument is the
 * forward axis used by PID_car_move_distance; the second is lateral. */
#define CAR_X_PULSES_PER_MM 11.230f
#define CAR_Y_PULSES_PER_MM 10.674f

typedef struct {
    int32_t wheel[4]; /* CAN addresses 2, 1, 3, 4 in this order. */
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
