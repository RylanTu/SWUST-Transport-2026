#ifndef PID_ANGLE_ERROR_H
#define PID_ANGLE_ERROR_H

#include <math.h>

/* Keep the chosen direction through the ambiguous +/-180 degree boundary.
 * Once the remaining error is below 170 degrees, use the normal shortest arc. */
static float pid_angle_error(float reference, float feedback, float previous_error)
{
    float error = reference - feedback;
    if (error < -180.0f) error += 360.0f;
    else if (error > 180.0f) error -= 360.0f;
    if (fabsf(error) >= 170.0f && fabsf(previous_error) >= 170.0f &&
        error * previous_error < 0.0f)
        error = -error;
    return error;
}

#endif
