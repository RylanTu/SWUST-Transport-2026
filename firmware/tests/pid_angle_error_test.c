#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../drivers/board/pid_angle_error.h"

int main(void)
{
    /* Repeated approaches to temporary storage use the same negative turn. */
    assert(pid_angle_error(-180.0f, 1.0f, -180.0f) < -170.0f);
    assert(pid_angle_error(-180.0f, -1.0f, -180.0f) < -170.0f);
    assert(pid_angle_error(-180.0f, -30.0f, -179.0f) == -150.0f);
    assert(fabsf(pid_angle_error(-180.0f, -179.0f, -10.0f)) < 2.0f);
    /* The opposite half-turn from storage back to road yaw keeps +180. */
    assert(pid_angle_error(0.0f, -179.0f, 180.0f) > 170.0f);
    assert(pid_angle_error(0.0f, 179.0f, 180.0f) > 170.0f);
    assert(pid_angle_error(0.0f, 179.0f, 170.0f) > 170.0f);
    assert(pid_angle_error(-180.0f, -1.0f, -180.0f) < -170.0f);
    puts("PID half-turn angle error OK");
    return 0;
}
