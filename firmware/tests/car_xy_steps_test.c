#include <assert.h>
#include <stdio.h>
#include "../drivers/motor/car_xy_steps.h"

int main(void)
{
    CarXYSteps move;
    move = car_xy_steps(10, 0);
    assert(move.longest == 102);
    assert(move.wheel[0] == 102 && move.wheel[1] == 102 &&
           move.wheel[2] == 102 && move.wheel[3] == 102);
    move = car_xy_steps(0, 10);
    assert(move.longest == 112);
    assert(move.wheel[0] == 112 && move.wheel[1] == -112 &&
           move.wheel[2] == -112 && move.wheel[3] == 112);
    move = car_xy_steps(10, 10);
    assert(move.longest == 214);
    assert(move.wheel[0] == 214 && move.wheel[1] == -11 &&
           move.wheel[2] == -11 && move.wheel[3] == 214);
    move = car_xy_steps(-10, -10);
    assert(move.wheel[0] == -214 && move.wheel[1] == 11 &&
           move.wheel[2] == 11 && move.wheel[3] == -214);
    /* One full 100mm wheel circumference is exactly 3200 pulses. */
    move = car_xy_steps(314.15926536f, 0);
    assert(move.longest == 3200);
    assert(move.wheel[0] == 3200 && move.wheel[3] == 3200);
    puts("car xy wheel steps OK");
    return 0;
}
