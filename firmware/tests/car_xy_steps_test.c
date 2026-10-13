#include <assert.h>
#include <stdio.h>
#include "../drivers/motor/car_xy_steps.h"

int main(void)
{
    CarXYSteps move;
    move = car_xy_steps(10, 0);
    assert(move.longest == 107);
    assert(move.wheel[0] == 107 && move.wheel[1] == 107 &&
           move.wheel[2] == 107 && move.wheel[3] == 107);
    move = car_xy_steps(0, 10);
    assert(move.longest == 112);
    assert(move.wheel[0] == 112 && move.wheel[1] == -112 &&
           move.wheel[2] == -112 && move.wheel[3] == 112);
    move = car_xy_steps(10, 10);
    assert(move.longest == 219);
    assert(move.wheel[0] == 219 && move.wheel[1] == -6 &&
           move.wheel[2] == -6 && move.wheel[3] == 219);
    move = car_xy_steps(-10, -10);
    assert(move.wheel[0] == -219 && move.wheel[1] == 6 &&
           move.wheel[2] == 6 && move.wheel[3] == -219);
    puts("car xy wheel steps OK");
    return 0;
}
