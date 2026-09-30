#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../drivers/board/route_curve_profile.h"

static void check_turn(float first_x, float first_y,
                       float second_x, float second_y)
{
    const float first_mm = 925.0f, second_mm = 925.0f, radius = 80.0f;
    const float length = route_curve_length(first_mm,second_mm,radius);
    float x = -first_x * first_mm, y = -first_y * first_mm;
    float max_center_offset = 0.0f;
    int i;
    for (i = 0; i < (int)length; ++i)
    {
        float tx,ty, offset;
        route_curve_tangent((float)i + 0.5f,first_mm,second_mm,radius,
                            first_x,first_y,second_x,second_y,&tx,&ty);
        x += tx; y += ty;
        offset = fminf(fabsf(x),fabsf(y));
        if (offset > max_center_offset) max_center_offset = offset;
        /* 400 mm lanes and a 300 mm square vehicle allow 50 mm offset. */
        assert(offset < 50.0f);
    }
    assert(max_center_offset < 24.0f);
    assert(fabsf(x - second_x*second_mm) < 1.1f);
    assert(fabsf(y - second_y*second_mm) < 1.1f);
}

int main(void)
{
    const float total = 1300.0f, ramp = 300.0f;
    float previous = 0.0f;
    int t;
    check_turn(1,0,0,1);
    check_turn(1,0,0,-1);
    check_turn(-1,0,0,1);
    check_turn(-1,0,0,-1);
    check_turn(0,1,1,0);
    check_turn(0,1,-1,0);
    check_turn(0,-1,1,0);
    check_turn(0,-1,-1,0);
    for (t = 0; t <= (int)total; ++t)
    {
        float progress = route_curve_progress_ms((float)t,total,ramp);
        assert(progress >= previous && progress <= total-ramp);
        previous = progress;
    }
    assert(fabsf(previous - (total-ramp)) < 0.001f);
    assert(route_curve_speed_scale(0,total,ramp) == 0.0f);
    assert(route_curve_speed_scale(total,total,ramp) == 0.0f);
    puts("route curve: eight 90-degree turns fit the road corridor");
    return 0;
}
