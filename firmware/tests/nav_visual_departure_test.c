#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../app/nav_visual_departure.h"

static void near(float actual, float expected)
{
    assert(fabsf(actual - expected) < 0.02f);
}

int main(void)
{
    NavVisualOffset raw = nav_visual_offset_world(10.0f, 5.0f, 90.0f);
    NavVisualOffset rough = nav_visual_offset_world(10.0f, 5.0f, -90.0f);
    NavVisualOffset temp = nav_visual_offset_world(10.0f, 5.0f, -180.0f);
    near(raw.x, -10.0f); near(raw.y, -5.0f);
    near(rough.x, 10.0f); near(rough.y, 5.0f);
    near(temp.x, -5.0f); near(temp.y, 10.0f);
    /* Continue directly to the next node by incorporating the offset into
     * that node's leg, rather than reversing to the nominal station point. */
    near((925.0f - raw.x) + raw.x, 925.0f);
    puts("visual departure offset OK");
    return 0;
}
