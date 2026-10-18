#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "robot_config.h"
#include "nav_body_geometry.h"

static void check(float x,float y,float yaw,float expected_forward,float expected_lateral)
{
    float forward,lateral;
    nav_world_to_body(x,y,yaw,NAV_WORLD_X_SIGN,NAV_WORLD_Y_SIGN,&forward,&lateral);
    assert(fabsf(forward-expected_forward)<0.01f);
    assert(fabsf(lateral-expected_lateral)<0.01f);
}

int main(void)
{
    check(125,125,0,-125,125);
    check(125,125,90,-125,-125);
    check(125,125,-90,125,125); /* 节点9回起点2时车头朝东。 */
    check(125,125,-180,125,-125);
    /* N2->N5->N8 keeps the raw-station +90 degree heading: lateral only. */
    check(0,1850,90,0,-1850);
    puts("body geometry: world displacement remains correct at all station headings");
    return 0;
}
