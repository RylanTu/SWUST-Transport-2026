#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "robot_config.h"
#include "route_facing_profile.h"

static void near(float actual,float expected)
{
    assert(fabsf(actual-expected)<0.05f);
}

int main(void)
{
    RoutePathProfile forward,reverse,start;
    RouteFeedProfile start_feed;
    RoutePathPoint a[3]={{0,0},{500,0},{500,500}};
    RoutePathPoint b[3]={{0,0},{-500,0},{-500,-500}};
    RoutePathPoint c[4]={{0,0},{1050,-125},{1895,-125},{1895,-1050}};
    float arc_middle=400.0f+0.25f*3.14159265359f*100.0f;
    assert(route_path_build(&forward,a,3,100));
    assert(route_path_build(&reverse,b,3,100));
    near(route_facing_heading(&forward,0),0);
    near(route_facing_heading(&forward,arc_middle),-45);
    near(route_facing_heading(&forward,forward.length),-90);
    near(route_facing_heading(&reverse,0),-180);
    near(route_facing_heading(&reverse,reverse.length),90);
    assert(route_facing_step_mm(&forward,0,100,0,1)>99.9f);
    assert(route_facing_step_mm(&reverse,0,100,0,-1)<-99.9f);
    assert(!route_path_build(&start,c,4,150));
    assert(route_path_build_start(&start,c,4,150));
    near(route_facing_heading(&start,0),6.79f);
    near(route_facing_heading(&start,start.length),90);
    assert(route_feed_build_scan_corner_soft(&start_feed,&start,NAV_ROUTE_SPEED,
        NAV_CURVE_SPEED,NAV_ROUTE_RAMP_MS,0,NAV_CENTER_CURVE_SPEED,
        1,NAV_QR_SPEED,NAV_ROUTE_BRAKE_MS,NAV_CENTER_CURVE_BRAKE_MS,
        NAV_CENTER_CURVE_RAMP_MS));
    assert(start_feed.count>=4 && start_feed.parts[1].start>0);
    puts("facing path: tangent yaw follows rounded corner; forward/reverse use no lateral command");
    return 0;
}
