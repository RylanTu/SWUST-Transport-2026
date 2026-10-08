#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../app/navigation_config.h"
#include "../drivers/board/route_feed_profile.h"

static void check(float sign,float offset)
{
    RoutePathPoint points[]={{0,0},{925,0},{925,sign*925}};
    RoutePathProfile path;
    RouteFeedProfile feed;
    float start,middle,x,y,nx,ny,last_x=0,last_y=0,sum_x=0,sum_y=0;
    assert(route_path_build(&path,points,3,NAV_CURVE_RADIUS_MM));
    assert(route_feed_build(&feed,&path,NAV_ROUTE_SPEED,NAV_CURVE_SPEED,NAV_ROUTE_RAMP_MS));
    start=path.parts[0].length;
    middle=start+path.parts[1].length/2;
    route_path_position(&path,middle,&nx,&ny);
    route_path_position_adjusted(&path,middle,offset,&x,&y);
    assert(fabsf(hypotf(x-nx,y-ny)-fabsf(offset))<.001f);
    assert(fabsf((x-nx)+offset/sqrtf(2))<.001f);
    assert(fabsf((y-ny)-sign*offset/sqrtf(2))<.001f);
    /* Position and velocity are continuous at both arc joins. */
    for(unsigned j=0;j<2;j++) {
        float s=start+j*path.parts[1].length,x0,y0,x1,y1;
        route_path_position_adjusted(&path,s,offset,&x,&y);
        route_path_position(&path,s,&nx,&ny);
        assert(hypotf(x-nx,y-ny)<.001f);
        route_path_position_adjusted(&path,s-.01f,offset,&x0,&y0);
        route_path_position_adjusted(&path,s+.01f,offset,&x1,&y1);
        assert(hypotf(x1-x0,y1-y0)<.021f);
    }
    for(float t=0;t<feed.total_ms;t+=50) {
        float next=route_feed_distance(&feed,t+50);
        route_path_position_adjusted(&path,next,offset,&x,&y);
        sum_x+=x-last_x;sum_y+=y-last_y;
        last_x=x;last_y=y;
    }
    assert(fabsf(sum_x-925)<.02f && fabsf(sum_y-sign*925)<.02f);
}

int main(void)
{
    check(1,20);check(-1,20);check(1,-20);check(-1,-20);check(1,0);
    /* Lateral scale is user-tunable; geometry checks must not pin its value. */
    assert(isfinite(NAV_LATERAL_DISTANCE_SCALE) && NAV_LATERAL_DISTANCE_SCALE>0);
    puts("arc correction: left/right inward/outward signs, smooth joins and unchanged endpoints passed");
    return 0;
}
