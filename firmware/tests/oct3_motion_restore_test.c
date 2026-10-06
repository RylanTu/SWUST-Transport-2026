#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../app/navigation_config.h"
#include "../drivers/board/route_feed_profile.h"

int main(void)
{
    /* Zone 2 road: N9 -> QR/N6 -> N3 -> raw/N2. */
    const RoutePathPoint p[]={{0,0},{925,0},{1850,0},{1850,-925}};
    RoutePathProfile path;
    RouteFeedProfile feed;
    unsigned i,qr=0,fast=0,corner=0;
    float x=0,y=0;
    assert(NAV_ROUTE_RAMP_MS==300 && NAV_CURVE_RADIUS_MM==100);
    assert(NAV_ROUTE_SPEED==200 && NAV_START_SPEED==200 && NAV_QR_SPEED==130);
    assert(route_path_build(&path,p,4,NAV_CURVE_RADIUS_MM));
    assert(route_feed_build_scan(&feed,&path,NAV_ROUTE_SPEED,NAV_CURVE_SPEED,NAV_ROUTE_RAMP_MS,
                                 2,NAV_CENTER_CURVE_SPEED,1,NAV_QR_SPEED));
    for(i=0;i<path.count;i++) {
        RouteFeedPart *f=&feed.parts[i];
        assert(f->accel>0);
        if(i+1<feed.count) assert(fabsf(f->peak-f->accel*f->down-feed.parts[i+1].start)<.001f);
        if(path.parts[i].radius>0) {
            assert(fabsf(f->peak*200-NAV_CENTER_CURVE_SPEED)<.001f);corner++;
        } else if(path.parts[i].edge==0) {
            assert(fabsf(f->peak*200-NAV_QR_SPEED)<.001f);qr++;
        } else { assert(f->peak*200==NAV_ROUTE_SPEED);fast++; }
    }
    assert(qr && fast && corner);
    /* No artificial stop at the collinear QR boundary. */
    assert(feed.parts[0].peak>0 && feed.parts[1].start>0);
    for(float t=0;t<feed.total_ms;t+=50) {
        float x0,y0,x1,y1;
        route_path_position(&path,route_feed_distance(&feed,t),&x0,&y0);
        route_path_position(&path,route_feed_distance(&feed,t+50),&x1,&y1);
        x+=x1-x0;y+=y1-y0;
    }
    assert(fabsf(x-1850)<.02f && fabsf(y+925)<.02f);
    puts("Oct3 motion: compensated software ramps, QR130/straight200/N5 arc60, unchanged endpoint");
    return 0;
}
