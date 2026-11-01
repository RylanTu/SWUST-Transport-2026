#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "route_facing_profile.h"
int main(void) {
    float r=150,extent=route_smooth_extent(r),a,b,tx,ty,prev=0,integral=0,max_k=0;
    RoutePathProfile path;RouteFeedProfile feed;
    RoutePathPoint p[3]={{0,0},{1400+extent,0},{1400+extent,1400+extent}};
    assert(route_path_build_smooth(&path,p,3,r));
    assert(path.count==3 && fabsf(path.parts[0].length-1400)<.01f);
    assert(fabsf(path.parts[2].length-1400)<.01f);
    route_path_position(&path,path.length,&a,&b);
    assert(fabsf(a-p[2].x)<.01f && fabsf(b-p[2].y)<.01f);
    assert(fabsf(route_facing_heading(&path,1399))<.001f);
    for(float s=1400;s<1400+path.parts[1].length;s+=.5f) {
        float h=route_facing_heading(&path,s);
        float h2=route_facing_heading(&path,s+.5f);
        float k=fabsf(h2-h)*.01745329252f/.5f;
        if(k>max_k) max_k=k;
        assert(h<=prev+.001f);prev=h;
        route_path_position(&path,s,&a,&b);
        float a2,b2;route_path_position(&path,s+.5f,&a2,&b2);
        route_path_tangent(&path,s+.25f,&tx,&ty);
        assert(fabsf((a2-a)/.5f-tx)<.002f);
        assert(fabsf((b2-b)/.5f-ty)<.002f);
    }
    assert(max_k<=1/r+.00001f && max_k>1/r-.00001f);
    assert(fabsf(route_facing_heading(&path,1400.5f))<.002f);
    assert(fabsf(route_facing_heading(&path,path.length-1400-.5f)+90)<.002f);
    assert(route_feed_build(&feed,&path,200,70,900));
    for(float t=0;t<feed.total_ms;t+=25) {
        float from=route_feed_distance(&feed,t),to=route_feed_distance(&feed,t+25);
        integral+=route_facing_yaw_feedforward(&path,from,to,0,25,1)*.025f;
    }
    assert(fabsf(integral+90)<.01f);
    /* Reflect the curve: same endpoint and positive (left) yaw. */
    p[2].y=-p[2].y;assert(route_path_build_smooth(&path,p,3,r));
    route_path_position(&path,path.length,&a,&b);
    assert(fabsf(a-p[2].x)<.01f && fabsf(b-p[2].y)<.01f);
    assert(fabsf(route_facing_heading(&path,path.length)-90)<.01f);
    printf("smooth curve PASS: extent %.3f mm, length %.3f mm, minimum radius %.3f mm\n",extent,path.length,1/max_k);
}
