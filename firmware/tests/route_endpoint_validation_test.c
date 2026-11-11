#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "route_facing_profile.h"
#define NAV_LEG_COUNT 8
#include "outer_right_arm_route.h"

static void check(const RoutePathPoint *q,unsigned count,int direction) {
    RoutePathProfile p; RouteFeedProfile feed; float x,y,tx,ty;
    assert(route_path_build(&p,q,count,150));
    /* Baseline geometry only: physical calibration intentionally offsets commands. */
    route_path_upgrade_motion(&p,direction,0,0);
    route_path_position(&p,p.length,&x,&y);
    assert(fabsf(x-(q[count-1].x-q[0].x))<.02f);
    assert(fabsf(y-(q[count-1].y-q[0].y))<.02f);
    assert(route_feed_build(&feed,&p,200,70,900));
    float s=0;
    for(unsigned i=0;i+1<p.count;i++) {
        float ax,ay,bx,by;
        s+=p.parts[i].length;
        route_path_tangent(&p,s-.001f,&ax,&ay);
        route_path_tangent(&p,s+.001f,&bx,&by);
        assert(hypotf(ax-bx,ay-by)<.001f);
    }
    route_path_tangent(&p,p.length,&tx,&ty);
    float dx=q[count-1].x-q[count-2].x,dy=q[count-1].y-q[count-2].y;
    float len=hypotf(dx,dy);
    assert(fabsf(tx-dx/len)<.001f && fabsf(ty-dy/len)<.001f);
}
int main(void) {
    RoutePathPoint nodes[9]=NAV_POINT_INITIALIZER;
    for(int direction=-1;direction<=1;direction+=2) {
        for(unsigned leg=0;leg<8;leg++) {
            RoutePathPoint q[5];
            for(unsigned i=0;i<nav_outer_zone2_count[leg];i++) {
                RoutePathPoint n=nodes[nav_outer_zone2_nodes[leg][i]];
                q[i].x=-direction*NAV_WORLD_Y_SIGN*n.y;
                q[i].y=-direction*NAV_WORLD_X_SIGN*n.x;
            }
            check(q,nav_outer_zone2_count[leg],direction);
        }
        for(int sign=-1;sign<=1;sign+=2) {
            RoutePathPoint q[3]={{0,0},{1600,0},{1600,sign*1600}};
            check(q,3,direction);
        }
    }
    puts("PASS: 8 actual route legs, both motor signs, four turn classes: endpoints <0.02mm; tangent joins and feed valid");
    assert(nodes[1].x==1190 && nodes[1].y==260);
    puts("RAW target (1190,260) mm; center column aligned");
    return 0;
}
