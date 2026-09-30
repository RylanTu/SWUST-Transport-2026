#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../drivers/board/route_path_profile.h"
static void check(const RoutePathPoint *points,unsigned count)
{
    RoutePathProfile path;
    float x=points[0].x,y=points[0].y,s;
    unsigned i;
    assert(route_path_build(&path,points,count,80));
    for(s=0;s<path.length;s+=0.25f) {
        float dx,dy,step=fminf(0.25f,path.length-s);
        route_path_tangent(&path,s+step/2,&dx,&dy);
        assert(fabsf(dx*dx+dy*dy-1)<0.001f);
        x+=dx*step; y+=dy*step;
    }
    assert(fabsf(x-points[count-1].x)<0.5f);
    assert(fabsf(y-points[count-1].y)<0.5f);
    s=0;
    for(i=0;i+1<path.count;++i) {
        float ax,ay,bx,by;
        s+=path.parts[i].length;
        route_path_tangent(&path,s-0.001f,&ax,&ay);
        route_path_tangent(&path,s+0.001f,&bx,&by);
        assert(fabsf(ax-bx)+fabsf(ay-by)<0.001f);
    }
}
int main(void)
{
    RoutePathProfile profile;
    const RoutePathPoint zigzag[]={{0,0},{925,0},{925,925},{1850,925},{1850,1850}};
    const RoutePathPoint left[]={{0,0},{0,925},{-925,925},{-925,1850}};
    const RoutePathPoint straight[]={{0,0},{925,0},{1850,0}};
    const RoutePathPoint reverse[]={{0,0},{925,0},{0,0}};
    const RoutePathPoint too_short[]={{0,0},{925,0},{925,100},{1850,100}};
    check(zigzag,5); check(left,4); check(straight,3);
    assert(!route_path_build(&profile,reverse,3,80));
    assert(!route_path_build(&profile,too_short,4,80));
    assert(!route_path_build(&profile,straight,1,80));
    puts("continuous path: multiple bends preserve endpoints and tangent continuity");
    return 0;
}
