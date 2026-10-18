#ifndef ROUTE_PATH_PROFILE_H
#define ROUTE_PATH_PROFILE_H
#include <stdint.h>
#include <math.h>

#define ROUTE_PATH_MAX_POINTS 9
#define ROUTE_PATH_MAX_PARTS (2 * ROUTE_PATH_MAX_POINTS)
#define ROUTE_PATH_HALF_PI 1.57079632679f
typedef struct { float x,y; } RoutePathPoint;
typedef struct {
    float length, ax,ay,bx,by,radius;
    unsigned edge; /* 当前输入边对应的直线和后续圆弧。 */
} RoutePathPart;
typedef struct {
    RoutePathPart parts[ROUTE_PATH_MAX_PARTS];
    uint8_t count;
    float length;
} RoutePathProfile;

/* 整条道路折线编译为连续路径；每个弯占用两侧半径长度，相邻弯共用中间直线，同向节点直接通过，掉头需原地转向。 */
static int route_path_build_mode(RoutePathProfile *path,const RoutePathPoint *p,
                                 unsigned count,float radius,uint8_t allow_shallow_join)
{
    float dx[ROUTE_PATH_MAX_POINTS],dy[ROUTE_PATH_MAX_POINTS];
    float lengths[ROUTE_PATH_MAX_POINTS];
    unsigned char corners[ROUTE_PATH_MAX_POINTS] = {0};
    unsigned i;
    path->count=0; path->length=0;
    if (count<2 || count>ROUTE_PATH_MAX_POINTS || radius<=0) return 0;
    for(i=0;i+1<count;++i) {
        dx[i]=p[i+1].x-p[i].x; dy[i]=p[i+1].y-p[i].y;
        lengths[i]=sqrtf(dx[i]*dx[i]+dy[i]*dy[i]);
        if (lengths[i]<0.01f) return 0;
        dx[i]/=lengths[i]; dy[i]/=lengths[i];
    }
    for(i=1;i+1<count;++i) {
        float dot=dx[i-1]*dx[i]+dy[i-1]*dy[i];
        if (fabsf(dot)<0.001f) corners[i]=1;
        else if (dot<0.999f && !(allow_shallow_join && dot>0.98f)) return 0;
    }
    for(i=0;i+1<count;++i) {
        RoutePathPart *part;
        float line=lengths[i]-radius*(corners[i]+corners[i+1]);
        if(line<0.0f) return 0;
        if(line>0.0f) {
            part=&path->parts[path->count++];
            part->edge=i; part->length=line; part->ax=dx[i]; part->ay=dy[i];
            part->bx=part->by=part->radius=0;
            path->length+=line;
        }
        if(corners[i+1]) {
            part=&path->parts[path->count++];
            part->edge=i; part->length=ROUTE_PATH_HALF_PI*radius;
            part->ax=dx[i]; part->ay=dy[i];
            part->bx=dx[i+1]; part->by=dy[i+1]; part->radius=radius;
            path->length+=part->length;
        }
    }
    return path->count>0;
}

static int route_path_build(RoutePathProfile *path,const RoutePathPoint *p,
                            unsigned count,float radius)
{ return route_path_build_mode(path,p,count,radius,0); }

/* The zone-2 start connector meets the outer road at a shallow angle.  Keep
 * that small join continuous while retaining normal rounded 90-degree turns. */
static int route_path_build_start(RoutePathProfile *path,const RoutePathPoint *p,
                                  unsigned count,float radius)
{ return route_path_build_mode(path,p,count,radius,1); }

static void route_path_tangent(const RoutePathProfile *path,float s,
                                float *x,float *y)
{
    unsigned i;
    const RoutePathPart *part=&path->parts[path->count-1];
    for(i=0;i<path->count;++i) {
        part=&path->parts[i];
        if(s<=part->length || i+1==path->count) break;
        s-=part->length;
    }
    if(s<0) s=0;
    if(s>part->length) s=part->length;
    if(part->radius>0) {
        float a=s/part->radius;
        *x=cosf(a)*part->ax+sinf(a)*part->bx;
        *y=cosf(a)*part->ay+sinf(a)*part->by;
    } else { *x=part->ax; *y=part->ay; }
}
#endif
