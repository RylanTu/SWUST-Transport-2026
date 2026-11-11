#ifndef ROUTE_PATH_PROFILE_H
#define ROUTE_PATH_PROFILE_H
#include <stdint.h>
#include <math.h>

#define ROUTE_PATH_MAX_POINTS 9
#define ROUTE_PATH_MAX_PARTS (2 * ROUTE_PATH_MAX_POINTS)
#define ROUTE_PATH_HALF_PI 1.57079632679f
/* 兼容近直角连接；当前中心列共线，普通90度弯不受影响。 */
#define ROUTE_PATH_RIGHT_ANGLE_DOT_MAX 0.023f
typedef struct { float x,y; } RoutePathPoint;
typedef struct {
    float length, ax,ay,bx,by,radius;
    uint8_t smooth; /* 1: curvature-continuous 90 degree bend. */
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
        if (fabsf(dot)<ROUTE_PATH_RIGHT_ANGLE_DOT_MAX) corners[i]=1;
        /* Preserve the original start-to-road connector.  Its first join may
         * change translation direction without stopping; later joins retain
         * the normal straight, rounded-90-degree, or shallow-angle rules. */
        else if (dot<0.999f &&
                 !(allow_shallow_join && ((i==1 && dot>-0.98f) || dot>0.98f)))
            return 0;
    }
    for(i=0;i+1<count;++i) {
        RoutePathPart *part;
        float line=lengths[i]-radius*(corners[i]+corners[i+1]);
        if(line<0.0f) return 0;
        if(line>0.0f) {
            part=&path->parts[path->count++];
            part->smooth=0; part->edge=i; part->length=line; part->ax=dx[i]; part->ay=dy[i];
            part->bx=part->by=part->radius=0;
            path->length+=line;
        }
        if(corners[i+1]) {
            part=&path->parts[path->count++];
            part->smooth=0; part->edge=i; part->length=ROUTE_PATH_HALF_PI*radius;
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

/* Keep the original start connector and its road-entry node in one motion. */
static int route_path_build_start(RoutePathProfile *path,const RoutePathPoint *p,
                                  unsigned count,float radius)
{ return route_path_build_mode(path,p,count,radius,1); }

/* Heading smoothstep gives zero curvature at both joins. The length is
 * 1.5*pi/2*R, so peak curvature is exactly 1/R. Gauss integration evaluates
 * displacement in the incoming/outgoing tangent basis (bounded 8 samples). */
static float route_smooth_angle(float u)
{ return ROUTE_PATH_HALF_PI*u*u*(3.0f-2.0f*u); }
static void route_smooth_integral(float u,float *a,float *b)
{
    static const float nodes[4]={.1834346425f,.5255324099f,.7966664774f,.9602898565f};
    static const float weights[4]={.3626837834f,.3137066459f,.2223810345f,.1012285363f};
    unsigned i; float half=.5f*u;
    *a=*b=0;
    for(i=0;i<4;i++) {
        float t0=route_smooth_angle(half*(1-nodes[i]));
        float t1=route_smooth_angle(half*(1+nodes[i]));
        *a+=weights[i]*(cosf(t0)+cosf(t1))*half;
        *b+=weights[i]*(sinf(t0)+sinf(t1))*half;
    }
}
static float route_smooth_extent(float radius)
{
    float a,b;route_smooth_integral(1,&a,&b);
    return a*1.5f*ROUTE_PATH_HALF_PI*radius;
}
/* Isolated test only. Caller supplies full tangent-intersection coordinates. */
static int route_path_build_smooth(RoutePathProfile *path,const RoutePathPoint *p,
                                   unsigned count,float radius)
{
    unsigned i;
    if(!route_path_build(path,p,count,route_smooth_extent(radius))) return 0;
    path->length=0;
    for(i=0;i<path->count;i++) {
        RoutePathPart *part=&path->parts[i];
        if(part->radius>0) {
            part->smooth=1;part->radius=radius;
            part->length=1.5f*ROUTE_PATH_HALF_PI*radius;
        }
        path->length+=part->length;
    }
    return 1;
}

/* Upgrade only corners with enough straight clearance. Short corners retain
 * their original circle; forward/reverse smooth turns use separately measured compensation. */
static void route_path_upgrade_motion_adjusted(RoutePathProfile *path,int drive_direction,
                                       int preserve_start,int compensate,int cancel_forward_right_exit,
                                       float entry_adjust,float exit_adjust)
{
    unsigned i; path->length=0;
    for(i=1;i+1<path->count;i++) {
        RoutePathPart *c=&path->parts[i],*a=&path->parts[i-1],*b=&path->parts[i+1];
        float extra,entry=0,exit=0,cross;
        if(c->radius<=0 || c->smooth || a->radius>0 || b->radius>0 ||
           (preserve_start && c->edge==0)) continue;
        extra=route_smooth_extent(c->radius)-c->radius;
        cross=c->ax*c->by-c->ay*c->bx;
        if(compensate) {
            /* Cross>0 means negative yaw: chassis nose turns right,
             * including reverse driving. Calibration uses this yaw convention. */
            if(drive_direction>0) {
                entry=cross>0 ? -26.0f:44.0f;
                exit=cross>0 ? (cancel_forward_right_exit ? 0.0f:44.0f):-6.0f;
            } else {
                entry=cross>0 ? 94.0f:14.0f;
                exit=cross>0 ? 44.0f:-16.0f;
            }
        }
        if(compensate) { entry+=entry_adjust;exit+=exit_adjust; }
        if(a->length<extra || b->length<extra ||
           a->length-extra+entry<.01f || b->length-extra+exit<.01f) continue;
        a->length+=entry-extra;b->length+=exit-extra;
        c->smooth=1;c->length=1.5f*ROUTE_PATH_HALF_PI*c->radius;
    }
    for(i=0;i<path->count;i++) path->length+=path->parts[i].length;
}

static void route_path_upgrade_motion_mode(RoutePathProfile *path,int direction,int preserve,int compensate,int cancel)
{ route_path_upgrade_motion_adjusted(path,direction,preserve,compensate,cancel,0,0); }

static void route_path_upgrade_motion(RoutePathProfile *path,int direction,int preserve,int compensate)
{ route_path_upgrade_motion_mode(path,direction,preserve,compensate,0); }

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
        float a=part->smooth ? route_smooth_angle(s/part->length):s/part->radius;
        float length;
        *x=cosf(a)*part->ax+sinf(a)*part->bx;
        *y=cosf(a)*part->ay+sinf(a)*part->by;
        /* 近直角用两侧实际方向构造弯道，航向切线仍返回单位向量。 */
        length=sqrtf(*x * *x + *y * *y);
        *x/=length; *y/=length;
    } else { *x=part->ax; *y=part->ay; }
}
#endif
