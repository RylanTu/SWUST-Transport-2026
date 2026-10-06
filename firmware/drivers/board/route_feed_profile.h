#ifndef ROUTE_FEED_PROFILE_H
#define ROUTE_FEED_PROFILE_H
#include "route_path_profile.h"

typedef struct {
    float s, length, start, peak, accel, up, cruise, down;
} RouteFeedPart;
typedef struct {
    RouteFeedPart parts[ROUTE_PATH_MAX_PARTS];
    unsigned count;
    float total_ms, length;
} RouteFeedProfile;

/* Speed units match the existing timed calibration: 200 ms per mm/RPM.
 * Corner speed limits propagate into neighbouring lines before their joins.
 * The profile remains continuous; intermediate nodes never command a stop. */
static int route_feed_build_scan(RouteFeedProfile *feed,const RoutePathProfile *path,
                            float straight_rpm,float corner_rpm,float ramp_ms,
                            unsigned slow_corner,float slow_corner_rpm,
                            unsigned scan_vertex,float scan_rpm)
{
    float limits[ROUTE_PATH_MAX_PARTS],bounds[ROUTE_PATH_MAX_PARTS+1];
    float accel, s=0;
    unsigned i;
    if(!path->count || straight_rpm<=0 || corner_rpm<=0 || ramp_ms<=0 ||
       (slow_corner && slow_corner_rpm<=0) || (scan_vertex && scan_rpm<=0)) return 0;
    accel=straight_rpm/(200.0f*ramp_ms);
    for(i=0;i<path->count;++i) {
        float corner=path->parts[i].edge+1==slow_corner ?
                         fminf(corner_rpm,slow_corner_rpm):corner_rpm;
        limits[i]=(path->parts[i].radius>0 ? fminf(straight_rpm,corner):straight_rpm)/200.0f;
        if(scan_vertex && path->parts[i].edge+1==scan_vertex)
            limits[i]=fminf(limits[i],scan_rpm/200.0f);
    }
    bounds[0]=bounds[path->count]=0;
    for(i=1;i<path->count;++i) bounds[i]=fminf(limits[i-1],limits[i]);
    for(i=0;i<path->count;++i)
        bounds[i+1]=fminf(bounds[i+1],sqrtf(bounds[i]*bounds[i]+2*accel*path->parts[i].length));
    for(i=path->count;i>0;--i)
        bounds[i-1]=fminf(bounds[i-1],sqrtf(bounds[i]*bounds[i]+2*accel*path->parts[i-1].length));
    feed->count=path->count; feed->total_ms=0; feed->length=path->length;
    for(i=0;i<path->count;++i) {
        RouteFeedPart *part=&feed->parts[i];
        float end=bounds[i+1], up_distance,down_distance;
        part->s=s; part->length=path->parts[i].length; part->start=bounds[i];
        part->accel=accel;
        part->peak=fminf(limits[i],sqrtf(accel*part->length+
                         (part->start*part->start+end*end)/2));
        part->up=fmaxf(0,(part->peak-part->start)/accel);
        part->down=fmaxf(0,(part->peak-end)/accel);
        up_distance=(part->start+part->peak)*part->up/2;
        down_distance=(part->peak+end)*part->down/2;
        part->cruise=fmaxf(0,(part->length-up_distance-down_distance)/part->peak);
        feed->total_ms+=part->up+part->cruise+part->down;
        s+=part->length;
    }
    return feed->total_ms>0 && feed->total_ms<=60000;
}

/* Keep the Oct 3 acceleration profile; QR only adds an incoming-edge cap. */
static int route_feed_build_corner(RouteFeedProfile *feed,const RoutePathProfile *path,
                            float straight_rpm,float corner_rpm,float ramp_ms,
                            unsigned slow_corner,float slow_corner_rpm)
{
    return route_feed_build_scan(feed,path,straight_rpm,corner_rpm,ramp_ms,
                                slow_corner,slow_corner_rpm,0,0);
}

static int route_feed_build(RouteFeedProfile *feed,const RoutePathProfile *path,
                            float straight_rpm,float corner_rpm,float ramp_ms)
{
    return route_feed_build_corner(feed,path,straight_rpm,corner_rpm,ramp_ms,0,corner_rpm);
}

static float route_feed_distance(const RouteFeedProfile *feed,float elapsed)
{
    unsigned i;
    if(elapsed<=0) return 0;
    if(elapsed>=feed->total_ms) return feed->length;
    for(i=0;i<feed->count;++i) {
        const RouteFeedPart *p=&feed->parts[i];
        float total=p->up+p->cruise+p->down;
        if(elapsed>total) { elapsed-=total; continue; }
        if(elapsed<p->up)
            return p->s+p->start*elapsed+p->accel*elapsed*elapsed/2;
        elapsed-=p->up;
        if(elapsed<p->cruise)
            return p->s+(p->start+p->peak)*p->up/2+p->peak*elapsed;
        elapsed-=p->cruise;
        return p->s+(p->start+p->peak)*p->up/2+p->peak*p->cruise+
                    p->peak*elapsed-p->accel*elapsed*elapsed/2;
    }
    return feed->length;
}

/* Average the exact displacement over one 50 ms controller tick. Sampling
 * just the tangent at the tick start biases short, fast quarter-circle turns. */
static void route_path_position(const RoutePathProfile *path,float s,float *x,float *y)
{
    unsigned i;
    *x=*y=0;
    if(s<0) s=0;
    for(i=0;i<path->count && s>0;++i) {
        const RoutePathPart *p=&path->parts[i];
        float step=fminf(s,p->length);
        if(p->radius>0) {
            float angle=step/p->radius;
            *x+=p->radius*(sinf(angle)*p->ax+(1-cosf(angle))*p->bx);
            *y+=p->radius*(sinf(angle)*p->ay+(1-cosf(angle))*p->by);
        } else { *x+=step*p->ax; *y+=step*p->ay; }
        s-=step;
    }
}
#endif
