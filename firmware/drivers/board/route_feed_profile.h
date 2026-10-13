#ifndef ROUTE_FEED_PROFILE_H
#define ROUTE_FEED_PROFILE_H
#include "route_path_profile.h"
#include "../../app/navigation_config.h"

/* Two extra speed boundaries; geometric path parts stay unchanged. */
#define ROUTE_FEED_MAX_PARTS (ROUTE_PATH_MAX_PARTS + 2)

typedef struct {
    float s, length, start, peak, accel, decel, up, cruise, down;
} RouteFeedPart;
typedef struct {
    RouteFeedPart parts[ROUTE_FEED_MAX_PARTS];
    unsigned count;
    float total_ms, length;
} RouteFeedProfile;

/* QR at a rounded corner refers to the arc midpoint (nearest the node).
 * QR at a straight node refers to the end of its incoming edge. */
static int route_scan_reference(const RoutePathProfile *path,unsigned vertex,float *reference)
{
    unsigned i;
    float s=0;
    int found=0;
    if(vertex==NAV_QR_AT_START_VERTEX) { *reference=0;return 1; }
    for(i=0;i<path->count;++i) {
        const RoutePathPart *p=&path->parts[i];
        if(p->edge+1==vertex) {
            *reference=s+p->length*(p->radius>0 ? 0.5f:1.0f);
            found=1;
        }
        s+=p->length;
    }
    return found;
}

/* Speed units match the existing timed calibration: 200 ms per mm/RPM.
 * Corner speed limits propagate into neighbouring lines before their joins.
 * The profile remains continuous; intermediate nodes never command a stop. */
static int route_feed_build_scan_corner_soft(RouteFeedProfile *feed,const RoutePathProfile *path,
                            float straight_rpm,float corner_rpm,float ramp_ms,
                            unsigned slow_corner,float slow_corner_rpm,
                            unsigned scan_vertex,float scan_rpm,float brake_ms,float corner_brake_ms,
                            float corner_ramp_ms)
{
    float bounds[ROUTE_FEED_MAX_PARTS+1];
    uint8_t source[ROUTE_FEED_MAX_PARTS];
    float accel,s=0,reference=0,scan_begin=0,scan_end=0;
    unsigned i,n=0;
    if(corner_brake_ms<=0 || corner_ramp_ms<=0) return 0;
    if(!path->count || straight_rpm<=0 || corner_rpm<=0 || ramp_ms<=0 || brake_ms<=0 ||
       (slow_corner && slow_corner_rpm<=0) || (scan_vertex && scan_rpm<=0)) return 0;
    if(scan_vertex) {
        if(!route_scan_reference(path,scan_vertex,&reference)) return 0;
        scan_begin=fmaxf(0,reference-NAV_QR_SLOW_BEFORE_MM);
        scan_end=fminf(path->length,reference+NAV_QR_SLOW_AFTER_MM);
    }
    /* Split speed segments at the window edges, never the route geometry. */
    for(i=0;i<path->count;++i) {
        float end=s+path->parts[i].length,begin=s;
        while(begin<end) {
            float next=end;
            if(scan_vertex && scan_begin>begin && scan_begin<next) next=scan_begin;
            if(scan_vertex && scan_end>begin && scan_end<next) next=scan_end;
            if(n>=ROUTE_FEED_MAX_PARTS) return 0;
            source[n]=(uint8_t)i;
            feed->parts[n].s=begin;
            feed->parts[n++].length=next-begin;
            begin=next;
        }
        s=end;
    }
    s=0;
    accel=straight_rpm/(200.0f*ramp_ms);
    for(i=0;i<n;++i) {
        const RoutePathPart *geometry=&path->parts[source[i]];
        RouteFeedPart *part=&feed->parts[i];
        /* Use output fields as scratch to keep the MCU stack small.
         * peak holds the speed cap until the final timing pass below. */
        /* Start slowing on the straight before the selected junction. */
        float down_ms=i+1==n ? brake_ms:
            (slow_corner && geometry->radius==0 &&
             geometry->edge+1==slow_corner ? corner_brake_ms:ramp_ms);
        part->decel=straight_rpm/(200.0f*down_ms);
        /* Ease back to cruise after this corner, preserving moving joins. */
        part->accel=(slow_corner && i>0 && geometry->radius==0 &&
                   path->parts[source[i-1]].radius>0 &&
                   path->parts[source[i-1]].edge+1==slow_corner) ?
                      straight_rpm/(200.0f*corner_ramp_ms):accel;
        float corner=geometry->edge+1==slow_corner ?
                         fminf(corner_rpm,slow_corner_rpm):corner_rpm;
        part->peak=(geometry->radius>0 ? fminf(straight_rpm,corner):straight_rpm)/200.0f;
        if(scan_vertex && s<scan_end && s+part->length>scan_begin)
            part->peak=fminf(part->peak,scan_rpm/200.0f);
        s+=part->length;
    }
    s=0;
    bounds[0]=bounds[n]=0;
    for(i=1;i<n;++i) bounds[i]=fminf(feed->parts[i-1].peak,feed->parts[i].peak);
    for(i=0;i<n;++i)
        bounds[i+1]=fminf(bounds[i+1],sqrtf(bounds[i]*bounds[i]+2*feed->parts[i].accel*feed->parts[i].length));
    for(i=n;i>0;--i)
        bounds[i-1]=fminf(bounds[i-1],sqrtf(bounds[i]*bounds[i]+2*feed->parts[i-1].decel*feed->parts[i-1].length));
    feed->count=n; feed->total_ms=0; feed->length=path->length;
    for(i=0;i<n;++i) {
        RouteFeedPart *part=&feed->parts[i];
        float end=bounds[i+1], up_distance,down_distance;
        part->start=bounds[i];
        part->peak=fminf(part->peak,sqrtf((2*part->accel*part->decel*part->length+
                         part->decel*part->start*part->start+part->accel*end*end)/(part->accel+part->decel)));
        part->up=fmaxf(0,(part->peak-part->start)/part->accel);
        part->down=fmaxf(0,(part->peak-end)/part->decel);
        up_distance=(part->start+part->peak)*part->up/2;
        down_distance=(part->peak+end)*part->down/2;
        part->cruise=fmaxf(0,(part->length-up_distance-down_distance)/part->peak);
        feed->total_ms+=part->up+part->cruise+part->down;
        s+=part->length;
    }
    return feed->total_ms>0 && feed->total_ms<=60000;
}

/* Compatibility API retains the previous exit acceleration. */
static int route_feed_build_scan_braking_corner(RouteFeedProfile *feed,const RoutePathProfile *path,
                            float straight_rpm,float corner_rpm,float ramp_ms,
                            unsigned slow_corner,float slow_corner_rpm,
                            unsigned scan_vertex,float scan_rpm,float brake_ms,float corner_brake_ms)
{
    return route_feed_build_scan_corner_soft(feed,path,straight_rpm,corner_rpm,ramp_ms,
                 slow_corner,slow_corner_rpm,scan_vertex,scan_rpm,brake_ms,corner_brake_ms,ramp_ms);
}

/* Retain the existing API for callers without a separate corner brake. */
static int route_feed_build_scan_braking(RouteFeedProfile *feed,const RoutePathProfile *path,
                            float straight_rpm,float corner_rpm,float ramp_ms,
                            unsigned slow_corner,float slow_corner_rpm,
                            unsigned scan_vertex,float scan_rpm,float brake_ms)
{
    return route_feed_build_scan_braking_corner(feed,path,straight_rpm,corner_rpm,ramp_ms,
                        slow_corner,slow_corner_rpm,scan_vertex,scan_rpm,brake_ms,ramp_ms);
}

/* Compatibility entry point retains symmetric profiles for callers/tests. */
static int route_feed_build_scan(RouteFeedProfile *feed,const RoutePathProfile *path,
                            float straight_rpm,float corner_rpm,float ramp_ms,
                            unsigned slow_corner,float slow_corner_rpm,
                            unsigned scan_vertex,float scan_rpm)
{
    return route_feed_build_scan_braking(feed,path,straight_rpm,corner_rpm,ramp_ms,
                                        slow_corner,slow_corner_rpm,scan_vertex,scan_rpm,ramp_ms);
}

/* Keep the Oct 3 acceleration profile; QR only adds a local distance window. */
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
                    p->peak*elapsed-p->decel*elapsed*elapsed/2;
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
/* Apply a smooth normal offset only on the arc. Both the offset and its
 * slope vanish at the line/arc joins; left/right turns use their own normal. */
static void route_path_position_adjusted(const RoutePathProfile *path,float s,
                                         float offset,float *x,float *y)
{
    unsigned i;
    route_path_position(path,s,x,y);
    if(offset==0 || s<=0 || s>=path->length) return;
    for(i=0;i<path->count;i++) {
        const RoutePathPart *p=&path->parts[i];
        if(s>p->length) { s-=p->length;continue; }
        if(p->radius>0) {
            float angle=s/p->radius;
            float fade=sinf(2*angle);
            float amount=offset*fade*fade;
            *x+=amount*(-sinf(angle)*p->ax+cosf(angle)*p->bx);
            *y+=amount*(-sinf(angle)*p->ay+cosf(angle)*p->by);
        }
        return;
    }
}

#endif
