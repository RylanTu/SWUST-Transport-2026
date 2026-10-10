#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../drivers/board/route_feed_profile.h"
#include "../drivers/board/route_curve_profile.h"
#include "../app/navigation_config.h"

static void check(const RoutePathPoint *points,unsigned count,float speed,float corner,float ramp)
{
    RoutePathProfile path;
    RouteFeedProfile feed;
    float t,x=0,y=0,ex=0,ey=0,last=0;
    unsigned i;
    assert(route_path_build(&path,points,count,80));
    assert(route_feed_build(&feed,&path,speed,corner,ramp));
    assert(route_feed_distance(&feed,-1)==0);
    assert(fabsf(route_feed_distance(&feed,feed.total_ms+100)-path.length)<.01f);
    for(i=0;i<feed.count;++i) {
        assert(feed.parts[i].peak<=speed/200+.001f);
        if(path.parts[i].radius>0 && path.length>1000)
            assert(fabsf(feed.parts[i].peak-corner/200)<.001f);
    }
    for(t=0;t<feed.total_ms;t+=50) {
        float x0,y0,x1,y1,s=route_feed_distance(&feed,t);
        float next=route_feed_distance(&feed,t+50),xc,yc;
        int xr,yr;
        assert(s>=last-.01f && next>=s);
        assert(next-s<=speed/200*50+.02f);
        route_path_position(&path,s,&x0,&y0);
        route_path_position(&path,next,&x1,&y1);
        xc=(x1-x0)*4*NAV_FORWARD_DISTANCE_SCALE/2.5f+ex;
        yc=(y1-y0)*4*NAV_LATERAL_DISTANCE_SCALE/2.5f+ey;
        xr=(int)roundf(xc); yr=(int)roundf(yc);
        ex=xc-xr; ey=yc-yr;
        x+=xr/4.0f*2.5f/NAV_FORWARD_DISTANCE_SCALE;
        y+=yr/4.0f*2.5f/NAV_LATERAL_DISTANCE_SCALE;
        last=s;
    }
    assert(fabsf(x-(points[count-1].x-points[0].x))<.15f);
    assert(fabsf(y-(points[count-1].y-points[0].y))<.15f);
}

/* All moving corners share the speed cap; straight parts keep route speed. */
static void check_corner(const RoutePathPoint *points,unsigned count,unsigned slow_corner)
{
    RoutePathProfile path;
    RouteFeedProfile feed;
    float t,x=0,y=0;
    unsigned i,lines=0;
    assert(route_path_build(&path,points,count,NAV_CURVE_RADIUS_MM));
    assert(route_feed_build_corner(&feed,&path,NAV_ROUTE_SPEED,NAV_CURVE_SPEED,
                                   NAV_ROUTE_RAMP_MS,slow_corner,NAV_CENTER_CURVE_SPEED));
    for(i=0;i<path.count;++i) {
        float cap=NAV_ROUTE_SPEED;
        if(path.parts[i].radius>0) {
            cap=fminf(cap,NAV_CURVE_SPEED);
            if(path.parts[i].edge+1==slow_corner)cap=fminf(cap,NAV_CENTER_CURVE_SPEED);
            assert(fabsf(feed.parts[i].peak-cap/200)<.001f);
        }
        assert(feed.parts[i].peak<=cap/200+.001f);
        if(path.parts[i].radius==0) {
            ++lines;
            assert(fabsf(feed.parts[i].peak-cap/200)<.001f);
        }
        if(i+1<feed.count) {
            float end=feed.parts[i].peak-feed.parts[i].accel*feed.parts[i].down;
            assert(end>0 && feed.parts[i+1].start>0);
            assert(fabsf(end-feed.parts[i+1].start)<.001f);
        }
    }
    assert(lines);
    for(t=0;t<feed.total_ms;t+=50) {
        float x0,y0,x1,y1;
        route_path_position(&path,route_feed_distance(&feed,t),&x0,&y0);
        route_path_position(&path,route_feed_distance(&feed,t+50),&x1,&y1);
        x+=x1-x0;y+=y1-y0;
    }
    assert(fabsf(x-(points[count-1].x-points[0].x))<.15f);
    assert(fabsf(y-(points[count-1].y-points[0].y))<.15f);
    assert(!route_feed_build_corner(&feed,&path,NAV_ROUTE_SPEED,100,300,1,0));
}

/* Slower endpoint braking must retain endpoints and moving corner joins. */
static void check_braking(const RoutePathPoint *points,unsigned count)
{
    RoutePathProfile path;
    RouteFeedProfile feed;
    float previous=0,t;
    unsigned i;
    assert(route_path_build(&path,points,count,100));
    assert(route_feed_build_scan_braking(&feed,&path,200,100,300,0,60,0,130,600));
    assert(fabsf(feed.parts[feed.count-1].decel-feed.parts[0].accel/2)<.00001f);
    for(i=0;i+1<feed.count;i++) {
        float end=feed.parts[i].peak-feed.parts[i].decel*feed.parts[i].down;
        assert(end>0 && fabsf(end-feed.parts[i+1].start)<.001f);
    }
    for(t=0;t<feed.total_ms;t+=7) {
        float current=route_feed_distance(&feed,t);
        assert(current>=previous-.001f && current<=path.length+.001f);
        previous=current;
    }
    assert(fabsf(route_feed_distance(&feed,feed.total_ms)-path.length)<.001f);
    assert(fabsf(feed.parts[feed.count-1].down-600)<.1f);
}

/* N5 brakes earlier; the other corners and final endpoint keep their profiles. */
static void check_center_braking(void)
{
    const RoutePathPoint points[]={{0,0},{925,0},{925,925},{1850,925}};
    RoutePathProfile path;
    RouteFeedProfile old_feed,new_feed;
    unsigned i;
    assert(route_path_build(&path,points,4,100));
    assert(route_feed_build_scan_braking(&old_feed,&path,200,100,450,1,60,0,130,600));
    assert(route_feed_build_scan_braking_corner(&new_feed,&path,200,100,450,
                  1,60,0,130,600,700));
    assert(new_feed.parts[0].decel<old_feed.parts[0].decel);
    assert(new_feed.parts[0].down>old_feed.parts[0].down);
    for(i=1;i<path.count;i++)
        assert(fabsf(new_feed.parts[i].decel-old_feed.parts[i].decel)<.000001f);
    for(i=0;i+1<path.count;i++) {
        float end=new_feed.parts[i].peak-new_feed.parts[i].decel*new_feed.parts[i].down;
        assert(end>0 && fabsf(end-new_feed.parts[i+1].start)<.001f);
    }
    assert(fabsf(route_feed_distance(&new_feed,new_feed.total_ms)-path.length)<.001f);
    puts("N5: earlier incoming braking, continuous joins, unchanged endpoint");
}

static void check_soft_center_exit(void)
{
    const RoutePathPoint points[]={{0,0},{925,0},{925,925},{1850,925}};
    RoutePathProfile path;
    RouteFeedProfile feed,normal;
    unsigned i;
    float t,last=0;
    assert(route_path_build(&path,points,4,NAV_CURVE_RADIUS_MM));
    assert(route_feed_build_scan_corner_soft(&feed,&path,NAV_ROUTE_SPEED,NAV_CURVE_SPEED,
             NAV_ROUTE_RAMP_MS,1,55,0,NAV_QR_SPEED,NAV_ROUTE_BRAKE_MS,
             700,700));
    assert(route_feed_build_scan_braking_corner(&normal,&path,NAV_ROUTE_SPEED,NAV_CURVE_SPEED,
             NAV_ROUTE_RAMP_MS,1,55,0,NAV_QR_SPEED,NAV_ROUTE_BRAKE_MS,
             700));
    assert(feed.parts[2].accel<normal.parts[2].accel);
    assert(fabsf(feed.parts[2].accel-NAV_ROUTE_SPEED/(200.0f*700))<.000001f);
    for(i=0;i<feed.count;i++) {
        assert(feed.parts[i].decel==normal.parts[i].decel);
        if(i!=2) assert(feed.parts[i].accel==normal.parts[i].accel);
        if(path.parts[i].radius>0 && path.parts[i].edge==0)
            assert(feed.parts[i].peak<=55/200.0f+.001f);
        if(i+1<feed.count) {
            float end=feed.parts[i].peak-feed.parts[i].decel*feed.parts[i].down;
            assert(end>0 && fabsf(end-feed.parts[i+1].start)<.001f);
        }
    }
    for(t=0;t<feed.total_ms;t+=7) {
        float distance=route_feed_distance(&feed,t);
        assert(distance>=last-.001f && distance<=path.length+.001f);last=distance;
    }
    assert(fabsf(route_feed_distance(&feed,feed.total_ms)-path.length)<.001f);
    puts("N5 soft exit: lower curve speed, gentler exit only, continuous speed and unchanged endpoint");
}

/* Production N5 speed must match an ordinary bend, with moving joins. */
static void check_current_center_matches_normal(void)
{
    const RoutePathPoint points[]={{0,0},{925,0},{925,925},{1850,925}};
    RoutePathProfile path;
    RouteFeedProfile center,normal;
    unsigned i;
    assert(route_path_build(&path,points,4,NAV_CURVE_RADIUS_MM));
    assert(route_feed_build_scan_corner_soft(&center,&path,NAV_ROUTE_SPEED,NAV_CURVE_SPEED,
        NAV_ROUTE_RAMP_MS,1,NAV_CENTER_CURVE_SPEED,0,NAV_QR_SPEED,NAV_ROUTE_BRAKE_MS,
        NAV_CENTER_CURVE_BRAKE_MS,NAV_CENTER_CURVE_RAMP_MS));
    assert(route_feed_build_scan_braking(&normal,&path,NAV_ROUTE_SPEED,NAV_CURVE_SPEED,
        NAV_ROUTE_RAMP_MS,0,NAV_CURVE_SPEED,0,NAV_QR_SPEED,NAV_ROUTE_BRAKE_MS));
    assert(center.total_ms>=normal.total_ms);
    for(i=0;i<center.count;++i) {
        const RouteFeedPart *c=&center.parts[i],*n=&normal.parts[i];
        assert(c->start>0 || i==0);
        assert(fabsf(c->peak-n->peak)<.000001f);
        assert(c->accel<=n->accel);
        assert(c->decel<=n->decel);
        if(i+1<center.count) {
            float end=c->peak-c->decel*c->down;
            assert(end>0 && fabsf(end-center.parts[i+1].start)<.001f);
        }
        if(path.parts[i].radius>0)
            assert(fabsf(c->peak-NAV_CURVE_SPEED/200.0f)<.001f);
    }
    assert(fabsf(route_feed_distance(&center,center.total_ms)-path.length)<.001f);
    puts("Current N5: same corner speed with softer ramps, nonzero joins, exact endpoint");
}

/* QR slowdown is a distance window, not an entire incoming road edge. */
static void check_scan_window(const RoutePathPoint *points,unsigned count,unsigned vertex)
{
    RoutePathProfile path;
    RouteFeedProfile feed;
    float reference,begin,end,elapsed=0,last_speed=0,sum=0;
    unsigned i;
    int normal_before=0,normal_after=0;
    assert(route_path_build(&path,points,count,NAV_CURVE_RADIUS_MM));
    assert(route_scan_reference(&path,vertex,&reference));
    begin=fmaxf(0,reference-NAV_QR_SLOW_BEFORE_MM);
    end=fminf(path.length,reference+NAV_QR_SLOW_AFTER_MM);
    assert(route_feed_build_scan_corner_soft(&feed,&path,NAV_ROUTE_SPEED,NAV_CURVE_SPEED,
        NAV_ROUTE_RAMP_MS,0,NAV_CURVE_SPEED,vertex,NAV_QR_SPEED,
        NAV_ROUTE_BRAKE_MS,NAV_CENTER_CURVE_BRAKE_MS,NAV_CENTER_CURVE_RAMP_MS));
    for(i=0;i<feed.count;++i) {
        const RouteFeedPart *p=&feed.parts[i];
        float duration=p->up+p->cruise+p->down;
        float middle=p->s+p->length/2,geometry_s=0;
        unsigned j;
        assert(fabsf(p->s-sum)<.01f);
        assert(fabsf(p->start-last_speed)<.001f);
        if(i) assert(p->start>0); /* No stop at QR/window boundaries. */
        if(middle>begin && middle<end) assert(p->peak<=NAV_QR_SPEED/200.0f+.001f);
        if(p->s+p->length<=begin+.01f && p->peak>=NAV_ROUTE_SPEED/200.0f-.001f) normal_before=1;
        if(p->s>=end-.01f && p->peak>=NAV_ROUTE_SPEED/200.0f-.001f) normal_after=1;
        for(j=0;j<path.count;++j) {
            if(middle<geometry_s+path.parts[j].length) {
                if(path.parts[j].radius>0) assert(p->peak<=NAV_CURVE_SPEED/200.0f+.001f);
                break;
            }
            geometry_s+=path.parts[j].length;
        }
        sum+=p->length;elapsed+=duration;
        assert(fabsf(route_feed_distance(&feed,elapsed)-sum)<.05f);
        last_speed=p->peak-p->decel*p->down;
    }
    assert(fabsf(sum-path.length)<.01f);
    assert(fabsf(last_speed)<.001f);
    assert(route_feed_distance(&feed,feed.total_ms)==path.length);
    if(begin>1000) assert(normal_before);
    if(path.length-end>1000) assert(normal_after);
}

int main(void)
{
    check_current_center_matches_normal();
    check_soft_center_exit();
    check_center_braking();
    const RoutePathPoint left[]={{0,0},{925,0},{925,-925}};
    const RoutePathPoint right[]={{0,0},{925,0},{925,925}};
    const RoutePathPoint zigzag[]={{0,0},{0,925},{925,925},{925,1850},{0,1850}};
    const RoutePathPoint straight[]={{0,0},{925,0},{1850,0}};
    const RoutePathPoint short_line[]={{0,0},{125,0}};
    RoutePathProfile path;
    RouteFeedProfile feed;
    float t,x=0,y=0,base,total,max_error=0;
    {
        const RoutePathPoint scan_line[]={{0,0},{2200,0},{4400,0}};
        const RoutePathPoint scan_corner[]={{0,0},{2200,0},{2200,2200}};
        const RoutePathPoint scan_short[]={{0,0},{100,0},{200,0}};
        const RoutePathPoint scan_max[]={{0,0},{1800,0},{1800,1800},{3600,1800},
            {3600,3600},{5400,3600},{5400,5400},{7200,5400},{7200,7200}};
        check_scan_window(scan_line,3,1);
        check_scan_window(scan_corner,3,1);
        check_scan_window(scan_line,3,NAV_QR_AT_START_VERTEX);
        check_scan_window(scan_short,3,1);
        check_scan_window(scan_max,9,4);
    }
    check_braking(straight,3);check_braking(left,3);check_braking(right,3);
    check_braking(zigzag,5);
    check_corner(straight,3,0);check_corner(left,3,0);check_corner(right,3,0);
    check_corner(left,3,1);check_corner(right,3,1);
    check_corner(zigzag,5,0);check_corner(zigzag,5,2);
    check(left,3,130,130,600);check(right,3,130,130,600);check(zigzag,5,130,130,600);
    check(straight,3,130,130,600);check(short_line,2,130,130,600);
    /* Current firmware: reduced corner speed with software ramps must still
     * integrate to the same commanded endpoints without intermediate stops. */
    check(left,3,NAV_ROUTE_SPEED,NAV_CURVE_SPEED,NAV_ROUTE_RAMP_MS);
    check(right,3,NAV_ROUTE_SPEED,NAV_CURVE_SPEED,NAV_ROUTE_RAMP_MS);
    check(zigzag,5,NAV_ROUTE_SPEED,NAV_CURVE_SPEED,NAV_ROUTE_RAMP_MS);
    check(straight,3,NAV_ROUTE_SPEED,NAV_CURVE_SPEED,NAV_ROUTE_RAMP_MS);
    check(short_line,2,NAV_ROUTE_SPEED,NAV_CURVE_SPEED,NAV_ROUTE_RAMP_MS);
    assert(route_path_build(&path,right,3,80));
    assert(route_feed_build(&feed,&path,130,75,600));
    assert(feed.parts[1].peak<=75.0f/200+.001f);
    assert(!route_feed_build(&feed,&path,0,130,600));
    /* Reproduce the former start-of-tick tangent at full speed. */
    base=path.length*200/130; total=ceilf(base)+400;
    for(t=0;t<total;t+=50) {
        float dx,dy,expected_x,expected_y,scale=route_curve_speed_scale(t,total,400);
        float s=path.length*route_curve_progress_ms(t,total,400)/(total-400);
        route_path_tangent(&path,s,&dx,&dy);
        x+=(int)(dx*130*NAV_FORWARD_DISTANCE_SCALE/2.5f*scale)/4.0f*2.5f/NAV_FORWARD_DISTANCE_SCALE;
        y+=(int)(dy*130*NAV_LATERAL_DISTANCE_SCALE/2.5f*scale)/4.0f*2.5f/NAV_LATERAL_DISTANCE_SCALE;
        route_path_position(&path,path.length*route_curve_progress_ms(t+50,total,400)/(total-400),
                            &expected_x,&expected_y);
        max_error=fmaxf(max_error,hypotf(x-expected_x,y-expected_y));
    }
    assert(isfinite(x) && isfinite(y));
    printf("full-speed 50 ms curve: old max trace error %.2f mm, endpoint %.2f mm; integrated commands <0.15 mm/axis\n",
           max_error,hypotf(x-925,y-925));
    /* Exercise the standalone geometry alongside the common path geometry. */
    assert(fabsf(route_curve_length(925,925,80)-path.length)<.01f);
    route_curve_tangent(path.length,925,925,80,1,0,0,1,&x,&y);
    assert(x==0 && y==1);
    return 0;
}
