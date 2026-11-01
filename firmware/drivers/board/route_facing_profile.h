#ifndef ROUTE_FACING_PROFILE_H
#define ROUTE_FACING_PROFILE_H

#include <math.h>
#include "route_feed_profile.h"

/* 路径坐标x为道路0°时的车头方向，y为车身右侧方向。倒车点列已整体反向，
 * 所以切线仍表示车头方向，而drive_direction只决定实际前进速度的正负。 */
static float route_facing_heading(const RoutePathProfile *path,float distance)
{
    float tx,ty,heading;
    route_path_tangent(path,distance,&tx,&ty);
    heading=-atan2f(ty,tx)*57.2957795f;
    return heading>179.999f ? -180.0f:heading;
}

/* Symmetric spatial averaging: smooth curvature steps without changing geometry.
 * Unwrap against center tangent so +/-180 never creates a false full rotation. */
static float route_facing_heading_blended(const RoutePathProfile *path,float distance,float width)
{
    float center=route_facing_heading(path,distance),sum=0;
    float left=distance-width*.5f,right=distance+width*.5f,start=0;
    unsigned i;
    if(width<=0) return center;
    for(i=0;i<path->count;i++) if(path->parts[i].smooth) return center;
    /* Heading is linear in arc length within each line/arc. Integrate exactly
     * instead of point sampling, which would introduce small rate steps. */
    for(i=0;i<path->count;i++) {
        float end=start+path->parts[i].length;
        float a=fmaxf(left,start),b=fminf(right,end);
        if(b>a) {
            const RoutePathPart *part=&path->parts[i];
            float h0=-atan2f(part->ay,part->ax)*57.2957795f;
            float turn=0;
            float da,db;
            if(part->radius>0) {
                turn=-atan2f(part->by,part->bx)*57.2957795f-h0;
                while(turn>180) turn-=360;
                while(turn< -180) turn+=360;
            }
            da=h0+turn*(a-start)/part->length-center;
            db=h0+turn*(b-start)/part->length-center;
            while(da>180) da-=360;
            while(da< -180) da+=360;
            while(db>180) db-=360;
            while(db< -180) db+=360;
            sum+=(da+db)*.5f*(b-a);
        }
        start=end;
    }
    if(left<0) {
        float d=route_facing_heading(path,0)-center;
        while(d>180) d-=360;
        while(d< -180) d+=360;
        sum+=d*(-left);
    }
    if(right>path->length) {
        float d=route_facing_heading(path,path->length)-center;
        while(d>180) d-=360;
        while(d< -180) d+=360;
        sum+=d*(right-path->length);
    }
    center+=sum/width;
    while(center>180) center-=360;
    while(center< -180) center+=360;
    return center;
}

static float route_facing_yaw_feedforward(const RoutePathProfile *path,float from,float to,
                                          float width,float dt_ms,float rpm_per_deg_s)
{
    float d;
    if(to<=from || dt_ms<=0) return 0;
    d=route_facing_heading_blended(path,to,width)-
      route_facing_heading_blended(path,from,width);
    while(d>180) d-=360;
    while(d< -180) d+=360;
    return d*1000.0f/dt_ms*rpm_per_deg_s;
}

/* Preserve map displacement while the chassis rotates ahead of the tangent. */
static void route_displacement_to_body(float dx,float dy,float measured_yaw,int direction,
                                       float *forward,float *lateral)
{
    float h=measured_yaw*.01745329252f;
    *forward=direction*(dx*cosf(h)-dy*sinf(h));
    *lateral=direction*(dx*sinf(h)+dy*cosf(h));
}

static float route_facing_step_mm(const RoutePathProfile *path,float from,float to,
                                  float offset,int drive_direction)
{
    float x0,y0,x1,y1;
    float dx,dy;
    route_path_position_adjusted(path,from,offset,&x0,&y0);
    route_path_position_adjusted(path,to,offset,&x1,&y1);
    dx=x1-x0;dy=y1-y0;
    return (drive_direction<0 ? -1.0f:1.0f)*sqrtf(dx*dx+dy*dy);
}

#endif
