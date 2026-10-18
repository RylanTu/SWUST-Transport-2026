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
