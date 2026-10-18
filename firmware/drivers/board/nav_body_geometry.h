#ifndef NAV_BODY_GEOMETRY_H
#define NAV_BODY_GEOMETRY_H

#include <math.h>

static void nav_world_to_body(float x,float y,float heading,
                              float world_x_sign,float world_y_sign,
                              float *forward,float *lateral)
{
    float angle=heading*0.01745329252f;
    float canonical_forward=-world_y_sign*y;
    float canonical_lateral=-world_x_sign*x;
    float sine,cosine;
    if(fabsf(heading)<0.01f) { sine=0;cosine=1; }
    else if(fabsf(heading-90.0f)<0.01f) { sine=1;cosine=0; }
    else if(fabsf(heading+90.0f)<0.01f) { sine=-1;cosine=0; }
    else if(fabsf(fabsf(heading)-180.0f)<0.01f) { sine=0;cosine=-1; }
    else { sine=sinf(angle);cosine=cosf(angle); }
    *forward=canonical_forward*cosine-canonical_lateral*sine;
    *lateral=canonical_forward*sine+canonical_lateral*cosine;
}

#endif
