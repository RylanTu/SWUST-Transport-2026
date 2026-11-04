#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "robot_config.h"

#define NAV_LEG_COUNT 8U
#include "outer_right_arm_route.h"

typedef struct { int x,y; } Point;
static const Point points[9]=NAV_POINT_INITIALIZER;
static const float station_yaw[5]=NAV_STATION_YAW_INITIALIZER;
static const uint8_t target_station[7]={1,2,3,4,2,3,4};
static const uint8_t reversed[8]={0,0,0,1,1,0,1,0};

static uint8_t adjacent(uint8_t a,uint8_t b)
{
    int column=(int)(a%3)-(int)(b%3);
    int row=(int)(a/3)-(int)(b/3);
    return abs(column)+abs(row)==1;
}

static float finish_heading(unsigned leg)
{
    unsigned count=nav_outer_zone2_count[leg];
    uint8_t a=nav_outer_zone2_nodes[leg][count-2];
    uint8_t b=nav_outer_zone2_nodes[leg][count-1];
    float direction=reversed[leg] ? -1.0f:1.0f;
    float dx=points[b].x-points[a].x;
    float dy=points[b].y-points[a].y;
    float forward=-direction*NAV_WORLD_Y_SIGN*dy;
    float lateral=-direction*NAV_WORLD_X_SIGN*dx;
    float heading=-atan2f(lateral,forward)*57.2957795f;
    return heading>179.999f ? -180.0f:heading;
}

static float start_heading(unsigned leg)
{
    uint8_t a=nav_outer_zone2_nodes[leg][0];
    uint8_t b=nav_outer_zone2_nodes[leg][1];
    float direction=reversed[leg] ? -1.0f:1.0f;
    float dx=points[b].x-points[a].x;
    float dy=points[b].y-points[a].y;
    float forward=-direction*NAV_WORLD_Y_SIGN*dy;
    float lateral=-direction*NAV_WORLD_X_SIGN*dx;
    float heading=-atan2f(lateral,forward)*57.2957795f;
    return heading>179.999f ? -180.0f:heading;
}

int main(void)
{
    unsigned leg,node,total=0;
    assert(NAV_CENTER_CROSS_SPEED<NAV_ROUTE_SPEED);
    assert(nav_outer_right_arm_active(2,0));
    assert(nav_outer_right_arm_active(1,0));
    assert(!nav_outer_right_arm_active(2,1));
    for(leg=0;leg<NAV_LEG_COUNT;++leg) {
        unsigned count=nav_outer_zone2_count[leg];
        assert(count>=2 && count<=5);
        for(node=0;node<count;++node) {
            uint8_t current=nav_outer_zone2_nodes[leg][node];
            if(current==4) assert(leg==2 || leg==5);
            if(node) {
                uint8_t previous=nav_outer_zone2_nodes[leg][node-1];
                int dx=points[current].x-points[previous].x;
                int dy=points[current].y-points[previous].y;
                assert(adjacent(previous,current));
                total+=(unsigned)abs(dx)+(unsigned)abs(dy);
            }
        }
        if(leg<7 && leg!=2 && leg!=5)
            assert(fabsf(finish_heading(leg)-station_yaw[target_station[leg]])<0.01f);
    }
    assert(nav_outer_zone2_count[2]==3 && nav_outer_zone2_nodes[2][1]==4);
    assert(nav_outer_zone2_count[5]==3 && nav_outer_zone2_nodes[5][1]==4);
    /* Both rough-to-temp legs are N8->N7->N4 (roads 14 and 19), backing
     * from the rough yaw and finishing at the temp yaw. */
    assert(nav_outer_zone2_count[3]==3 && nav_outer_zone2_nodes[3][0]==7 &&
           nav_outer_zone2_nodes[3][1]==6 && nav_outer_zone2_nodes[3][2]==3);
    assert(nav_outer_zone2_count[6]==3 && nav_outer_zone2_nodes[6][0]==7 &&
           nav_outer_zone2_nodes[6][1]==6 && nav_outer_zone2_nodes[6][2]==3);
    assert(reversed[3] && reversed[6]);
    assert(NAV_ROUGH_TO_TEMP_CURVE_RADIUS_MM==NAV_CURVE_RADIUS_MM);
    assert((float)abs(points[7].x-points[6].x)>=
           2.0f*NAV_ROUGH_TO_TEMP_CURVE_RADIUS_MM);
    assert((float)abs(points[6].y-points[3].y)>=
           2.0f*NAV_ROUGH_TO_TEMP_CURVE_RADIUS_MM);
    assert(fabsf(start_heading(3)-station_yaw[3])<0.01f);
    assert(fabsf(start_heading(6)-station_yaw[3])<0.01f);
    assert(fabsf(finish_heading(3)-station_yaw[4])<0.01f);
    assert(fabsf(finish_heading(6)-station_yaw[4])<0.01f);
    assert(total==14800-4*NAV_RAW_ROAD_INSET_MM-4*NAV_TEMP_ROAD_INSET_MM-6*NAV_ROUGH_ROAD_INSET_MM);
    puts("hybrid route: configurable station-side insets, center crossings and reverse outer legs passed");
    return 0;
}
