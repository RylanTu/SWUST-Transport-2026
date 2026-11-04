#include <assert.h>
#include <stdio.h>
#include "../app/robot_config.h"
typedef struct {int x,y;} Point;
static const Point points[9]=NAV_POINT_INITIALIZER;
int main(void) {
 unsigned row;
 assert(NAV_TEMP_ROAD_INSET_MM>0);
 for(row=0;row<3;++row) {
  unsigned left=row*3, middle=left+1;
  assert(points[left].x==275+NAV_TEMP_ROAD_INSET_MM);
  assert(points[middle].x==1200 && points[left+2].x==2125);
  assert(points[middle].x-points[left].x==925-NAV_TEMP_ROAD_INSET_MM);
  assert(points[left].x-points[middle].x==-(925-NAV_TEMP_ROAD_INSET_MM));
 }
 assert(points[3].y-points[0].y==925-NAV_RAW_ROAD_INSET_MM);
 assert(points[6].y-points[3].y==925-NAV_ROUGH_ROAD_INSET_MM);
 puts("station-side roads: N7 corner and N4 temp arrival share the configured safety inset");
}
