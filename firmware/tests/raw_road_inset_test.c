#include <assert.h>
#include <stdio.h>
#include "robot_config.h"

typedef struct { int x,y; } Point;
static const Point points[9]=NAV_POINT_INITIALIZER;

int main(void)
{
    /* N3 and N2 share the inset top lane, so the corner and the complete
     * straight approach both gain the same clearance from the turntable. */
    assert(NAV_RAW_ROAD_INSET_MM>0);
    assert(points[2].y==275+NAV_RAW_ROAD_INSET_MM);
    assert(points[1].y==points[2].y);
    assert(points[5].x==points[2].x); /* N6 -> N3 remains a straight approach. */
    assert(points[4].x==points[1].x); /* N2 -> N5 remains a straight center leg. */
    assert(points[4].y-points[1].y==925-NAV_RAW_ROAD_INSET_MM);
    /* The raw-to-rough compensation is applied on the final N5->N8 leg.
     * Negative means extending the move. */
    assert((points[7].y-points[1].y)-NAV_RAW_TO_ROUGH_SHORTEN_MM==1850.0f-NAV_RAW_ROAD_INSET_MM-NAV_ROUGH_ROAD_INSET_MM-NAV_RAW_TO_ROUGH_SHORTEN_MM);
    assert(NAV_FIRST_RAW_LATERAL_EXTRA_MM==0.0f);
    puts("raw road inset: N3 corner and N2 arrival use the configured safety inset");
    return 0;
}
