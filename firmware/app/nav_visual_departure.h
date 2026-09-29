#ifndef NAV_VISUAL_DEPARTURE_H
#define NAV_VISUAL_DEPARTURE_H

#include <math.h>

typedef struct {
    float x, y;
} NavVisualOffset;

/* At road yaw zero, chassis forward is world -Y and lateral is world +X.
 * Rotate the station's observed chassis displacement into world axes. The
 * next graph leg can start from the visually corrected position directly. */
static NavVisualOffset nav_visual_offset_world(float forward_mm,
                                               float lateral_mm,
                                               float heading_deg)
{
    float angle = heading_deg * 0.01745329252f;
    NavVisualOffset offset;
    offset.x = -sinf(angle) * forward_mm + cosf(angle) * lateral_mm;
    offset.y = -cosf(angle) * forward_mm - sinf(angle) * lateral_mm;
    return offset;
}

#endif
