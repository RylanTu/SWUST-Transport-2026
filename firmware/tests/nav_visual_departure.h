#ifndef NAV_VISUAL_DEPARTURE_H
#define NAV_VISUAL_DEPARTURE_H

#include <math.h>

typedef struct {
    float x, y;
} NavVisualOffset;

/* 道路0°时车头沿世界−Y、横向沿世界+X；将工位底盘位移旋转到世界坐标。 */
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
