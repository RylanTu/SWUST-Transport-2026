#ifndef AXIS_MOTION_TIMING_H
#define AXIS_MOTION_TIMING_H
#include <stdint.h>
#include <math.h>
typedef struct { float target; uint32_t deadline; unsigned valid; } AxisMotionTiming;
static uint32_t axis_motion_remaining(const AxisMotionTiming *axis,uint32_t now)
{
    int32_t remaining=(int32_t)(axis->deadline-now);
    return axis->valid && remaining>0 ? (uint32_t)remaining : 0;
}
static int axis_motion_same(const AxisMotionTiming *axis,float target)
{ return axis->valid && fabsf(target-axis->target)<0.01f; }
static void axis_motion_record(AxisMotionTiming *axis,float target,
                                uint32_t now,float duration)
{
    /* Round up to the 20 ms scheduler tick; never shorten motor timing. */
    uint32_t ticks=(uint32_t)ceilf(duration/20.0f);
    axis->target=target; axis->deadline=now+ticks*20U; axis->valid=1;
}
#endif
