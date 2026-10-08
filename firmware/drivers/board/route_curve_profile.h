#ifndef ROUTE_CURVE_PROFILE_H
#define ROUTE_CURVE_PROFILE_H

#include <math.h>

#define ROUTE_CURVE_HALF_PI 1.57079632679f

/* Distances are physical mm. The two unit vectors are perpendicular road
 * directions. s advances along a tangent-line / quarter-circle / tangent-line
 * route, with no velocity discontinuity at the two joins. */
static float route_curve_length(float first_mm, float second_mm, float radius_mm)
{
    return first_mm + second_mm - 2.0f * radius_mm +
           ROUTE_CURVE_HALF_PI * radius_mm;
}

static void route_curve_tangent(float s, float first_mm, float second_mm,
                                float radius_mm, float first_x, float first_y,
                                float second_x, float second_y,
                                float *out_x, float *out_y)
{
    float line_mm = first_mm - radius_mm;
    float arc_mm = ROUTE_CURVE_HALF_PI * radius_mm;
    (void)second_mm;
    if (s <= line_mm)
    {
        *out_x = first_x; *out_y = first_y;
    }
    else if (s < line_mm + arc_mm)
    {
        float angle = (s - line_mm) / radius_mm;
        *out_x = cosf(angle) * first_x + sinf(angle) * second_x;
        *out_y = cosf(angle) * first_y + sinf(angle) * second_y;
    }
    else
    {
        *out_x = second_x; *out_y = second_y;
    }
}

/* Integral of a symmetric linear speed ramp. The effective moving duration
 * is total_ms-ramp_ms, which preserves the timed-distance calibration. */
static void route_curve_position(float s,float first,float second,float radius,
                                  float ax,float ay,float bx,float by,float *x,float *y)
{
    float line=first-radius, arc=ROUTE_CURVE_HALF_PI*radius;
    float length=route_curve_length(first,second,radius);
    s=fmaxf(0,fminf(s,length));
    if(s<=line) { *x=s*ax; *y=s*ay; }
    else {
        float angle=fminf((s-line)/radius,ROUTE_CURVE_HALF_PI);
        float a=line+radius*sinf(angle);
        float b=radius*(1-cosf(angle))+fmaxf(0,s-line-arc);
        *x=a*ax+b*bx; *y=a*ay+b*by;
    }
}

static float route_curve_progress_ms(float elapsed_ms, float total_ms,
                                      float ramp_ms)
{
    if (elapsed_ms <= 0.0f) return 0.0f;
    if (elapsed_ms >= total_ms) return total_ms - ramp_ms;
    if (ramp_ms <= 0.0f) return elapsed_ms;
    if (elapsed_ms < ramp_ms)
        return elapsed_ms * elapsed_ms / (2.0f * ramp_ms);
    if (elapsed_ms > total_ms - ramp_ms)
    {
        float remaining = total_ms - elapsed_ms;
        return total_ms - ramp_ms - remaining * remaining / (2.0f * ramp_ms);
    }
    return elapsed_ms - ramp_ms / 2.0f;
}

static float route_curve_speed_scale(float elapsed_ms, float total_ms,
                                     float ramp_ms)
{
    float scale = 1.0f;
    if (elapsed_ms >= total_ms) return 0.0f;
    if (ramp_ms > 0.0f)
    {
        if (elapsed_ms < ramp_ms) scale = elapsed_ms / ramp_ms;
        if (total_ms - elapsed_ms < ramp_ms &&
            (total_ms - elapsed_ms) / ramp_ms < scale)
            scale = (total_ms - elapsed_ms) / ramp_ms;
    }
    return scale;
}

/* Integral for separate startup and endpoint braking durations. */
static float route_stop_progress_ms(float elapsed,float total,float up,float down)
{
    float effective=total-(up+down)/2;
    if(elapsed<=0) return 0;
    if(elapsed>=total) return effective;
    if(up>0 && elapsed<up) return elapsed*elapsed/(2*up);
    if(down>0 && elapsed>total-down) {
        float remaining=total-elapsed;
        return effective-remaining*remaining/(2*down);
    }
    return elapsed-up/2;
}

#endif
