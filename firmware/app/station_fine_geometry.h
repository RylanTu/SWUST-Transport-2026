#ifndef STATION_FINE_GEOMETRY_H
#define STATION_FINE_GEOMETRY_H

/* The fine 1920x1080 image is a crop of the 3264x2464 sensor frame.
 * The coarse 640x480 view uses the same full frame, letterboxed to
 * round(3264 * 480 / 2464) = 636 working pixels across. Convert a fine
 * pixel displacement through that shared view before applying the existing
 * coarse millimetres-per-pixel calibration. The old 0.29239766 factor was
 * for a different image scale and overestimated the current error. */
#define STATION_COARSE_MM_PER_PIXEL 1.1805555f
#define STATION_FINE_X_MM_PER_PIXEL (STATION_COARSE_MM_PER_PIXEL * 636.0f / 3264.0f)
#define STATION_FINE_Y_MM_PER_PIXEL (STATION_COARSE_MM_PER_PIXEL * 480.0f / 2464.0f)

static float station_fine_x_mm(float pixel_error)
{
    return pixel_error * STATION_FINE_X_MM_PER_PIXEL;
}

static float station_fine_y_mm(float pixel_error)
{
    return pixel_error * STATION_FINE_Y_MM_PER_PIXEL;
}

#endif
