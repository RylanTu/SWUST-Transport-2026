#ifndef STATION_FINE_GEOMETRY_H
#define STATION_FINE_GEOMETRY_H

/* 精定位1920×1080是原始3264×2464裁剪图；通过共用的640×480全幅视图换算像素位移，再使用粗定位毫米比例。 */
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
