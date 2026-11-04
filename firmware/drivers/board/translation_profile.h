#ifndef TRANSLATION_PROFILE_H
#define TRANSLATION_PROFILE_H

#include <math.h>
#include <stdint.h>

typedef struct {
    uint32_t total_ms;
    uint16_t ramp_ms;
    uint16_t brake_ms;
    float speed_scale;
} TranslationProfile;

/* 普通定距平移共用的缓启停规划；nominal_ms 是原定速度下的等效匀速时间。
 * 长段采用梯形速度曲线；短段按相同加减速度降低峰值，采用三角曲线。
 * 两端至少各有4个控制周期，避免小位移在一个周期内完成整次起停。
 * 整数毫秒取整后重新归一化速度，保证速度积分仍等于 nominal_ms。
 * 本函数只改速度时序，不涉及地图、轴向比例或转弯距离补偿。 */
static int translation_profile_build(TranslationProfile *profile,double nominal_ms,
                                     uint32_t ramp_ms,uint32_t brake_ms,
                                     uint32_t tick_ms)
{
    double up,down,factor,total,effective;
    if(!isfinite(nominal_ms) || nominal_ms<=0 || tick_ms==0 || tick_ms>16383U)
        return 0;
    up=fmax((double)ramp_ms,4.0*tick_ms);
    down=fmax((double)brake_ms,4.0*tick_ms);
    factor=fmin(1.0,sqrt(2.0*nominal_ms/(up+down)));
    up=ceil(fmax(up*factor,4.0*tick_ms));
    down=ceil(fmax(down*factor,4.0*tick_ms));
    /* 短段没有匀速区；毫秒取整后也不能让加速区和制动区重叠。 */
    total=ceil(fmax(up+down,nominal_ms+(up+down)/2.0));
    if(up>65535.0 || down>65535.0 || total>4294967295.0)
        return 0;
    effective=total-(up+down)/2.0;
    profile->ramp_ms=(uint16_t)up;
    profile->brake_ms=(uint16_t)down;
    profile->total_ms=(uint32_t)total;
    profile->speed_scale=(float)(nominal_ms/effective);
    return 1;
}

#endif
