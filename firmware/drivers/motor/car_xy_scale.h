#ifndef CAR_XY_SCALE_H
#define CAR_XY_SCALE_H
/* 前后：2026-11-05指令1600mm，前进/后退均实走1581mm；
 * 原10.18591636乘1600/1581得到10.30832775。
 * 2026-11-06用10.30832775实测前进1610mm，按前进1605mm折算，乘1605/1610。
 * 上一版修正倍率实测后退1595mm，本次小幅回调后预计后退约1600mm。
 * 横向：1600mm指令实走1450mm，左右一致；直接标定脉冲/mm，不叠加补偿。 */
#define CAR_X_PULSES_PER_MM 11.23963184f
#define CAR_Y_PULSES_PER_MM 10.27631431f
/* 2026-11-05独立横移：指令1600mm，左1595mm、右1605mm。
 * 车身右为正、左为负。只修正纯横移定距输入；不外推到尚未重标的圆角。
 * 保留公共脉冲比例，使当前周期与未来预览共用修正后的同一条轨迹。 */
#define CAR_LEFT_DISTANCE_RATIO (1600.0 / 1595.0)
#define CAR_RIGHT_DISTANCE_RATIO (1600.0 / 1605.0)
static inline double car_straight_lateral_distance(double forward_mm,double lateral_mm)
{
    if(forward_mm!=0.0) return lateral_mm;
    return lateral_mm*(lateral_mm<0.0 ? CAR_LEFT_DISTANCE_RATIO:CAR_RIGHT_DISTANCE_RATIO);
}
#endif
