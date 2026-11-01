#ifndef CAR_XY_SCALE_H
#define CAR_XY_SCALE_H
/* 前后：100mm轮、3200脉冲/转的理论比例，实车1600mm已确认。
 * 横向：1600mm指令实走1450mm，左右一致；直接标定脉冲/mm，不叠加补偿。 */
#define CAR_X_PULSES_PER_MM 11.23963184f
#define CAR_Y_PULSES_PER_MM 10.18591636f
#endif
