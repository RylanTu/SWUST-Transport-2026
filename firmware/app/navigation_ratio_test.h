#ifndef NAVIGATION_RATIO_TEST_H
#define NAVIGATION_RATIO_TEST_H
/* 整路线比例测试：1直接使用两轴脉冲/mm并取消原料区前后补偿；左右、道路、停车和弯道补偿仍有效。 */
#ifndef NAV_RATIO_TEST_MODE
#define NAV_RATIO_TEST_MODE 1
#endif
#if NAV_RATIO_TEST_MODE != 0 && NAV_RATIO_TEST_MODE != 1
#error Invalid NAV_RATIO_TEST_MODE
#endif
/* 两轴距离标定在car_xy_scale.h：X左右、Y前后，比例模式不叠加经验轴倍率。 */
/* 比例测试只移除原料区前后到站补偿。 */
#define NAV_RAW_LONGITUDINAL_COMPENSATION(mm) (NAV_RATIO_TEST_MODE ? 0 : (mm))
#endif
