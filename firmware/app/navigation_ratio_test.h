#ifndef NAVIGATION_RATIO_TEST_H
#define NAVIGATION_RATIO_TEST_H
/* Full competition-route ratio test: 0 keeps the saved configuration;
 * 1 disables raw longitudinal offsets and uses CAR_X/Y_PULSES_PER_MM directly.
 * Lateral, road, parking and corner offsets remain active in both modes.
 * This is not the standalone forward/back/left/right distance test. */
#ifndef NAV_RATIO_TEST_MODE
#define NAV_RATIO_TEST_MODE 1
#endif
#if NAV_RATIO_TEST_MODE != 0 && NAV_RATIO_TEST_MODE != 1
#error Invalid NAV_RATIO_TEST_MODE
#endif
/* Test distances are calibrated only in drivers/motor/car_xy_scale.h:
 * X = left/right pulses per mm; Y = forward/backward pulses per mm.
 * No extra empirical axis coefficient is applied in this mode. */
/* Only raw-zone forward/backward arrival offsets are removed for the test. */
#define NAV_RAW_LONGITUDINAL_COMPENSATION(mm) (NAV_RATIO_TEST_MODE ? 0 : (mm))
#endif
