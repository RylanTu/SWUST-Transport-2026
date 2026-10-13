#ifndef STATION_ONE_PASS_H
#define STATION_ONE_PASS_H

#include <math.h>

/* The first translation is deliberately conservative. The previous rough
 * run showed about 1.7 mm of observed movement per commanded millimetre.
 * The fine step learns a fresh gain from the coarse before/after images. */
#define STATION_INITIAL_MOTION_GAIN 1.7f

static float station_one_pass_limit(float value, float maximum)
{
    if (value > maximum) return maximum;
    if (value < -maximum) return -maximum;
    return value;
}

static float station_one_pass_command(float error_mm, float gain,
                                      float tolerance_mm, float limit_mm)
{
    if (fabsf(error_mm) <= tolerance_mm) return 0.0f;
    return station_one_pass_limit(error_mm / gain, limit_mm);
}

/* Small probes cannot distinguish motion from cross-view fitting noise.
 * Retain the prior below 10 mm. Larger plausible observations update only
 * halfway toward the measured gain, avoiding a single noisy frame doubling
 * the next command. Implausible larger probes still trigger a full retry. */
static float station_one_pass_gain(float before_mm, float after_mm,
                                   float command_mm)
{
    float gain;
    if (fabsf(command_mm) < 10.0f) return STATION_INITIAL_MOTION_GAIN;
    gain = (before_mm - after_mm) / command_mm;
    if (gain < 0.35f || gain > 3.0f || gain != gain) return 0.0f;
    return 0.5f * STATION_INITIAL_MOTION_GAIN + 0.5f * gain;
}

#endif
