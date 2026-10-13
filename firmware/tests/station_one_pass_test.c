#include <assert.h>
#include <math.h>
#include "../../tmp/firmware-test-headers/station_one_pass.h"

int main(void)
{
    /* The logged small correction must not estimate gain from fitting noise. */
    assert(station_one_pass_gain(13,12.6f,7.6f)==STATION_INITIAL_MOTION_GAIN);
    assert(station_one_pass_gain(-13,-12.6f,-7.6f)==STATION_INITIAL_MOTION_GAIN);
    assert(station_one_pass_gain(0,0,0)==STATION_INITIAL_MOTION_GAIN);
    assert(fabsf(station_one_pass_gain(40,10,20)-1.6f)<0.001f);
    assert(station_one_pass_gain(40,42,20)==0);
    assert(station_one_pass_gain(40,-100,20)==0);
    assert(station_one_pass_gain(NAN,10,20)==0);
    assert(station_one_pass_command(4,1.7f,5,60)==0);
    assert(station_one_pass_command(200,1.7f,5,60)==60);
    assert(station_one_pass_command(-200,1.7f,5,60)==-60);
    return 0;
}
