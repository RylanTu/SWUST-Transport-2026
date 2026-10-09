#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../drivers/board/turn_pd.h"
int main(void) {
    TurnPD s; float out;
    /* Error 30 deg, 3 deg movement per 50 ms: old output was just 15. */
    turn_pd_reset(&s,33,0);
    out=turn_pd_output(&s,30,NAV_TURN_KP,NAV_TURN_KD,NAV_TURN_MAX_OUTPUT,50);
    assert(out>30 && out>2*30-15*3);
    assert(out==turn_pd_output(&s,30,NAV_TURN_KP,NAV_TURN_KD,NAV_TURN_MAX_OUTPUT,50));
    for(unsigned half=0;half<2;++half) for(int sign=-1;sign<=1;sign+=2) {
        float kp=half ? NAV_HALF_TURN_KP:NAV_TURN_KP;
        float kd=half ? NAV_HALF_TURN_KD:NAV_TURN_KD;
        float limit=half ? NAV_HALF_TURN_MAX_OUTPUT:NAV_TURN_MAX_OUTPUT;
        turn_pd_reset(&s,sign*140,0);
        for(unsigned k=1;k<=12;++k) {
            float e=sign*(140.0f-10.0f*k);
            out=turn_pd_output(&s,e,kp,kd,limit,50*k);
            assert(sign*out>0 && fabsf(out)<=limit);
            assert(fabsf(out)>=fminf(limit,fabsf(kp*e)*(1-NAV_TURN_D_BRAKE_FRACTION))-0.001f);
        }
        /* Inside the final zone PD can brake through zero. */
        s.derivative=-sign*10; s.previous_error=sign*3; s.stamp=1000;
        assert(sign*turn_pd_output(&s,sign*3,kp,kd,limit,1000)<0);
        assert(turn_pd_output(&s,sign*3,kp,kd,limit,1300)==sign*3*kp);
    }
    /* No creep outside the brake zone; no forced drive inside it. */
    turn_pd_reset(&s,5,0);
    assert(turn_pd_output(&s,5,1,8,170,50)==NAV_TURN_APPROACH_MIN_OUTPUT);
    turn_pd_reset(&s,1,0);
    assert(turn_pd_output(&s,1,4,8,170,50)==4);
    /* Equivalent angular rates under 25/50/100 ms samples converge equally. */
    for(unsigned period=25;period<=100;period*=2) {
        turn_pd_reset(&s,100,0);
        for(unsigned time=period;time<=500;time+=period)
            out=turn_pd_output(&s,100-time*0.1f,2,8,170,time);
        assert(fabsf(out-60)<0.2f);
    }
    puts("Turn PD: reduced braking, both directions/turn profiles, repeated frames, actual sample interval and final braking passed");
}
