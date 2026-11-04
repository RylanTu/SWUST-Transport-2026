#include <assert.h>
#include <stdio.h>
#include "../drivers/board/heading_pd.h"
int main(void) {
 HeadingPD state;float filtered,raw,integral=0;
 heading_pd_reset(&state,5);
 assert(heading_pd_output(&state,5,NAV_HEADING_KP,NAV_HEADING_KD,NAV_HEADING_MAX_OUTPUT)==5*NAV_HEADING_KP); /* First D is zero. */
 heading_pd_reset(&state,0);
 for(unsigned i=0;i<20;i++) {
  float error=i%2 ? -.5f:.5f;
  raw=NAV_HEADING_KP*error+NAV_HEADING_KD*(error-state.previous_error);
  filtered=heading_pd_output(&state,error,NAV_HEADING_KP,NAV_HEADING_KD,NAV_HEADING_MAX_OUTPUT);
  assert(fabsf(filtered)<fabsf(raw)); /* Alternating sensor noise is attenuated. */
 }
 heading_pd_reset(&state,10);
 assert(heading_pd_output(&state,9,NAV_HEADING_KP,NAV_HEADING_KD,NAV_HEADING_MAX_OUTPUT)<9*NAV_HEADING_KP);
 heading_pd_reset(&state,0);
 assert(heading_pd_output(&state,90,NAV_HEADING_KP,NAV_HEADING_KD,NAV_HEADING_MAX_OUTPUT)==NAV_HEADING_MAX_OUTPUT);
 heading_pd_reset(&state,0);
 assert(!state.derivative && state.previous_error==0);
 for(unsigned i=0;i<100;i++)
  integral=heading_integral_step(integral,1,NAV_HEADING_KI,
      NAV_HEADING_I_ACTIVE_DEG,NAV_HEADING_I_MAX_OUTPUT,25);
 /* 当前平移I=0，应一直保持零；积分器本身用显式非零测试增益验证。 */
 assert(NAV_HEADING_KI==0 ? integral==0 : (integral>0 && integral<=NAV_HEADING_I_MAX_OUTPUT));
 for(unsigned i=0;i<100;i++)
  integral=heading_integral_step(integral,1,0.5f,
      NAV_HEADING_I_ACTIVE_DEG,NAV_HEADING_I_MAX_OUTPUT,25);
 assert(integral>0 && integral<=NAV_HEADING_I_MAX_OUTPUT);
 assert(heading_integral_step(integral,4,NAV_HEADING_KI,
      NAV_HEADING_I_ACTIVE_DEG,NAV_HEADING_I_MAX_OUTPUT,25)==0);
 puts("heading filter: fresh reset, noise attenuation, braking sign and output cap passed");
}
