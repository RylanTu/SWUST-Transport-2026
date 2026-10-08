#include <assert.h>
#include <stdio.h>
#include "../drivers/board/heading_pd.h"
int main(void) {
 HeadingPD state;float filtered,raw;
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
 /* Same angular drift at 25/50/100 ms must give the same steady D. */
 for(unsigned dt=25;dt<=100;dt*=2) {
  heading_pd_reset(&state,0);state.derivative=1;
  float out=heading_pd_output_timed(&state,dt/50.0f,0,7.5f,100,dt);
  assert(fabsf(out-7.5f)<0.0001f);
 }
 heading_pd_reset(&state,0);
 assert(fabsf(heading_pd_output_timed(&state,1,0,4,100,50)-1)<0.0001f);
 assert(fabsf(heading_pd_output_timed(&state,2,0,4,100,0)-1)<0.0001f);
 assert(state.previous_error==1); /* Duplicate timestamp cannot consume delta. */
 assert(heading_pd_output_timed(&state,10,0,4,100,300)==0);
 assert(state.previous_error==10 && state.derivative==0);
 heading_pd_reset(&state,179);
 assert(fabsf(heading_pd_output_timed(&state,-179,0,4,100,50)-2)<0.0001f);
 puts("heading filter: fresh reset, noise attenuation, braking sign and output cap passed");
}
