#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../app/raw_carry_profile.h"
int main(void)
{
    float starts[]={55,64,125,199.9f};
    unsigned k,i;
    for(k=0;k<4;k++) {
        float p,y,prevp=starts[k],prevy=248.5f;
        for(i=0;i<=10000;i++) {
            raw_carry_sample(i/10000.f,starts[k],248.5f,55,155.2f,223.5f,110,&p,&y);
            assert(isfinite(p)&&isfinite(y));
            assert(p>=54.999f&&p<=200.001f);
            assert(y<=prevy+.0001f);
            assert(fabsf(p-prevp)<.15f&&fabsf(y-prevy)<.03f);
            if(starts[k]>=110) assert(p<=prevp+.0001f);
            /* 未到最后20度不得收进避让半径；第一段从起始值连续过渡。 */
            if(y<223.5f&&y>175.2f) assert(fabsf(p-110)<.001f);
            prevp=p;prevy=y;
        }
        assert(fabsf(p-55)<.001f&&fabsf(y-155.2f)<.001f);
    }
    puts("carry profile: continuous endpoints, monotonic return, outer corridor passed");
    return 0;
}
