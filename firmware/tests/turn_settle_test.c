#include <assert.h>
#include <stdio.h>
#include "../drivers/board/turn_settle.h"
int main(void)
{
    TurnSettle state={0};
    assert(!turn_settle_update(&state,1,50,179,1));
    assert(!turn_settle_update(&state,1,100,179,1));
    assert(!turn_settle_update(&state,2,150,-179,-1)); /* Fast wrap crossing. */
    assert(!turn_settle_update(&state,3,200,-179,-1));
    assert(!turn_settle_update(&state,4,250,-179,-1));
    assert(turn_settle_update(&state,5,300,-179,-1));
    assert(!turn_settle_update(&state,6,350,-175,-5));
    assert(!turn_settle_update(&state,7,550,-179,-1)); /* Stale interval. */
    assert(!turn_settle_update(&state,8,600,-179,-1));
    assert(!turn_settle_update(&state,9,650,-179,-1));
    assert(turn_settle_update(&state,10,700,-179,-1));
    state=(TurnSettle){0};
    for(unsigned i=1;i<=5;++i)
        assert(!turn_settle_update_limit(&state,i,i*50,1.5f,1.5f,1.0f));
    assert(!turn_settle_update_limit(&state,6,300,.8f,.8f,1.0f));
    assert(!turn_settle_update_limit(&state,7,350,.8f,.8f,1.0f));
    assert(!turn_settle_update_limit(&state,8,400,.8f,.8f,1.0f));
    assert(turn_settle_update_limit(&state,9,450,.8f,.8f,1.0f));
    puts("turn settle: fresh frames, wrap, angular speed and stable duration");
    return 0;
}
