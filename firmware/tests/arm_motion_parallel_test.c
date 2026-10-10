#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "../app/placement_config.h"
static float actual_push,target_push,actual_yaw,target_yaw;
static int actual_lift,target_lift,yaw_done;
static unsigned parallel_retract,lower_during_push,turn_during_push;
static void arm_wait_push(void) {actual_push=target_push;}
static void arm_wait_lift(void) {actual_lift=target_lift;}
static uint8_t yuantai_motion_done(void) {return yaw_done;}
static void delay_ms1(int ms) {(void)ms;actual_yaw=target_yaw;yaw_done=1;}
static int move_all1(float p,uint16_t ps,uint8_t pa,float l,uint16_t ls,uint8_t la,float y,float ys)
{
    (void)ps;(void)pa;(void)ls;(void)la;(void)ys;
    if(p!=target_push) arm_wait_push();
    if((int)l!=target_lift) arm_wait_lift();
    if(p!=actual_push && (int)l!=actual_lift)
        assert((p>20 && actual_push>20) || (l>30 && actual_lift>30));
    if(l>actual_lift) {
        assert(yaw_done && y==actual_yaw);
        if(actual_push!=p) ++lower_during_push;
    }
    if(y!=target_yaw) {
        assert(actual_lift<=24);
        if(actual_lift!=0) assert(actual_push<=21);
        if(p!=actual_push) ++turn_during_push;
        yaw_done=0;
    }
    if(p<actual_push && l<actual_lift) ++parallel_retract;
    target_push=p;target_lift=(int)l;target_yaw=y;
    return 0;
}
static int move_all(float p,uint16_t ps,uint8_t pa,float l,uint16_t ls,uint8_t la,float y,float ys)
{
    move_all1(p,ps,pa,l,ls,la,y,ys);
    arm_wait_push();arm_wait_lift();
    while(!yuantai_motion_done()) delay_ms1(2);
    return 0;
}
#include "../app/arm_motion_async.h"
#define ARM_RETRACT_ASYNC 1
#include "../app/arm_motion_boundary.h"
#include "../app/arm_motion_parallel.h"
static void reset(float p,int l,float y)
{
    actual_push=target_push=p;actual_lift=target_lift=l;
    actual_yaw=target_yaw=y;yaw_done=1;
    parallel_retract=lower_during_push=turn_during_push=0;
}
int main(void)
{
    reset(80,45,180);
    arm_last_pickup_retract(80,45,180,52.9f,1200,3000);
    assert(parallel_retract && actual_lift==0 && actual_push==10);
    reset(113.5f,125,229);
    arm_last_pickup_retract(113.5f,125,229,52.9f,1200,3000);
    assert(parallel_retract && actual_lift==0 && actual_push==10);
    reset(40,0,180);
    arm_turn_and_approach(40,100,45,160,1600,3000);
    assert(turn_during_push && lower_during_push);
    reset(40,0,180);
    arm_turn_and_approach(40,15,45,160,1600,3000);
    assert(turn_during_push && !lower_during_push);
    assert(actual_push==15 && actual_lift==45);
    /* One tray rise clears both the 8 mm requirement and the yaw gate. */
    {int gate=TRAY_PICKUP_TURN_LIFT_MM<ARM_YAW_START_LIFT_MM ?
              TRAY_PICKUP_TURN_LIFT_MM:ARM_YAW_START_LIFT_MM;
     assert(TRAY_PICKUP_LIFT_MM-gate>=8 && gate<=24);
     reset(1,TRAY_PICKUP_LIFT_MM,52.9f);
     move_all(1,1600,200,gate,3000,200,52.9f,13);
     move_all1(1,1600,200,0,3000,200,182,13);
     assert(!yuantai_motion_done());arm_wait_lift();
     arm_turn_raised_reach(1,47,182,1600,3000);
     arm_approach_pose(47,47,125,182,1600,3000);
     assert(actual_push==47 && actual_lift==125 && lower_during_push);}
    puts("parallel arm: pickup clearance, yaw/slide overlap and descent gates passed");
    return 0;
}
