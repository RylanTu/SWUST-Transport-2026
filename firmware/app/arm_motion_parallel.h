#ifndef ARM_MOTION_PARALLEL_H
#define ARM_MOTION_PARALLEL_H

/* Rotate and extend with the claw fully raised. If leaving the short-slide
 * corner, reach 21 mm before allowing any downward lift motion. Keep an
 * unfinished slide target unchanged when lowering after yaw completes. */
static void arm_turn_raised_reach(float start_push,float push,float yaw,
                                 uint16_t push_speed,uint16_t lift_speed)
{
    if(start_push<=ARM_PARALLEL_PUSH_MIN_MM && push>ARM_PARALLEL_PUSH_MIN_MM) {
        move_all1(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,0,
                  lift_speed,200,yaw,13);
        arm_wait_push();
    }
    move_all1(push,push_speed,200,0,lift_speed,200,yaw,13);
    while(!yuantai_motion_done()) delay_ms1(2);
    if(push<=ARM_PARALLEL_PUSH_MIN_MM) arm_wait_push();
}

static void arm_turn_and_approach(float start_push,float push,int lift,float yaw,
                                 uint16_t push_speed,uint16_t lift_speed)
{
    arm_turn_raised_reach(start_push,push,yaw,push_speed,lift_speed);
    arm_approach_pose(push,push,lift,yaw,push_speed,lift_speed);
}

/* Preserve an 8 mm pickup clearance; then raise and retract together.
 * The existing retract helper gates yaw on lift <=24 and slide <=21 mm. */
static void arm_last_pickup_retract(float push,int lift,float yaw,float tray_yaw,
                                    uint16_t push_speed,uint16_t lift_speed)
{
    int clear_lift=lift>ARM_PICKUP_CLEARANCE_MM ? lift-ARM_PICKUP_CLEARANCE_MM:0;
    move_all(push,push_speed,200,clear_lift,lift_speed,200,yaw,13);
    arm_retract_begin(push,clear_lift,yaw,tray_yaw,push_speed,lift_speed);
}
#endif
