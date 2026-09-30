#ifndef ARM_MOTION_ASYNC_H
#define ARM_MOTION_ASYNC_H
/* Stepper completion here is conservatively timed, not an encoder reading.
 * A new target for an axis waits for its previous target to finish. */
static void arm_retract_begin(float push,int lift,float yaw,float folded_yaw,
                                uint16_t push_speed,uint16_t lift_speed)
{
    if(push>ARM_PARALLEL_PUSH_MIN_MM) {
        int gate=lift>ARM_YAW_START_LIFT_MM ? ARM_YAW_START_LIFT_MM : lift;
        /* Slide never crosses 20 mm, so lift may rise directly to the yaw
         * gate without the former intermediate stop at 31 mm. */
        move_all1(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,gate,
                    lift_speed,200,yaw,13);
        arm_wait_lift();
        /* Start the remaining lift independently while the slide finishes.
         * Yaw still waits for slide clearance; never yaw at full extension. */
        move_all1(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,0,
                    lift_speed,200,yaw,13);
        arm_wait_push();
        move_all1(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,0,
                    lift_speed,200,folded_yaw,13);
        arm_wait_lift();
        /* Lift has stopped at zero. Fold the slide while yaw continues. */
        move_all1(ARM_RETRACT_PUSH_MM,push_speed,200,0,
                    lift_speed,200,folded_yaw,13);
    } else {
        /* In the forbidden corner slide/lift stay sequential. */
        move_all(ARM_RETRACT_PUSH_MM,push_speed,200,lift,
                    lift_speed,200,yaw,13);
        if(lift>ARM_YAW_START_LIFT_MM)
            move_all(ARM_RETRACT_PUSH_MM,push_speed,200,ARM_YAW_START_LIFT_MM,
                        lift_speed,200,yaw,13);
        move_all1(ARM_RETRACT_PUSH_MM,push_speed,200,0,
                    lift_speed,200,folded_yaw,13);
    }
    /* Departure requires completed steppers, but the raised, folded arm
     * can finish yaw while the chassis moves. Never overwrite either axis. */
    arm_wait_push();
    arm_wait_lift();
}
static void arm_retract_overlap(float push,int lift,float yaw,float folded_yaw,
                                uint16_t push_speed,uint16_t lift_speed)
{
    arm_retract_begin(push,lift,yaw,folded_yaw,push_speed,lift_speed);
    move_all(ARM_RETRACT_PUSH_MM,push_speed,200,0,lift_speed,200,folded_yaw,13);
}
#endif
