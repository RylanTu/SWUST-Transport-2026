#ifndef ARM_MOTION_BOUNDARY_H
#define ARM_MOTION_BOUNDARY_H

/* The caller has already set arm yaw and is at start_push with lift zero.
 * Every diagonal segment remains outside the slide <=20 / lift <=30 corner,
 * regardless of which stepper arrives first. A 1 mm margin keeps commanded
 * waypoints beyond the boundary despite integer lift coordinates. */
static void arm_approach_pose(float start_push, float push, int lift,
                              float yaw, uint16_t push_speed,
                              uint16_t lift_speed)
{
    if (push > ARM_PARALLEL_PUSH_MIN_MM)
    {
        if (start_push <= ARM_PARALLEL_PUSH_MIN_MM)
            move_all(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,0,
                     lift_speed,200,yaw,13);
        move_all(push,push_speed,200,lift,lift_speed,200,yaw,13);
    }
    else if (lift > ARM_PARALLEL_LIFT_MIN_MM)
    {
        move_all(start_push,push_speed,200,ARM_PARALLEL_LIFT_WAYPOINT_MM,
                 lift_speed,200,yaw,13);
        move_all(push,push_speed,200,lift,lift_speed,200,yaw,13);
    }
    else
    {
        move_all(push,push_speed,200,0,lift_speed,200,yaw,13);
        move_all(push,push_speed,200,lift,lift_speed,200,yaw,13);
    }
}

/* Return to the 10 mm fold position with lift zero. The diagonal portion
 * ends outside the forbidden corner; the remaining axes move separately. */
static void arm_retract_pose_to_yaw(float push, int lift, float yaw,
                                    float folded_yaw, uint16_t push_speed,
                                    uint16_t lift_speed)
{
#ifdef ARM_RETRACT_ASYNC
    arm_retract_overlap(push,lift,yaw,folded_yaw,push_speed,lift_speed);
#else
    if (push > ARM_PARALLEL_PUSH_MIN_MM)
    {
        int waypoint_lift = lift > ARM_PARALLEL_LIFT_MIN_MM ?
                            ARM_PARALLEL_LIFT_WAYPOINT_MM : lift;
        move_all(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,
                 waypoint_lift,lift_speed,200,yaw,13);
        if (waypoint_lift > ARM_YAW_START_LIFT_MM)
            move_all(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,
                     ARM_YAW_START_LIFT_MM,lift_speed,200,yaw,13);
        /* The slide stays at its clearance waypoint while yaw and the last
         * 24 mm of lift travel run together; only then fold the slide. */
        move_all(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,0,
                 lift_speed,200,folded_yaw,13);
        move_all(ARM_RETRACT_PUSH_MM,push_speed,200,0,lift_speed,200,
                 folded_yaw,13);
    }
    else if (lift > ARM_PARALLEL_LIFT_MIN_MM)
    {
        move_all(ARM_RETRACT_PUSH_MM,push_speed,200,
                 ARM_PARALLEL_LIFT_WAYPOINT_MM,lift_speed,200,yaw,13);
        move_all(ARM_RETRACT_PUSH_MM,push_speed,200,
                 ARM_YAW_START_LIFT_MM,lift_speed,200,yaw,13);
        move_all(ARM_RETRACT_PUSH_MM,push_speed,200,0,lift_speed,200,
                 folded_yaw,13);
    }
    else
    {
        /* A short reach is still too close to the fixture to yaw at an
         * arbitrary slide position. Fold to 10 mm first. */
        move_all(ARM_RETRACT_PUSH_MM,push_speed,200,lift,
                 lift_speed,200,yaw,13);
        if (lift > ARM_YAW_START_LIFT_MM)
            move_all(ARM_RETRACT_PUSH_MM,push_speed,200,ARM_YAW_START_LIFT_MM,
                     lift_speed,200,yaw,13);
        move_all(ARM_RETRACT_PUSH_MM,push_speed,200,0,lift_speed,200,
                 folded_yaw,13);
    }
#endif
}

/* First-layer blocks occupy the approach corridor. Extend with the lift
 * fully raised, then lower vertically onto the matching lower block. */
static void arm_stack_approach_pose(float push, int lift, float yaw,
                                    uint16_t push_speed, uint16_t lift_speed)
{
    move_all(push,push_speed,200,0,lift_speed,200,yaw,13);
    move_all(push,push_speed,200,lift,lift_speed,200,yaw,13);
}

/* After release, lift the open claw above the stack before moving inward. */
static void arm_stack_retract_pose(float push, float yaw, float next_yaw,
                                   uint16_t push_speed, uint16_t lift_speed)
{
    move_all(push,push_speed,200,0,lift_speed,200,yaw,13);
    arm_retract_pose_to_yaw(push,0,yaw,next_yaw,push_speed,lift_speed);
}

#endif
