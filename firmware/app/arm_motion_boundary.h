#ifndef ARM_MOTION_BOUNDARY_H
#define ARM_MOTION_BOUNDARY_H

/* 调用前机械臂已转到目标角，滑台在起始位、升降为0；并行路径始终避开滑台≤20mm且升降≤30mm的区域，路点预留1mm余量。 */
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

/* 升降回到0、滑台回到10mm；并行段在禁止区域外结束，最后一段分别运动。 */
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
        /* 滑台停在让位路点，机械臂旋转与升降最后24mm同时进行，然后再收滑台。 */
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
        /* 短行程也可能靠近夹具，不能在任意滑台位置转臂；先收至10mm。 */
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

/* 下层物块占据进入路径：先在升降最高位伸出，再竖直下降到对应物块上方。 */
static void arm_stack_approach_pose(float push, int lift, float yaw,
                                    uint16_t push_speed, uint16_t lift_speed)
{
    move_all(push,push_speed,200,0,lift_speed,200,yaw,13);
    move_all(push,push_speed,200,lift,lift_speed,200,yaw,13);
}

/* 松爪后先抬到码垛上方，再向内收回。 */
static void arm_stack_retract_pose(float push, float yaw, float next_yaw,
                                   uint16_t push_speed, uint16_t lift_speed)
{
    move_all(push,push_speed,200,0,lift_speed,200,yaw,13);
    arm_retract_pose_to_yaw(push,0,yaw,next_yaw,push_speed,lift_speed);
}

#endif
