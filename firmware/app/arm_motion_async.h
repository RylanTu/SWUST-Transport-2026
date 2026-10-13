#ifndef ARM_MOTION_ASYNC_H
#define ARM_MOTION_ASYNC_H
/* 步进轴是否到位依靠保守时间估算，不是编码器反馈；同一轴上一个动作完成后才能接收新目标。 */
static void arm_retract_begin(float push,int lift,float yaw,float folded_yaw,
                                uint16_t push_speed,uint16_t lift_speed)
{
    if(push>ARM_PARALLEL_PUSH_MIN_MM) {
        int gate=lift>ARM_YAW_START_LIFT_MM ? ARM_YAW_START_LIFT_MM : lift;
        /* 滑台全程不越过20mm边界，升降可直接到旋转允许高度，无需先停在31mm。 */
        move_all1(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,gate,
                    lift_speed,200,yaw,13);
        arm_wait_lift();
        /* 滑台收回时独立执行剩余升降；旋转仍须等待滑台让出空间，禁止在完全伸出时转臂。 */
        move_all1(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,0,
                    lift_speed,200,yaw,13);
        arm_wait_push();
        move_all1(ARM_PARALLEL_PUSH_WAYPOINT_MM,push_speed,200,0,
                    lift_speed,200,folded_yaw,13);
        arm_wait_lift();
        /* 升降已回到软件零位，可在旋转期间继续收滑台。 */
        move_all1(ARM_RETRACT_PUSH_MM,push_speed,200,0,
                    lift_speed,200,folded_yaw,13);
    } else {
        /* 滑台和升降位于禁止并行的角落时，必须依次运动。 */
        move_all(ARM_RETRACT_PUSH_MM,push_speed,200,lift,
                    lift_speed,200,yaw,13);
        if(lift>ARM_YAW_START_LIFT_MM)
            move_all(ARM_RETRACT_PUSH_MM,push_speed,200,ARM_YAW_START_LIFT_MM,
                        lift_speed,200,yaw,13);
        move_all1(ARM_RETRACT_PUSH_MM,push_speed,200,0,
                    lift_speed,200,folded_yaw,13);
    }
    /* 离站前两步进轴应完成动作；机械臂抬起并收回后，可随底盘移动继续旋转，不能覆盖未完成的轴目标。 */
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
