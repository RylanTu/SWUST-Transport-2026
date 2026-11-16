#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "../app/robot_config.h"

static float current_push;
static int current_lift;
static float current_yaw;
static unsigned diagonal_count;
static unsigned early_yaw_count;
static unsigned stack_mode;
static uint8_t ground_depart_after_yaw;

static int move_all(float push, uint16_t push_speed, uint8_t push_accel,
                    float lift, uint16_t lift_speed, uint8_t lift_accel,
                    float yaw, float yaw_speed)
{
    (void)push_speed; (void)push_accel; (void)lift_speed;
    (void)lift_accel; (void)yaw_speed;
    if (stack_mode && push != current_push)
        assert(current_lift <= ARM_YAW_START_LIFT_MM && lift <= ARM_YAW_START_LIFT_MM);
    if (yaw != current_yaw && current_yaw != 0.0f)
    {
        if(stack_mode) assert(current_push >= 89.5f+STACK_TRANSFER_CLEARANCE_MM/RH_REACH_PER_PUSH-.001f);
        else assert(current_push <= ARM_PARALLEL_PUSH_WAYPOINT_MM);
        assert(current_lift <= ARM_YAW_START_LIFT_MM);
        assert(lift == 0);
        if (current_push <= ARM_PARALLEL_PUSH_MIN_MM)
            assert(current_push == ARM_RETRACT_PUSH_MM);
        if (current_lift > 0) ++early_yaw_count;
    }
    if (push != current_push && (int)lift != current_lift)
    {
        /* Either axis may finish first. The entire diagonal must lie beyond
         * at least one edge of the forbidden 20 x 30 mm corner. */
        assert((push > 20.0f && current_push > 20.0f) ||
               (lift > 30.0f && current_lift > 30));
        ++diagonal_count;
    }
    current_push = push;
    current_lift = (int)lift;
    current_yaw = yaw;
    return 0;
}
#include "../../tmp/firmware-test-headers/arm_motion_boundary.h"

static void run_pose(float start_push, float push, int lift,
                     unsigned expect_diagonals)
{
    current_push = start_push;
    current_lift = 0;
    current_yaw = 180.0f;
    diagonal_count = 0;
    early_yaw_count = 0;
    arm_approach_pose(start_push,push,lift,180.0f,1120,2200);
    assert(current_push == push && current_lift == lift);
    arm_retract_pose_to_yaw(push,lift,180.0f,90.0f,1120,2200);
    assert(current_push == ARM_RETRACT_PUSH_MM && current_lift == 0);
    assert(current_yaw == 90.0f);
    assert(diagonal_count == expect_diagonals);
    assert(early_yaw_count == 1);
}

int main(void)
{
    unsigned slot;
    run_pose(10.0f,114.0f,127,2);
    run_pose(40.0f,63.0f,45,2);
    run_pose(40.0f,63.0f,15,1);
    run_pose(40.0f,15.0f,45,2);
    run_pose(10.0f,15.0f,15,0);
    run_pose(10.0f,20.0f,30,0);
    run_pose(10.0f,1.0f,32,2);
    stack_mode = 1;
    for (slot = 0; slot < 3; ++slot)
    {
        const PlacementPose *pose = &placement_temp_stack[slot];
        /* 中间槽平放独立实调125mm；码垛保持已标定60mm，不改实际高度。 */
        assert(pose->lift_mm == 60);
        current_push = ARM_RETRACT_PUSH_MM;
        current_lift = 0;
        current_yaw = pose->yaw_command_deg;
        arm_stack_approach_pose(pose->push_mm,pose->lift_mm,current_yaw,1600,3000);
        assert(current_lift == pose->lift_mm && current_push == pose->push_mm);
        arm_stack_retract_pose(pose->push_mm,pose->lift_mm,current_yaw,90.0f,1600,3000);
        assert(current_lift == 0 && current_push == ARM_RETRACT_PUSH_MM);
    }
    puts("arm boundary: yaw begins below 25 mm while lift completes");
    return 0;
}
