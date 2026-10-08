#include "robot_internal.h"

static void complete_last_tray_transfer(float push,int lift,float yaw);
static uint8_t raw_complete_last_tray(uint8_t batch,uint8_t slot,MatchStats *stats,
                                   float push,float lift,float yaw);
static void wait_tray_index(void);
static void place_from_platform(uint8_t platform, uint8_t slot, uint8_t stage,
                                float next_yaw, uint8_t next_platform);
static void retrieve_to_platform(uint8_t platform, uint8_t slot, uint8_t last,
                                 float next_yaw);
static const PlacementPose *placement_slots(uint8_t stage);
static uint8_t placement_pose_ready(const PlacementPose *pose);
static uint8_t placement_stage_ready(uint8_t stage);
static void place_slot(uint8_t slot, uint8_t stage, float next_yaw,
                       uint8_t next_platform);
static void na_impl(uint8_t task,uint8_t last,float next_yaw);
static void na_last(uint8_t task);

#include "arm_motion_async.h"
#define ARM_RETRACT_ASYNC 1
#include "arm_motion_boundary.h"
static void complete_last_tray_transfer(float push,int lift,float yaw)
{
    uint16_t waited = 0;
    int lifted = lift > ARM_YAW_START_LIFT_MM ? ARM_YAW_START_LIFT_MM : lift;
    /* Keep the final destination (tray slot 3) selected until release.
     * Indexing slot 1 here would put the final block on the first block. */
    move_all(push,ARM_PUSH_SPEED_RPM,200,lifted,ARM_LIFT_SPEED_RPM,200,yaw,13);
    arm_retract_begin(push,lifted,yaw,
                            placement_tray.yaw_command_deg,ARM_FINAL_RETRACT_SPEED_RPM,ARM_LIFT_SPEED_RPM);
    /* Release onto the vehicle before any navigation can start. */
    while (!yuantai_motion_done() && waited < 1500)
    { delay_ms1(20); waited += 20; }
    if (!yuantai_motion_done()) safe_stop(&match_stats, "ARM YAW TIMEOUT");
    wait_tray_index();
    move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,
             placement_tray.yaw_command_deg,13);
    move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,TRAY_DROPOFF_LIFT_MM,ARM_LIFT_SPEED_RPM,200,
             placement_tray.yaw_command_deg,13);
    set_zhuashou_kai();
    tray_clearance_pending = 1;
}

/* The block is already on the tray. Finish only empty-gripper motions
 * after the chassis motor timer starts, keeping slot 3 until lifted clear. */
void finish_empty_tray_clearance(void)
{
    if (!tray_clearance_pending) return;
    move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,
             placement_tray.yaw_command_deg,13);
    move_all(ARM_RETRACT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,
             placement_tray.yaw_command_deg,13);
    set_wukuaipingtai_weizhi(1);
    set_yuantai_Angle(YAW_HOME_ANGLE_DEG,900.0f);
    tray_clearance_pending = 0;
}

/* Batch collection and processing/storage action chains.
 * Planner scratch is private to this module. */

static uint8_t raw_complete_last_tray(uint8_t batch,uint8_t slot,MatchStats *stats,
                                   float push,float lift,float yaw)
{
    (void)batch;
    if (slot != 2) return 0;
    complete_last_tray_transfer(push,(int)lift,yaw);
    stats->grasp_ok++;
    hmi_show_stats(stats,0);
    return 1;
}
#define RAW_HEIGHT_LAST_GRASP_COMPLETE(batch,slot,stats,push,lift,yaw) \
    raw_complete_last_tray(batch,slot,stats,push,lift,yaw)
#define RAW_HEIGHT_FIRST_POSITION_READY(batch) raw_take_prefetched_first(batch)
static uint8_t raw_position_failed(void)
{
    uint8_t i;
    if(Serial_RxPacket[8]!='4') return 0;
    for(i=0;i<8;i++) if(Serial_RxPacket[i]!='0') return 0;
    return 1;
}

#include "raw_height_grasp.h"
uint8_t collect_batch(uint8_t batch, const TaskPlan *plan, MatchStats *stats)
{
    return raw_height_collect(batch,plan,stats);

}

static void wait_tray_index(void)
{
    uint16_t waited = 0;
    while (!wukuaipingtai_motion_done() && waited < 650)
    {
        delay_ms1(10);
        waited += 10;
    }
    if (!wukuaipingtai_motion_done()) safe_stop(&match_stats, "TRAY INDEX TIMEOUT");
    /* Tray interpolation has completed; no extra fixed dwell. */
}

static void place_from_platform(uint8_t platform, uint8_t slot, uint8_t stage,
                                float next_yaw, uint8_t next_platform)
{
    /* The preceding operation must leave the arm raised and retracted. */
    /* After the previous slot was raised and retracted, turn straight to the
     * tray pickup angle instead of visiting home yaw in between. */
    set_wukuaipingtai_weizhi(platform);
    move_all(ARM_RETRACT_PUSH_MM, ARM_PUSH_SPEED_RPM, 200, 0, ARM_LIFT_SPEED_RPM, 200,
             placement_tray.yaw_command_deg, 13);
    wait_tray_index(); /* No slide extension until the tray has stopped. */
    move_all(placement_tray.push_mm, ARM_PUSH_SPEED_RPM, 200, 0, ARM_LIFT_SPEED_RPM, 200,
             placement_tray.yaw_command_deg, 13);
    move_all(placement_tray.push_mm, ARM_PUSH_SPEED_RPM, 200, TRAY_PICKUP_LIFT_MM, ARM_LIFT_SPEED_RPM, 200,
             placement_tray.yaw_command_deg, 13);
    grip_close_and_wait();
    place_slot(slot, stage, next_yaw, next_platform);
}

static void retrieve_to_platform(uint8_t platform, uint8_t slot, uint8_t last,
                                 float next_yaw)
{
    set_wukuaipingtai_weizhi(platform);
    if (last) na_last(slot);
    else na_impl(slot,0,next_yaw);
}

uint8_t process_rough(uint8_t batch, const TaskPlan *plan, MatchStats *stats)
{
    uint8_t i;
    hmi_show_stats(stats, (batch == 0) ? "ROUGH B1" : "ROUGH B2");
    if (align_station('7', '8') == 0) return 0;
    /* Normal navigation already completed the folded-arm turn while docking.
     * In node calibration mode navigation does not pre-turn the arm. */
    /* Slot poses still require physical confirmation before automatic use. */
    if (!placement_stage_ready(PLACE_STAGE_ROUGH))
    { hmi_show_vision_state("ROUGH POSE UNSET");
    return 0; }
    for (i = 0; i < 3; i ++)
    {
        float next_yaw = i == 2 ?
            placement_rough_pickup[plan->rough_slot[batch][0] - 1].yaw_command_deg :
            placement_tray.yaw_command_deg;
        place_from_platform(i + 1, plan->rough_slot[batch][i],
                            PLACE_STAGE_ROUGH, next_yaw, i == 2 ? 1 : i + 2);
        stats->rough_place_ok ++;
        hmi_show_stats(stats, 0);
    }
    for (i = 0; i < 3; i ++)
    {
        float next_yaw = i < 2 ?
            placement_rough_pickup[plan->rough_slot[batch][i + 1] - 1].yaw_command_deg :
            placement_tray.yaw_command_deg;
        retrieve_to_platform(i + 1, plan->rough_slot[batch][i], i == 2, next_yaw);
        stats->grasp_ok ++;
        hmi_show_stats(stats, 0);
    }
    /* All blocks are on the vehicle; only the empty gripper remains to clear. */
    if (!tray_clearance_pending) nav_depart_after_last_piece();
    return 1;
}

uint8_t place_first_batch(const TaskPlan *plan, MatchStats *stats)
{
    uint8_t i;
    if (!placement_stage_ready(PLACE_STAGE_TEMP_FLAT))
    { hmi_show_vision_state("TEMP POSE UNSET");
    return 0; }
    hmi_show_stats(stats, "TEMP FLAT");
    if (align_station('7', '8') == 0) return 0;
    for (i = 0; i < 3; i ++)
    {
        place_from_platform(i + 1, plan->temp_slot[i], PLACE_STAGE_TEMP_FLAT,
                            i == 2 ? YAW_HOME_ANGLE_DEG : placement_tray.yaw_command_deg,
                            i == 2 ? 1 : i + 2);
        stats->temp_flat_ok ++;
        hmi_show_stats(stats, 0);
    }
    /* The last placement ended at the safe retracted pose. */
    nav_depart_after_last_piece();
    return 1;
}

uint8_t stack_second_batch(const TaskPlan *plan, MatchStats *stats)
{
    uint8_t i;
    if (!placement_stage_ready(PLACE_STAGE_TEMP_STACK))
    { hmi_show_vision_state("STACK POSE UNSET");
    return 0; }
    hmi_show_stats(stats, "TEMP STACK");
    if (align_station('9', '0') == 0) return 0;
    for (i = 0; i < 3; i ++)
    {
        uint8_t color = plan->color_order[1][i];
        uint8_t slot = plan->temp_slot_by_color[color];
        place_from_platform(i + 1, slot, PLACE_STAGE_TEMP_STACK,
                            i == 2 ? YAW_HOME_ANGLE_DEG : placement_tray.yaw_command_deg,
                            i == 2 ? 1 : i + 2);
        stats->stack_ok ++;
        hmi_show_stats(stats, 0);
    }
    nav_depart_after_last_piece();
    return 1;
}

void safe_stop(const MatchStats *stats, const char *reason)
{
    char diagnostic[32];
    car_move(0, 0, 0);
    TIM_SetCompare1(TIM3, 0);
    PID_motion_diagnostics();
    hmi_show_stats(stats, reason);
    snprintf(diagnostic,sizeof(diagnostic),"~FAULT:%.20s\n",reason);
    Serial_SendString(diagnostic);
    while (1)
    {
        LED_Toggle2();
        delay_ms1(500);
    }
}

void grip_close_and_wait(void)
{
    /* set_zhuashou_Angle内部减1°：传入1°得到原始0°，即PWM=500。 */
    set_zhuashou_Angle(GRIP_CLOSE_COMMAND_ANGLE, 300);
}

/* Register diagnostics only: never change the PWM or GPIO configuration. */
const char *grip_pwm_readback(int selector)
{
    static char result[14];
    uint32_t before;
    uint8_t enabled,mode,af;
    if(selector==1)
        snprintf(result,sizeof(result),"S%04uN%05u",(unsigned int)TIM2->PSC,(unsigned int)TIM2->ARR);
    else if(selector==2)
    {
        before=TIM2->CNT;
        delay_ms1(2);
        snprintf(result,sizeof(result),"TICK%u",(unsigned int)(before!=TIM2->CNT));
    }
    else
    {
        enabled=(RCC->APB1ENR&RCC_APB1ENR_TIM2EN)&&
                (TIM2->CR1&TIM_CR1_CEN)&&(TIM2->CCER&TIM_CCER_CC2E);
        mode=(uint8_t)((GPIOA->MODER>>2)&3);
        af=(uint8_t)((GPIOA->AFR[0]>>4)&15);
        snprintf(result,sizeof(result),"P%04uE%uM%uA%u",(unsigned int)TIM2->CCR2,
                 (unsigned int)enabled,(unsigned int)mode,(unsigned int)af);
    }
    return result;
}

static const PlacementPose *placement_slots(uint8_t stage)
{
    if (stage == PLACE_STAGE_ROUGH) return placement_rough_flat;
    if (stage == PLACE_STAGE_TEMP_FLAT) return placement_temp_flat;
    if (stage == PLACE_STAGE_TEMP_STACK) return placement_temp_stack;
    return 0;
}

static uint8_t placement_pose_ready(const PlacementPose *pose)
{
    return pose && pose->confirmed == 1 &&
           pose->push_mm >= 1.0f && pose->push_mm <= 190.0f &&
           pose->lift_mm >= 0 && pose->lift_mm <= 135 &&
           pose->yaw_command_deg >= 7.9f && pose->yaw_command_deg <= 367.9f &&
           pose->push_mm == pose->push_mm &&
           pose->yaw_command_deg == pose->yaw_command_deg;
}

static uint8_t placement_stage_ready(uint8_t stage)
{
    const PlacementPose *poses = placement_slots(stage);
    uint8_t slot;
    if (!placement_pose_ready(&placement_tray) || !poses ||
        TRAY_DROPOFF_LIFT_MM < 0 || TRAY_DROPOFF_LIFT_MM > 135) return 0;
    for (slot = 0; slot < 3; ++slot)
    {
        if (!placement_pose_ready(&poses[slot])) return 0;
        if (stage == PLACE_STAGE_ROUGH &&
            !placement_pose_ready(&placement_rough_pickup[slot])) return 0;
    }
    return 1;
}

static void place_slot(uint8_t slot, uint8_t stage, float next_yaw,
                       uint8_t next_platform)
{
    const PlacementPose *poses = placement_slots(stage);
    const PlacementPose *pose;
    if (!poses || slot < 1 || slot > 3 || !placement_stage_ready(stage))
        safe_stop(&match_stats, "PLACE POSE UNSET");
    pose = &poses[slot - 1];
    /* Lift just clear of the tray before indexing it. The remaining lift
     * overlaps yaw instead of completing all 32 mm before the arm can turn. */
    move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,ARM_YAW_START_LIFT_MM,ARM_LIFT_SPEED_RPM,200,
             placement_tray.yaw_command_deg,13);
    /* The lifted block still overlaps the next tray block until the arm has
     * swung outward. TIM2 starts indexing only at physical yaw >=120 deg. */
    if (next_platform) set_wukuaipingtai_after_arm_yaw(next_platform,
                                      TRAY_INDEX_ARM_CLEAR_YAW_DEG);
    arm_retract_pose_to_yaw(placement_tray.push_mm,ARM_YAW_START_LIFT_MM,
                            placement_tray.yaw_command_deg,pose->yaw_command_deg,
                            ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
    if (stage == PLACE_STAGE_TEMP_STACK)
        arm_stack_approach_pose(pose->push_mm,pose->lift_mm,pose->yaw_command_deg,
                                ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
    else
        arm_approach_pose(ARM_RETRACT_PUSH_MM,pose->push_mm,pose->lift_mm,
                          pose->yaw_command_deg,ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
    set_zhuashou_kai();
    /* Release interpolation is complete; retract immediately. */
    if (stage == PLACE_STAGE_TEMP_STACK)
        arm_stack_retract_pose(pose->push_mm,pose->yaw_command_deg,next_yaw,
                               ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
    else
        arm_retract_pose_to_yaw(pose->push_mm,pose->lift_mm,
                                pose->yaw_command_deg,next_yaw,
                                ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
}

static void na_impl(uint8_t task,uint8_t last,float next_yaw)
{
    const PlacementPose *pose;
    if (task < 1 || task > 3 || !placement_stage_ready(PLACE_STAGE_ROUGH))
        safe_stop(&match_stats, "PICK POSE UNSET");
    pose = &placement_rough_pickup[task - 1];
    /* Rough-zone retrieval uses the same slot yaw as placement. */
    move_all(ARM_RETRACT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,pose->yaw_command_deg,13);
    arm_approach_pose(ARM_RETRACT_PUSH_MM,pose->push_mm,pose->lift_mm,
                      pose->yaw_command_deg,ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
    grip_close_and_wait();
    if (last)
    {
        complete_last_tray_transfer(pose->push_mm,pose->lift_mm,
                            pose->yaw_command_deg);
        return;
    }
    arm_retract_pose_to_yaw(pose->push_mm,pose->lift_mm,
                            pose->yaw_command_deg,placement_tray.yaw_command_deg,
                            ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
    wait_tray_index();
    move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,
             placement_tray.yaw_command_deg,13);
    move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,TRAY_DROPOFF_LIFT_MM,ARM_LIFT_SPEED_RPM,200,
             placement_tray.yaw_command_deg,13);
    set_zhuashou_kai();
    /* Release interpolation is complete; retract immediately. */
    /* Empty gripper: clear the tray to the yaw gate, then turn to the next
     * ground pickup while the remaining lift returns to zero. */
    arm_retract_pose_to_yaw(placement_tray.push_mm,TRAY_DROPOFF_LIFT_MM,
                            placement_tray.yaw_command_deg,next_yaw,
                            ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
}

static void na_last(uint8_t task) { na_impl(task,1,placement_tray.yaw_command_deg); }
