#include "robot_internal.h"
#include "raw_color_first.h"
#include "rough_pickup_transition.h"
static uint8_t rough_first_pickup_slot, rough_pickup_prepared_slot;
static uint8_t rough_pickup_transition_pending;
static uint8_t tray_platform_for_slot(const uint8_t ground_slots[3], uint8_t slot);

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
    /* 松爪前保持最终目标槽位；颜色优先模式下最后一个物块可能属于任意转盘槽位。 */
    move_all(push,ARM_PUSH_SPEED_RPM,200,lifted,ARM_LIFT_SPEED_RPM,200,yaw,13);
    arm_retract_begin(push,lifted,yaw,
                            placement_tray.yaw_command_deg,ARM_FINAL_RETRACT_SPEED_RPM,ARM_LIFT_SPEED_RPM);
    /* 物块松开放到车上后才允许底盘开始导航。 */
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

/* 物块已在车上，底盘启动后只完成空夹爪收回；抬离前保持当前槽位。 */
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

/* 批次抓取、粗加工及暂存动作链；临时状态由本模块保存。 */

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
	/* 绿色颜色编号也为4；只有零坐标的4号报文表示失败。 */
	if (Serial_RxPacket[8] != '4') return 0;
	for (i = 0; i < 8; i ++)
	{
		if (Serial_RxPacket[i] != '0') return 0;
	}
	return 1;
}

#define RAW_HEIGHT_WAIT_TRAY() wait_tray_index()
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
    /* 转盘插值已完成，不再增加固定等待。 */
}

static void place_from_platform(uint8_t platform, uint8_t slot, uint8_t stage,
                                float next_yaw, uint8_t next_platform)
{
	/* 上一动作必须使机械臂抬起并收回。 */
	/* 上一槽位已抬起并收回后，直接转到车上取料角，跳过中间回原位动作。 */
	set_wukuaipingtai_weizhi(platform);
	move_all(ARM_RETRACT_PUSH_MM, ARM_PUSH_SPEED_RPM, 200, 0, ARM_LIFT_SPEED_RPM, 200,
	         placement_tray.yaw_command_deg, 13);
	wait_tray_index(); /* 转盘未停稳时禁止伸出滑台。 */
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
	/* 正常导航到站时已完成收臂并预转；旧节点标定模式不做机械臂预转。 */
#if NAV_POINT_CALIBRATION_MODE
	move_all(ARM_RETRACT_PUSH_MM, 1000, 200, 0, 1000, 200,
	         YAW_PROCESS_CENTER_ANGLE_DEG, 13);
#endif
	rough_first_pickup_slot=station_slot_order[0];
	rough_pickup_prepared_slot=0;
    rough_pickup_transition_pending=0;
	/* 自动运行前，槽位姿态必须已实测确认。 */
	if (!placement_stage_ready(PLACE_STAGE_ROUGH))
	{ hmi_show_vision_state("ROUGH POSE UNSET"); return 0; }
	for (i = 0; i < 3; i ++)
	{
		uint8_t slot=station_slot_order[i];
		uint8_t platform=tray_platform_for_slot(plan->rough_slot[batch],slot);
		float next_yaw = i == 2 ?
			placement_rough_pickup[rough_first_pickup_slot - 1].yaw_command_deg :
			placement_tray.yaw_command_deg;
        uint8_t next_platform = i == 2 ?
            tray_platform_for_slot(plan->rough_slot[batch],rough_first_pickup_slot) :
            tray_platform_for_slot(plan->rough_slot[batch],station_slot_order[i+1]);
        rough_pickup_transition_pending = i == 2;
		place_from_platform(platform, slot,
		                    PLACE_STAGE_ROUGH, next_yaw, next_platform);
		stats->rough_place_ok ++;
		hmi_show_stats(stats, 0);
	}
	for (i = 0; i < 3; i ++)
	{
        uint8_t slot=station_slot_order[i];
        uint8_t platform=tray_platform_for_slot(plan->rough_slot[batch],slot);
		float next_yaw = i < 2 ?
			placement_rough_pickup[station_slot_order[i + 1] - 1].yaw_command_deg :
			placement_tray.yaw_command_deg;
		retrieve_to_platform(platform, slot, i == 2, next_yaw);
		stats->grasp_ok ++;
		hmi_show_stats(stats, 0);
	}
    /* 三块物料都放到车上后才离站。 */
    nav_depart_after_last_piece();
	return 1;
}

uint8_t place_first_batch(const TaskPlan *plan, MatchStats *stats)
{
	uint8_t i;
	if (!placement_stage_ready(PLACE_STAGE_TEMP_FLAT))
	{ hmi_show_vision_state("TEMP POSE UNSET"); return 0; }
	hmi_show_stats(stats, "TEMP FLAT");
	if (align_station('7', '8') == 0) return 0;
	for (i = 0; i < 3; i ++)
	{
		uint8_t slot=station_slot_order[i];
		uint8_t platform=tray_platform_for_slot(plan->temp_slot,slot);
		uint8_t next_platform=i==2 ? 1 :
			tray_platform_for_slot(plan->temp_slot,station_slot_order[i+1]);
		place_from_platform(platform, slot, PLACE_STAGE_TEMP_FLAT,
		                    i == 2 ? YAW_HOME_ANGLE_DEG : placement_tray.yaw_command_deg,
		                    next_platform);
		stats->temp_flat_ok ++;
		hmi_show_stats(stats, 0);
	}
	/* 最后一次放置已结束于安全收回姿态。 */
	nav_depart_after_last_piece();
	return 1;
}

uint8_t stack_second_batch(const TaskPlan *plan, MatchStats *stats)
{
	uint8_t i;
	uint8_t ground_slots[3];
	if (!placement_stage_ready(PLACE_STAGE_TEMP_STACK))
	{ hmi_show_vision_state("STACK POSE UNSET"); return 0; }
	hmi_show_stats(stats, "TEMP STACK");
	if (align_station('9', '0') == 0) return 0;
	/* 第二批每种颜色堆放在第一批同色物块上。 */
	for(i=0;i<3;++i)
		ground_slots[i]=plan->temp_slot_by_color[plan->color_order[1][i]];
	for (i = 0; i < 3; i ++)
	{
		uint8_t slot=station_slot_order[i];
		uint8_t platform=tray_platform_for_slot(ground_slots,slot);
		uint8_t next_platform=i==2 ? 1 :
			tray_platform_for_slot(ground_slots,station_slot_order[i+1]);
		place_from_platform(platform, slot, PLACE_STAGE_TEMP_STACK,
		                    i == 2 ? YAW_HOME_ANGLE_DEG : placement_tray.yaw_command_deg,
		                    next_platform);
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
	/* 夹爪0°直接对应PWM计数500，不加角度偏置。 */
	set_zhuashou_Angle(GRIP_CLOSE_COMMAND_ANGLE, GRIP_CLOSE_TIME_MS);
}

/* 仅查询寄存器，不修改PWM或GPIO设置。 */
const char *grip_pwm_readback(int selector)
{
	static char result[14];
	uint32_t before;
	uint8_t enabled,mode,af;
	if(selector==1)
		snprintf(result,sizeof(result),"S%04uN%05u",(unsigned int)TIM2->PSC,(unsigned int)TIM2->ARR);
	else if(selector==2)
	{
		before=TIM2->CNT;delay_ms1(2);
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
	       pose->yaw_command_deg >= 0.0f && pose->yaw_command_deg <= 360.0f &&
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
	/* 从车上取料后先上抬8mm再旋转，其余升降可并行；到位依靠时间估算。 */
	move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,TRAY_PICKUP_TURN_LIFT_MM,ARM_LIFT_SPEED_RPM,200,
	         placement_tray.yaw_command_deg,13);
	/* 机械臂向外转到实际120°后，TIM2才启动转盘，避免已抓物块撞上下一物块。 */
	if (next_platform) set_wukuaipingtai_after_arm_yaw(next_platform,
                                      TRAY_INDEX_ARM_CLEAR_YAW_DEG);
    /* 保持车上滑台1mm取料位，不在夹着物块时先到10mm地面收回路点。 */
    if (TRAY_PICKUP_TURN_LIFT_MM > ARM_YAW_START_LIFT_MM)
        move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,ARM_YAW_START_LIFT_MM,
                 ARM_LIFT_SPEED_RPM,200,placement_tray.yaw_command_deg,13);
    move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,
             pose->yaw_command_deg,13);
	if (stage == PLACE_STAGE_TEMP_STACK)
		arm_stack_approach_pose(pose->push_mm,pose->lift_mm,pose->yaw_command_deg,
		                        ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
	else
		arm_approach_pose(placement_tray.push_mm,pose->push_mm,pose->lift_mm,
		                  pose->yaw_command_deg,ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
	set_zhuashou_kai();
	/* 粗加工最后放置直接过渡到第一次地面取回；其他放置和暂存松爪仍正常收臂。 */
    if(stage==PLACE_STAGE_ROUGH && rough_pickup_transition_pending) {
        rough_pickup_transition_pending=0;
        if(rough_first_pickup_slot>=1 && rough_first_pickup_slot<=3 &&
           arm_prepare_rough_pickup(pose,&placement_rough_pickup[rough_first_pickup_slot-1])) {
            rough_pickup_prepared_slot=rough_first_pickup_slot;
            return;
        }
    }
	/* 松爪插值完成后立即收回。 */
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
	/* 最后一次粗加工放置可能已把空爪移到首个取回位上方，直接下降，不重复回最高位。 */
    if(rough_pickup_prepared_slot==task) {
        rough_pickup_prepared_slot=0;
        move_all(pose->push_mm,ARM_PUSH_SPEED_RPM,200,pose->lift_mm,
                 ARM_LIFT_SPEED_RPM,200,pose->yaw_command_deg,13);
    } else {
        rough_pickup_prepared_slot=0;
        move_all(ARM_RETRACT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,pose->yaw_command_deg,13);
        arm_approach_pose(ARM_RETRACT_PUSH_MM,pose->push_mm,pose->lift_mm,
                          pose->yaw_command_deg,ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
    }
	grip_close_and_wait();
	if (task == 2) delay_ms1(ROUGH_CENTER_GRIP_SETTLE_MS);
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
	/* 松爪插值完成后立即收回。 */
	/* 空爪抬离转盘并达到旋转门槛后，转向下一地面取料位；其余升降同时回0。 */
	arm_retract_pose_to_yaw(placement_tray.push_mm,TRAY_DROPOFF_LIFT_MM,
	                        placement_tray.yaw_command_deg,next_yaw,
	                        ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
}

static void na_last(uint8_t task) { na_impl(task,1,placement_tray.yaw_command_deg); }

static uint8_t tray_platform_for_slot(const uint8_t ground_slots[3], uint8_t slot)
{
    uint8_t i;
    for(i=0;i<3;++i) if(ground_slots[i]==slot) return i+1;
    return 0;
}
