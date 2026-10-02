/* Batch collection and processing/storage action chains.
 * Included once by main.c; shared state stays in that translation unit. */
static uint8_t raw_position_failed(void)
{
	uint8_t i;
	/* Green also uses code 4; only the zero-coordinate packet means failure. */
	if (Serial_RxPacket[8] != '4') return 0;
	for (i = 0; i < 8; i ++)
	{
		if (Serial_RxPacket[i] != '0') return 0;
	}
	return 1;
}

static uint8_t raw_defer_last_tray(uint8_t batch,uint8_t slot,MatchStats *stats,
                                   float push,float lift,float yaw)
{
    (void)batch;
    if (slot != 2) return 0;
    defer_tray_transfer(PENDING_TRAY_RAW,push,(int)lift,yaw);
    stats->grasp_ok++;
    hmi_show_stats(stats,0);
    return 1;
}
#define RAW_HEIGHT_LAST_GRASP_DEFER(batch,slot,stats,push,lift,yaw) \
    raw_defer_last_tray(batch,slot,stats,push,lift,yaw)
#define RAW_HEIGHT_FIRST_POSITION_READY(batch) raw_take_prefetched_first(batch)
#include "raw_height_grasp.h"
static uint8_t collect_batch(uint8_t batch, const TaskPlan *plan, MatchStats *stats)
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

static uint8_t process_rough(uint8_t batch, const TaskPlan *plan, MatchStats *stats)
{
	uint8_t i;
	hmi_show_stats(stats, (batch == 0) ? "ROUGH B1" : "ROUGH B2");
	if (align_station('7', '8') == 0) return 0;
	/* Normal navigation already completed the folded-arm turn while docking.
	 * In node calibration mode navigation does not pre-turn the arm. */
	/* Slot poses still require physical confirmation before automatic use. */
	if (!placement_stage_ready(PLACE_STAGE_ROUGH))
	{ hmi_show_vision_state("ROUGH POSE UNSET"); return 0; }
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
    /* The final pickup is held securely. Its remaining return and tray
     * release overlap the next route leg. */
    if (!pending_tray_load) nav_depart_after_last_piece();
	return 1;
}

static uint8_t place_first_batch(const TaskPlan *plan, MatchStats *stats)
{
	uint8_t i;
	if (!placement_stage_ready(PLACE_STAGE_TEMP_FLAT))
	{ hmi_show_vision_state("TEMP POSE UNSET"); return 0; }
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

static uint8_t stack_second_batch(const TaskPlan *plan, MatchStats *stats)
{
	uint8_t i;
	if (!placement_stage_ready(PLACE_STAGE_TEMP_STACK))
	{ hmi_show_vision_state("STACK POSE UNSET"); return 0; }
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

static void safe_stop(const MatchStats *stats, const char *reason)
{
	car_move(0, 0, 0);
	TIM_SetCompare1(TIM3, 0);
	hmi_show_stats(stats, reason);
	while (1)
	{
		LED_Toggle2();
		delay_ms1(500);
	}
}

static void grip_close_and_wait(void)
{
	/* set_zhuashou_Angle内部减1°：传入1°得到原始0°，即PWM=500。 */
	set_zhuashou_Angle(GRIP_CLOSE_COMMAND_ANGLE, 300);
}

/* Register diagnostics only: never change the PWM or GPIO configuration. */
static const char *grip_pwm_readback(int selector)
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
