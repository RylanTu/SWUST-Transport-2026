/* Measured placement poses and physical arm/gripper actions. */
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

void fangzhi(uint8_t task) { place_slot(task,PLACE_STAGE_ROUGH,placement_tray.yaw_command_deg,0); }
void fangzhi_maduo(uint8_t task) { place_slot(task,PLACE_STAGE_TEMP_STACK,placement_tray.yaw_command_deg,0); }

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
        defer_tray_transfer(PENDING_TRAY_ROUGH,pose->push_mm,pose->lift_mm,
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

void na(uint8_t task) { na_impl(task,0,placement_tray.yaw_command_deg); }
static void na_last(uint8_t task) { na_impl(task,1,placement_tray.yaw_command_deg); }

void yuantai_na(uint8_t task)
{
	if(task == 0x01){
		set_zhuashou_kai();
		move_all(ARM_RETRACT_PUSH_MM,1000,220   ,50,2000,220   ,YAW_RAW_CENTER_ANGLE_DEG,13);
		set_zhuashou_he();
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,10,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		set_zhuashou_kai();
	}else if(task == 0x02){
		set_zhuashou_kai();
		move_all(63.0f,1000,200   ,48,2000,220   ,YAW_RAW_POSITION2_ANGLE_DEG,13);
		set_zhuashou_he();
		move_all(20.0f,1000,200   ,25,2000,220   ,YAW_RAW_POSITION2_ANGLE_DEG,13);//**********多一个回收的动作
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,10,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,25,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		set_zhuashou_kai();
	}else if(task == 0x03){
		set_zhuashou_kai();
		move_all(63.0f,1000,200   ,48,2000,220   ,YAW_RAW_POSITION3_ANGLE_DEG,13);
		set_zhuashou_he();
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,10,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		set_zhuashou_kai();
	}
}

void yuantai_na1(uint8_t task)
{
	if(task == 0x01){
		set_zhuashou_kai();
		move_all(40.0f,1000,200   ,0,2000,200   ,YAW_RAW_CENTER_ANGLE_DEG,13);
	}else if(task == 0x02){
		set_zhuashou_kai();
		move_all(63.0f,1000,200   ,18,2000,220   ,YAW_RAW_POSITION2_ANGLE_DEG,13);
	}else if(task == 0x03){
		set_zhuashou_kai();
		move_all(63.0f,1000,200   ,18,2000,220   ,YAW_RAW_POSITION3_ANGLE_DEG,13);
	}
}

void yuantai_na2(uint8_t task)
{
	if(task == 0x01){
		move_all(ARM_RETRACT_PUSH_MM,1000,220   ,50,2000,220   ,YAW_RAW_CENTER_ANGLE_DEG,13);
		set_zhuashou_he();
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,10,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		set_zhuashou_kai();
	}else if(task == 0x02){
		move_all(63.0f,1000,200   ,48,2000,220   ,YAW_RAW_POSITION2_ANGLE_DEG,13);
		set_zhuashou_he();
		move_all(20.0f,1000,200   ,25,2000,220   ,YAW_RAW_POSITION2_ANGLE_DEG,13);//**********多一个回收的动作
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,10,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,25,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		set_zhuashou_kai();
	}else if(task == 0x03){
		move_all(63.0f,1000,200   ,48,2000,220   ,YAW_RAW_POSITION3_ANGLE_DEG,13);
		set_zhuashou_he();
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,10,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		move_all(ARM_RETRACT_PUSH_MM,1000,200   ,33,2000,220   ,YAW_HOME_ANGLE_DEG,13);
		set_zhuashou_kai();
	}
}


//if task_choose = 0x01,则为检测转盘处的物块圆心
//if task_choose = 0x02,则为检测码垛处的物块圆心
//distance 为物块的高度
//color 为选择定标到哪一个物块的位置 为0表示任何位置都可以
void transfer_position_wukuai(uint8_t task_choose,float distance,uint8_t color)
{
	x_origin = (Serial_RxPacket[0]-0x30)*1000+(Serial_RxPacket[1]-0x30)*100+(Serial_RxPacket[2]-0x30)*10+(Serial_RxPacket[3]-0x30);
	y_origin = (Serial_RxPacket[4]-0x30)*1000+(Serial_RxPacket[5]-0x30)*100+(Serial_RxPacket[6]-0x30)*10+(Serial_RxPacket[7]-0x30);
	float bilichi = 0;
	if(task_choose == 0x01){
		bilichi = -0.0035f*(distance+80.0f) + 1.1967f;
		bilichi *= 2464.0f/1080.0f; /* Full-sensor working pixels vs old crop. */
		x_origin = x_origin - RAW_IMAGE_CENTER_U;
		y_origin = y_origin - RAW_IMAGE_CENTER_V;
	}else if(task_choose == 0x02){
		bilichi = -0.0033f*(distance) + 1.1655f;
		x_origin = x_origin - 314;
		y_origin = y_origin - 238;
	}
	direct_x = x_origin * bilichi;
	direct_y = y_origin * bilichi;
	//下面的代码仅仅和颜色有关
	if(color == 2){
		if(Serial_RxPacket[8] == 0x32){
		}else if(Serial_RxPacket[8] == 0x31){
				direct_x = direct_x + distance_wukuai;
		}else if(Serial_RxPacket[8] == 0x33){
				direct_x = direct_x - distance_wukuai;
		}
	}else if(color == 1){
		if(Serial_RxPacket[8] == 0x31){
		}else if(Serial_RxPacket[8] == 0x32){
			direct_x = direct_x - distance_wukuai;
		}else if(Serial_RxPacket[8] == 0x33){
				direct_x = direct_x - 2*distance_wukuai;
		}
	}else if(color == 3){
		if(Serial_RxPacket[8] == 0x33){
		}else if(Serial_RxPacket[8] == 0x32){
			direct_x = direct_x + distance_wukuai;
		}else if(Serial_RxPacket[8] == 0x31){
				direct_x = direct_x + 2*distance_wukuai;
		}
	}
	if(raw_position_failed()){
		direct_y = 5;direct_x = -5;
	}
}


//与任务码相关联，定位色环位置
//fenbian_choose
	//fenbian_choose == 0x01 则为小分辨率
	//fenbian_choose == 0x02 则为大分辨率
//task_num
	//选择移动到对应颜色的位置 为零表示与颜色无关
void transfer_position_sehuan(uint8_t fenbian_choose,uint8_t task_num)
{
	x_origin = (Serial_RxPacket[0]-0x30)*1000+(Serial_RxPacket[1]-0x30)*100+(Serial_RxPacket[2]-0x30)*10+(Serial_RxPacket[3]-0x30);
	y_origin = (Serial_RxPacket[4]-0x30)*1000+(Serial_RxPacket[5]-0x30)*100+(Serial_RxPacket[6]-0x30)*10+(Serial_RxPacket[7]-0x30);
	float x_center,y_center;//x加物块右移//y+物块下移
	if(fenbian_choose == 0x01){
		x_center =316;y_center =238;
		x_origin = x_origin - x_center;
		y_origin = y_origin - y_center;

		direct_x = x_origin * 1.1805555;    //实际尺寸系数
		direct_y = y_origin * 1.1805555;
	}else if(fenbian_choose == 0x02){
		if(Serial_RxPacket[8] == 0x31){
			x_center = x_center_red;y_center = y_center_red;
		}else if(Serial_RxPacket[8] == 0x32){
			x_center = x_center_green;y_center = y_center_green;
		}else if(Serial_RxPacket[8] == 0x33){
			x_center = x_center_blue;y_center = y_center_blue;
		}
		x_origin = x_origin - x_center;
		y_origin = y_origin - y_center;

		direct_x = x_origin * 0.29239766;    //实际尺寸系数
		direct_y = y_origin * 0.29239766;
	}

	if(task_num == 2){
		if(Serial_RxPacket[8] == 0x32){
		}else if(Serial_RxPacket[8] == 0x31){
				direct_x = direct_x + distance_wukuai;
		}else if(Serial_RxPacket[8] == 0x33){
				direct_x = direct_x - distance_wukuai;
		}
	}else if(task_num == 1){
		if(Serial_RxPacket[8] == 0x31){
		}else if(Serial_RxPacket[8] == 0x32){
			direct_x = direct_x - distance_wukuai;
		}else if(Serial_RxPacket[8] == 0x33){
				direct_x = direct_x - 2*distance_wukuai;
		}
	}else if(task_num == 3){
		if(Serial_RxPacket[8] == 0x33){
		}else if(Serial_RxPacket[8] == 0x32){
			direct_x = direct_x + distance_wukuai;
		}else if(Serial_RxPacket[8] == 0x31){
				direct_x = direct_x + 2*distance_wukuai;
		}
	}
	if(Serial_RxPacket[8] == 0x34){
				direct_y = 3;direct_x = -3;
	}
}

void jixie_reset(void)
{
	while(swith_out() == 1){
		LED_Toggle2();
		delay_ms1(50);
	}

	set_zhuashou_kai();
	move_all(0.0f,1000,200   ,0,1000,200   ,68.4,13);
	set_wukuaipingtai_Angle(20.0f,300);
	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
	TIM_Cmd(TIM5, ENABLE);
	while(1){}
}

/*
	先发送命令，等待一段时间如果还没有返回
	则继续发送，直到收到信息，立刻退出
*/
void wait_send_shumeipai(uint8_t message,uint16_t time)
{
	Serial_GetRxFlag();//清空标志位
	Serial_SendByte(message);
	while(1){
		if(Serial_GetRxFlag() == 1){
			break;
		}
	}
}

//定时显示OLED和LCD显示屏
void TIM5_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM5, TIM_IT_Update) == SET)
	{
		imu_scan(fAcc, fGyro, fAngle);
		TIM_ClearITPendingBit(TIM5, TIM_IT_Update);
		OLED_ShowSignedNum(1,1,fAngle[2],3);
		OLED_ShowChar(1,5,'.');
		OLED_ShowNum(1,6,ABS((fAngle[2]-(int)fAngle[2])*1000),3);
		OLED_ShowSignedNum(2,1,angle,3);
		OLED_ShowChar(2,5,'.');
		OLED_ShowNum(2,6,ABS((angle-(int)angle)*1000),3);

	}
}

void clear_ckp(void)
{
	sprintf(tjcstr, "t0.txt=\"  \"");
			HMISends(tjcstr);
	        HMISendb(0xff);//在显示屏上面显示任务
}
