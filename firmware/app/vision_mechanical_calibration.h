#ifndef VISION_MECHANICAL_CALIBRATION_H
#define VISION_MECHANICAL_CALIBRATION_H

#ifndef RAW_GRAB_DEBUG_MODE
#define RAW_GRAB_DEBUG_MODE 0
#endif

/* G帧，15字节载荷：两位序号+操作+正负号+三位整数，例如01X+010。
 * 单步平移<=20mm，总偏移每轴<=60mm；R为实际舵机输出角度。
 * 主循环执行动作，UART中断只收包。上电不移动，不自动闭爪。 */
static int calibration_decode(const uint8_t *p, char *op, int *value)
{
    uint8_t i;
    if (p[0]<'0'||p[0]>'9'||p[1]<'0'||p[1]>'9') return 0;
    if (p[3]!='+' && p[3]!='-') return 0;
    for (i=4;i<7;i++) if (p[i]<'0'||p[i]>'9') return 0;
    for (i=7;i<15;i++) if (p[i]!=0) return 0;
    *op=(char)p[2];
    *value=(p[4]-'0')*100+(p[5]-'0')*10+p[6]-'0';
    if (p[3]=='-') *value=-*value;
    return 1;
}

static void calibration_reply(const uint8_t *request, const char *status)
{
    uint8_t i;
    char payload[16];
    snprintf(payload,sizeof(payload),"%c%c%s",request[0],request[1],status);
    for (i=0;i<15;i++) Serial_TxPacket[i]=0;
    for (i=0;i<15 && payload[i];i++) Serial_TxPacket[i]=(uint8_t)payload[i];
    Serial_SetTxType((uint8_t)'G');
    Serial_SendPacket();
}

/* Mechanical-arm rotation is the yuantai servo on TIM2 CCR4.  Read the same
 * PWM compare register that Servo_SetAngle4_yuntai() writes, instead of
 * maintaining a second angle only in the calibration protocol. */
static int calibration_arm_yaw_from_pwm(void)
{
    int compare=(int)TIM2->CCR4;
    int angle=((compare-500)*360+1000)/2000;
    if (angle<0) angle=0;
    if (angle>360) angle=360;
    return angle;
}

static const char *calibration_arm_pose_status(uint8_t prepared, uint8_t push_baseline,
                                               int push_offset_mm, int lift_mm)
{
    static char text[14];
    if (!prepared || !push_baseline) return "NOT READY";
    snprintf(text,sizeof(text),"P%+04dL%03dY%03d",
             RAW_DEBUG_READY_PUSH_MM+push_offset_mm,lift_mm,
             calibration_arm_yaw_from_pwm());
    return text;
}

static const char *calibration_arm_pwm_status(void)
{
    static char text[14];
    snprintf(text,sizeof(text),"W%04uY%03d",(unsigned int)TIM2->CCR4,
             calibration_arm_yaw_from_pwm());
    return text;
}

static void vision_mechanical_calibration_run(void)
{
    uint8_t request[15], last_request[15], i;
    uint8_t have_last=0, prepared=0;
    char op;
    int value, x_mm=0, y_mm=0, push_offset_mm=0;
    int push_limit_mm=25;
    int lift_mm=0;
    uint8_t push_baseline=0;
#if RAW_GRAB_DEBUG_MODE
    uint8_t alignment_failed=0,manual_calibration=1;
#endif
    const char *status;
    car_move(0,0,0);
    hmi_show_vision_state("GEOMETRY CAL");
    /* 保持当前朝向，不在标定入口自动转动车身。 */
#if !RAW_GRAB_DEBUG_MODE
    WHT101_ANGLEZCali();
    delay_ms1(1000);
#endif
#if defined(RAW_GRAB_DEBUG_MODE) && RAW_GRAB_DEBUG_MODE
    /* Jetson标定启动脚本负责停止正式视觉。调试固件上电不移动机构，
     * 直接进入人工标定；只有收到显式P指令后才执行准备位动作。 */
    push_limit_mm=RAW_DEBUG_PUSH_LIMIT_MM;
    hmi_show_vision_state("RAW GRAB MANUAL");
#endif
    Serial_ClearRxPacket();
    while (1)
    {
        if (!Serial_GetRxMessage((uint8_t)'G')) { delay_ms1(10); continue; }
        for (i=0;i<15;i++) request[i]=Serial_RxPacket[i];
        if (!calibration_decode(request,&op,&value))
        { calibration_reply(request,"FORMAT"); continue; }
        /* 相同序号只能重发同一请求，避免超时重试导致重复移动。 */
        if (have_last && request[0]==last_request[0] && request[1]==last_request[1])
        {
            calibration_reply(request,memcmp(request,last_request,15)==0?status:"SEQ ERR");
            continue;
        }
        status="RANGE";
        if (op=='Q' && value==0)
        {
#if defined(RAW_GRAB_DEBUG_MODE) && RAW_GRAB_DEBUG_MODE
            status="RAW GRAB V6";
#else
            status="CAL PUSH V4";
#endif
        }
#if defined(RAW_GRAB_DEBUG_MODE) && RAW_GRAB_DEBUG_MODE
        else if(op=='A'&&value==0)
            status=manual_calibration?"CAL MANUAL":raw_debug_alignment_error;
        else if(op=='H'&&value>=0&&value<=2)
            status=grip_pwm_readback(value);
        else if(op=='V'&&value==0)
            status=calibration_arm_pose_status(prepared,push_baseline,push_offset_mm,lift_mm);
        else if(op=='V'&&value==1)
            status=calibration_arm_pwm_status();
        else if(op=='I'&&value==1&&alignment_failed)
        {
            /* Explicit operator confirmation only; retain push/lift/yaw state.
             * No chassis motion, ready-pose replay, retry or automatic grab. */
            manual_calibration=1;status="DONE";
        }
        else if(alignment_failed&&!manual_calibration&&op!='O'&&op!='S') status="ALIGN LOCK";
        else if (op=='U' && prepared && lift_mm==0 &&
                 value-RAW_DEBUG_READY_PUSH_MM>=-push_limit_mm &&
                 value-RAW_DEBUG_READY_PUSH_MM<=push_limit_mm)
        {
            /* 仅此调试模式采用已知准备位的名义坐标，避开正式65mm上限。 */
            int target=value-RAW_DEBUG_READY_PUSH_MM;
            while (push_offset_mm!=target)
            {
                int step=target-push_offset_mm;
                uint32_t pulses;
                if (step>5) step=5;
                if (step<-5) step=-5;
                pulses=(uint32_t)((step<0?-step:step)*RAW_DEBUG_PUSH_PULSES_PER_MM);
                Emm_V5_Pos_Control(6,step>0?0:1,300,100,pulses,0,0);
                delay_ms1((int)shengjiang_move_delay((float)pulses,100,300));
                delay_ms1(300); push_offset_mm+=step;
            }
            status="DONE";
        }
        else if (op=='T' && value==0 && prepared && lift_mm==0 &&
                 RAW_DEBUG_GRAB_HEIGHT_MM>0 &&
                 RAW_DEBUG_GRAB_HEIGHT_MM<=RAW_DEBUG_LIFT_MAX_MM)
        {
            set_zhuashou_kai();
            while (lift_mm<RAW_DEBUG_GRAB_HEIGHT_MM)
            {
                int target=lift_mm+10;
                if (target>RAW_DEBUG_GRAB_HEIGHT_MM) target=RAW_DEBUG_GRAB_HEIGHT_MM;
                delay_ms1((int)shengjiang_control(target,300,100));
                delay_ms1(300); lift_mm=target;
            }
            grip_close_and_wait(); status="DONE";
        }
#endif
        else if (op=='B' && value==0)
        {
            /* 采用当前真实伸出位置，只设置旋转角，不调用绝对平推。 */
            if (!push_baseline)
            {
                push_baseline=1; push_offset_mm=0;
                set_yuantai_Angle(187.9f,1000);
                delay_ms1(1200);
            }
            status="DONE";
        }
        else if (op=='L' && prepared && push_baseline && value>=25 && value<=80 &&
                 push_offset_mm>=-value && push_offset_mm<=value)
        {
            /* 操作者确认实际剩余行程后设置；不移动，不重置累计偏移。 */
            push_limit_mm=value; status="DONE";
        }
        else if (op=='F' && push_baseline && value>=-5 && value<=5 &&
                 push_offset_mm+value>=-push_limit_mm &&
                 push_offset_mm+value<=push_limit_mm)
        {
            /* 独立相对点动；不能将轮边距离当成pingtui_control绝对行程。 */
            uint32_t pulses=(uint32_t)((value<0?-value:value)*
#if defined(RAW_GRAB_DEBUG_MODE) && RAW_GRAB_DEBUG_MODE
                                     RAW_DEBUG_PUSH_PULSES_PER_MM);
#else
                                     25.465f);
#endif
            if (pulses)
            {
                Emm_V5_Pos_Control(6,value>0?0:1,300,100,pulses,0,0);
                delay_ms1((int)shengjiang_move_delay((float)pulses,100,300));
                delay_ms1(300);
            }
            push_offset_mm+=value; status="DONE";
        }
        else if (op=='D' && push_baseline && value>=0 &&
#if defined(RAW_GRAB_DEBUG_MODE) && RAW_GRAB_DEBUG_MODE
                 value<=RAW_DEBUG_LIFT_MAX_MM &&
#else
                 value<=50 &&
#endif
                 value-lift_mm>=-10 && value-lift_mm<=10)
        {
            /* 仅升降，不调用move_all，保留真实前推位置。基准须在上位0。 */
            delay_ms1((int)shengjiang_control(value,300,100));
            delay_ms1(300); lift_mm=value;
            if (lift_mm>=40) prepared=1;
            status="DONE";
        }
        else if (op=='X' && !RAW_GRAB_DEBUG_MODE && value>=-20 && value<=20 &&
                 x_mm+value>=-60 && x_mm+value<=60)
        {
            PID_car_move_distance((float)value,0,0,25);
            car_move(0,0,0); x_mm+=value; status="DONE";
        }
        else if (op=='Y' && !RAW_GRAB_DEBUG_MODE && value>=-20 && value<=20 &&
                 y_mm+value>=-60 && y_mm+value<=60)
        {
            PID_car_move_distance(0,(float)value,0,25);
            car_move(0,0,0); y_mm+=value; status="DONE";
        }
        else if (op=='P' && value==0 &&
#if defined(RAW_GRAB_DEBUG_MODE) && RAW_GRAB_DEBUG_MODE
                 1)
#else
                 !push_baseline)
#endif
        {
            set_zhuashou_kai();
#if defined(RAW_GRAB_DEBUG_MODE) && RAW_GRAB_DEBUG_MODE
            if (!push_baseline)
            {
                delay_ms1(move_all1((float)RAW_DEBUG_READY_PUSH_MM,1000,100,0,1000,100,
                                   RAW_DEBUG_YAW_COMMAND_DEG,13));
                push_baseline=1;push_offset_mm=0;lift_mm=0;
            }
            else
            {
                while (lift_mm>0)
                {
                    int target=lift_mm-10;
                    if (target<0) target=0;
                    delay_ms1((int)shengjiang_control(target,300,100));
                    delay_ms1(300);lift_mm=target;
                }
                while (push_offset_mm!=0)
                {
                    int step=-push_offset_mm;
                    uint32_t pulses;
                    if (step>5) step=5;
                    if (step<-5) step=-5;
                    pulses=(uint32_t)((step<0?-step:step)*RAW_DEBUG_PUSH_PULSES_PER_MM);
                    Emm_V5_Pos_Control(6,step>0?0:1,300,100,pulses,0,0);
                    delay_ms1((int)shengjiang_move_delay((float)pulses,100,300));
                    delay_ms1(300);push_offset_mm+=step;
                }
                set_yuantai_Angle(RAW_DEBUG_YAW_COMMAND_DEG,1000);
                delay_ms1(1200);
            }
#else
            delay_ms1(move_all1(40.0f,1000,100,0,1000,100,187.9f,13));
#endif
            delay_ms1(500); prepared=1; status="DONE";
        }
        else if (op=='R' && prepared && value>=160 && value<=200 &&
                 value-calibration_arm_yaw_from_pwm()>=-5 &&
                 value-calibration_arm_yaw_from_pwm()<=5)
        {
            set_yuantai_Angle((float)value+7.9f,1000);
            delay_ms1(1200); status="DONE";
        }
        else if (op=='O' && value==0)
        { set_zhuashou_kai(); status="DONE"; }
        else if (op=='C' && prepared && value==0)
        { grip_close_and_wait(); status="DONE"; }
        else if (op=='S' && value==0)
        { car_move(0,0,0); status="DONE"; }
        for (i=0;i<15;i++) last_request[i]=request[i];
        have_last=1;
        calibration_reply(request,status);
        hmi_show_vision_state(status);
    }
}
#endif
