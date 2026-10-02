#include "robot_internal.h"

void TIM5_IRQHandler(void);

static char tjcstr[100];

void robot_init_2026(void)
{
    delay_init(168);
    board_init();
    LED_Init();
    OLED_Init();
    Timer6_Init();
    PWM_Init();
    uart5_init(9600);
    uart6_init(9600);
    Serial_Init();
    Swith_Init();
    imu_init();
    PIDInit();
    Key_EXTI_Init();
    hmi_set_text("t0", "  ");
    dianji_move_flag = 1;
    TIM_SetCompare1(TIM3, 0);
    HMI_UnlockRouteConfig();
    Serial_ClearRxPacket();
}

void hmi_set_text(const char *component, const char *text)
{
    char command[128];
    /* text may point to tjcstr; keep the output buffer independent. */
    snprintf(command, sizeof(command), "%s.txt=\"%s\"", component, text);
    HMISends(command);
    HMISendb(0xff);
}

void hmi_show_route_config(const RouteConfig *config)
{
    snprintf(tjcstr, sizeof(tjcstr), "S%u B%06X",
        (unsigned int)config->start_zone,
        (unsigned int)config->obstacle_mask);
    hmi_set_text("t3", tjcstr);
}

void hmi_show_task(const TaskPlan *plan)
{
    char group[4];
    uint8_t i;
    hmi_set_text("t0", plan->raw_code);
    hmi_set_text("t35", plan->raw_code);
    for (i = 0; i < 4; ++i)
    {
        /* Four large three-digit groups on the new 4.8-inch task page. */
        memcpy(group, plan->raw_code + i * 4, 3);
        group[3] = '\0';
        snprintf(tjcstr, sizeof(tjcstr), "t%u", (unsigned int)(31 + i));
        hmi_set_text(tjcstr, group);
    }
    hmi_command("click b39,1"); /* Keep all four large code groups on screen during the run. */
}

void hmi_show_stats(const MatchStats *stats, const char *stage)
{
    unsigned int place_total = (unsigned int)stats->rough_place_ok +
        (unsigned int)stats->temp_flat_ok + (unsigned int)stats->stack_ok;
    if (stage != 0) hmi_set_text("t1", stage);
    if (stage != 0) hmi_set_text("t42", stage);
    snprintf(tjcstr, sizeof(tjcstr), "G%u R%u F%u S%u",
        (unsigned int)stats->grasp_ok,
        (unsigned int)stats->rough_place_ok,
        (unsigned int)stats->temp_flat_ok,
        (unsigned int)stats->stack_ok);
    hmi_set_text("t2", tjcstr);
    snprintf(tjcstr, sizeof(tjcstr), "%u", (unsigned int)stats->grasp_ok);
    hmi_set_text("t40", tjcstr);
    snprintf(tjcstr, sizeof(tjcstr), "%u", place_total);
    hmi_set_text("t41", tjcstr);
}

void hmi_show_vision_state(const char *state)
{
    hmi_set_text("t3", state);
}

uint8_t vision_position_valid(void)
{
    uint8_t i;
    for (i = 0; i < 8; i ++)
    {
        if ((Serial_RxPacket[i] < '0') || (Serial_RxPacket[i] > '9')) return 0;
    }
    return 1;
}

void hmi_show_vision_point(const char *tag)
{
    uint16_t x;
    uint16_t y;
    if (!vision_position_valid())
    {
        hmi_show_vision_state("VIS DATA ERR");
        return;
    }
    x = (Serial_RxPacket[0]-'0')*1000U + (Serial_RxPacket[1]-'0')*100U +
        (Serial_RxPacket[2]-'0')*10U + Serial_RxPacket[3]-'0';
    y = (Serial_RxPacket[4]-'0')*1000U + (Serial_RxPacket[5]-'0')*100U +
        (Serial_RxPacket[6]-'0')*10U + Serial_RxPacket[7]-'0';
    snprintf(tjcstr, sizeof(tjcstr), "%s %u,%u", tag, (unsigned)x, (unsigned)y);
    hmi_set_text("t3", tjcstr);
}

uint8_t wait_serial_message(uint8_t command, uint8_t expected_type, uint32_t timeout_ms)
{
    uint32_t waited = 0;
    /* Recognition retries keep waiting, including raw colours j..o while the
     * material rotates into view. Station alignment/health checks stay bounded. */
    uint8_t keep_waiting = (command == '1' || command == 'K' || command == 'B' ||
        command == 'G' || command == 'D' || command == 'T' || command == 'C' || command == 'O' ||
        (command >= 'j' && command <= 'o'));
    if (command == '1' && qr_request_inflight)
        qr_request_inflight = 0; /* Preserve the reply from QR-to-raw travel. */
    else if (command == station_prefetched_command)
        station_prefetched_command = 0;
    else
    {
        Serial_ClearRxPacket();
        Serial_SendByte(command);
    }
    while (keep_waiting || waited < timeout_ms)
    {
        if (Serial_GetRxMessage(expected_type) != 0)
        {
            return 1;
        }
        if ((Serial_RxFlag != 0) && (Serial_RxType == SERIAL_MSG_ERROR))
        {
            Serial_GetRxFlag();
            hmi_show_vision_state("VIS ERROR");
            return 0;
        }
        delay_ms1(10);
        if (!keep_waiting) waited += 10;
    }
    hmi_show_vision_state("VIS TIMEOUT");
    return 0;
}

uint8_t vision_query(uint32_t timeout_ms)
{
    hmi_set_text("t2", "CAM CHECK");
    if (wait_serial_message('h', SERIAL_MSG_STATUS, timeout_ms) &&
        (Serial_RxPacket[0] == 'r') && (Serial_RxPacket[1] == 'e') &&
        (Serial_RxPacket[2] == 'a') && (Serial_RxPacket[3] == 'd') &&
        (Serial_RxPacket[4] == 'y'))
    {
        vision_online = 1;
        hmi_set_text("t2", "CAM READY");
        hmi_show_vision_state("JETSON OK");
        return 1;
    }
    vision_online = 0;
    hmi_set_text("t2", "CAM OFFLINE");
    return 0;
}

uint8_t parse_task_plan(TaskPlan *plan)
{
    uint8_t i;
    uint8_t batch;
    uint8_t color;
    uint8_t slot;
    uint8_t color_seen[7];
    uint8_t slot_seen[4];
    const uint8_t color_index[2][3] = {{0, 1, 2}, {8, 9, 10}};
    const uint8_t slot_index[2][3] = {{4, 5, 6}, {12, 13, 14}};

    if ((Serial_RxPacket[3] != '+') ||
        (Serial_RxPacket[7] != '+') ||
        (Serial_RxPacket[11] != '+'))
    {
        return 0;
    }

    memset(plan, 0, sizeof(*plan));
    for (i = 0; i < 15; i ++)
    {
        plan->raw_code[i] = (char)Serial_RxPacket[i];
    }
    plan->raw_code[15] = '\0';

    for (batch = 0; batch < 2; batch ++)
    {
        memset(color_seen, 0, sizeof(color_seen));
        memset(slot_seen, 0, sizeof(slot_seen));
        for (i = 0; i < 3; i ++)
        {
            color = Serial_RxPacket[color_index[batch][i]] - '0';
            slot = Serial_RxPacket[slot_index[batch][i]] - '0';
            if ((color < 1) || (color > 6) || (slot < 1) || (slot > 3))
            {
                return 0;
            }
            if ((color_seen[color] != 0) || (slot_seen[slot] != 0))
            {
                return 0;
            }
            color_seen[color] = 1;
            slot_seen[slot] = 1;
            plan->color_order[batch][i] = color;
            plan->rough_slot[batch][i] = slot;
            if (batch == 0)
            {
                plan->temp_slot[i] = slot;
                plan->temp_slot_by_color[color] = slot;
            }
        }
    }

    for (i = 0; i < 3; i ++)
    {
        if (plan->temp_slot_by_color[plan->color_order[1][i]] == 0)
        {
            return 0;
        }
    }
    return 1;
}

void TIM5_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM5, TIM_IT_Update) == SET)
    {
        imu_scan(fAcc, fGyro, fAngle);
        TIM_ClearITPendingBit(TIM5, TIM_IT_Update);
        OLED_ShowSignedNum(1,1,fAngle[2],3);
        OLED_ShowChar(1,5,'.');
        OLED_ShowNum(1,6,ABS((fAngle[2]-(int)fAngle[2])*1000),3);
        OLED_ShowSignedNum(2,1,0,3);
        OLED_ShowChar(2,5,'.');
        OLED_ShowNum(2,6,0,3);

    }
}
