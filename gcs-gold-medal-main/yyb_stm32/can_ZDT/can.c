#include "can.h"

/**********************************************************
***	ZDT_X57步进闭环控制例程
***	编写作者：ZHANGDATOU
***	技术支持：张大头闭环伺服
***	淘宝店铺：https://zhangdatou.taobao.com
***	CSDN博客：http s://blog.csdn.net/zhangdatou666
***	qq交流群：262438510
**********************************************************/

uint8_t can_RxFlag = 0;
uint8_t test4 = 0;

__IO CAN_t can = {0};

static volatile uint32_t chassis_ms = 0;
static volatile ChassisFeedback chassis_feedback[4];

uint32_t ChassisMillis(void) { return chassis_ms; }

void ChassisFeedback_Init(void)
{
    TIM_TimeBaseInitTypeDef timer;
    NVIC_InitTypeDef irq;
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);
    TIM_TimeBaseStructInit(&timer);
    timer.TIM_Prescaler = 84 - 1;
    timer.TIM_Period = 1000 - 1;
    TIM_TimeBaseInit(TIM7, &timer);
    TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
    TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE);
    irq.NVIC_IRQChannel = TIM7_IRQn;
    irq.NVIC_IRQChannelPreemptionPriority = 0;
    irq.NVIC_IRQChannelSubPriority = 1;
    irq.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&irq);
    TIM_Cmd(TIM7, ENABLE);
}

void TIM7_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM7, TIM_IT_Update) != RESET)
    {
        ++chassis_ms;
        TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
    }
}

void ChassisFeedback_Read(ChassisFeedback out[4])
{
    uint32_t primask = __get_PRIMASK();
    uint8_t i;
    __disable_irq();
    for (i = 0; i < 4; ++i) out[i] = chassis_feedback[i];
    __set_PRIMASK(primask);
}

/* CHASSIS_RX_TEST_BEGIN: Emm V5 CAN1_MAP, address in extended ID high byte.
 * 36 sign magnitudeBE32 6B; 3A flags 6B. Position: 65536 units/rev.
 * Reject other motor IDs, fragments, malformed signs and response types. */
static void chassis_receive(const CanRxMsg *frame)
{
    uint32_t address = frame->ExtId >> 8;
    uint32_t magnitude;
    volatile ChassisFeedback *f;
    if (frame->IDE != CAN_Id_Extended || frame->RTR != CAN_RTR_Data ||
        (frame->ExtId & 255U) != 0 || address < 1 || address > 4) return;
    f = &chassis_feedback[address - 1];
    if (frame->DLC == 7 && frame->Data[0] == 0x36 &&
        frame->Data[1] <= 1 && frame->Data[6] == 0x6B)
    {
        magnitude = ((uint32_t)frame->Data[2] << 24) | ((uint32_t)frame->Data[3] << 16) |
                    ((uint32_t)frame->Data[4] << 8) | frame->Data[5];
        f->position = frame->Data[1] ? -(int64_t)magnitude : (int64_t)magnitude;
        f->position_ms = chassis_ms;
        ++f->position_seq;
    }
    else if (frame->DLC == 3 && frame->Data[0] == 0x3A && frame->Data[2] == 0x6B)
    {
        f->flags = frame->Data[1];
        f->flags_ms = chassis_ms;
        ++f->flags_seq;
    }
}
/* CHASSIS_RX_TEST_END */


/**
	* @brief   CAN1_RX0接收中断
	* @param   无
	* @retval  无
	*/
void CAN1_RX0_IRQHandler (void)
{
    CanRxMsg frame;
    while (CAN_MessagePending(CAN1, CAN_FIFO0))
    {
        CAN_Receive(CAN1, CAN_FIFO0, &frame);
        chassis_receive(&frame);
        can.CAN_RxMsg = frame;
        can.rxFrameFlag = true;
    }
}

/**
	* @brief   CAN发送多个字节
	* @param   无
	* @retval  无
	*/
void can_SendCmd(__IO uint8_t *cmd, uint8_t len)
{
	__IO uint8_t i = 0, j = 0, k = 0, l = 0, packNum = 0;

	// 除去ID地址和功能码后的数据长度
	j = len - 2;

	// 发送数据
	while(i < j)
	{
		// 数据个数
		k = j - i;

		// 填充缓存
		can.CAN_TxMsg.StdId = 0x00;
		can.CAN_TxMsg.ExtId = ((uint32_t)cmd[0] << 8) | (uint32_t)packNum;
		can.CAN_TxMsg.Data[0] = cmd[1];
		can.CAN_TxMsg.IDE = CAN_Id_Extended;
		can.CAN_TxMsg.RTR = CAN_RTR_Data;

		// 小于8字节命令
		if(k < 8)
		{
			for(l=0; l < k; l++,i++) { can.CAN_TxMsg.Data[l + 1] = cmd[i + 2]; } can.CAN_TxMsg.DLC = k + 1;
		}
		// 大于8字节命令，分包发送，每包数据最多发送8个字节
		else
		{
			for(l=0; l < 7; l++,i++) { can.CAN_TxMsg.Data[l + 1] = cmd[i + 2]; } can.CAN_TxMsg.DLC = 8;
		}

		// 发送数据
		CAN_Transmit(CAN1, (CanTxMsg *)(&can.CAN_TxMsg));

		// 记录发送的第几包的数据
		++packNum;
	}
}

uint8_t can_GetRxFlag(void)
{
	if (can_RxFlag == 1)			//如果标志位为1
	{
		can_RxFlag = 0;
		return 1;					//则返回1，并自动清零标志位
	}
	return 0;						//如果标志位为0，则返回0
}
