#include "can.h"
#include "can_tx_ordered.h"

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
static volatile int32_t chassis_position[4];
static volatile uint32_t chassis_sequence[4];
uint32_t chassis_position_snapshot(uint8_t addr,int32_t *position)
{
    uint32_t sequence,check;
    if(addr<1 || addr>4) return 0;
    do {
        sequence=chassis_sequence[addr-1];
        *position=chassis_position[addr-1];
        check=chassis_sequence[addr-1];
    } while(sequence!=check);
    return sequence;
}


/**
	* @brief   CAN1_RX0接收中断
	* @param   无
	* @retval  无
	*/
void CAN1_RX0_IRQHandler (void)
{
	// 接收一包数据
	CAN_Receive(CAN1, CAN_FIFO0, (CanRxMsg *)(&can.CAN_RxMsg));

//	if(can.CAN_RxMsg.Data[1] == 0x9F && can.CAN_RxMsg.ExtId == 0x00000200){
//		can.CAN_RxMsg.Data[1] = 0x00;
//		can_RxFlag = 1;
//	}

	// 一帧数据接收完成，置位帧标志位
	/* Decode chassis actual position in native signed 65536/rev units.
     * Do not consume or alter the existing CAN frame used by arm feedback. */
    {
        uint32_t addr=can.CAN_RxMsg.ExtId>>8;
        if(can.CAN_RxMsg.IDE==CAN_Id_Extended &&
           (can.CAN_RxMsg.ExtId&255)==0 && addr>=1 && addr<=4 &&
           can.CAN_RxMsg.DLC==7 && can.CAN_RxMsg.Data[0]==0x36 &&
           can.CAN_RxMsg.Data[1]<=1 && can.CAN_RxMsg.Data[6]==0x6B) {
            uint32_t magnitude=((uint32_t)can.CAN_RxMsg.Data[2]<<24)|
                ((uint32_t)can.CAN_RxMsg.Data[3]<<16)|
                ((uint32_t)can.CAN_RxMsg.Data[4]<<8)|can.CAN_RxMsg.Data[5];
            if(magnitude<=0x7fffffffUL) {
                chassis_position[addr-1]=can.CAN_RxMsg.Data[1] ? -(int32_t)magnitude:(int32_t)magnitude;
                ++chassis_sequence[addr-1];
            }
        }
    }
    can.rxFrameFlag = true;
	// 清除中断挂起标志位
	CAN_ClearITPendingBit(CAN1, CAN_IT_FMP0);
}

/**
	* @brief   CAN发送多个字节
	* @param   无
	* @retval  无
	*/
/* TIM7 owns asynchronous CAN progress, even while foreground arm work waits. */
void TIM7_IRQHandler(void)
{
    if(TIM_GetITStatus(TIM7,TIM_IT_Update)==SET) {
        TIM_ClearITPendingBit(TIM7,TIM_IT_Update);
        can_tx_service(DWT->CYCCNT);
    }
}
void can_SendCmd(__IO uint8_t *cmd,uint8_t len)
{
    uint32_t saved,ticket,start;
    unsigned context=__get_IPSR()!=0;
    if(!cmd || len<3 || len>CAN_TX_CMD_MAX) return;
    saved=can_tx_lock();
    ticket=can_enqueue(cmd,len,context,DWT->CYCCNT);
    __set_BASEPRI(saved);
    /* Preserve foreground command-completion semantics. Interrupt producers
     * never wait. No priority mask is held during this bounded foreground wait. */
    if(!context && ticket && __get_BASEPRI()==0 && __get_PRIMASK()==0) {
        start=DWT->CYCCNT;
        while((int32_t)(can_done_ticket-ticket)<0 &&
              (uint32_t)(DWT->CYCCNT-start)<can_cycles_us(150000U)) { __WFI(); }
        if((int32_t)(can_done_ticket-ticket)<0) {
            saved=can_tx_lock();++can_tx_failures;__set_BASEPRI(saved);
        }
    }
}
void can_tx_diagnostics(uint32_t *failures,uint32_t *dropped,uint32_t *expired,
                        uint32_t *skipped,uint32_t *peak,uint32_t *age_us)
{
    *failures=can_tx_failures;*dropped=can_queue_dropped;
    *expired=can_queue_expired;*skipped=can_sync_skipped;
    *peak=can_queue_peak;*age_us=can_tx_max_age_cycles/(SystemCoreClock/1000000U);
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
