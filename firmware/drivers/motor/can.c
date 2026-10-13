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
void can_SendCmd(__IO uint8_t *cmd,uint8_t len)
{
    uint32_t saved;
    uint8_t offset=2,packet=0;
    if(!cmd || len<3) return;
    saved=can_tx_lock();
    /* Never start a wheel batch containing missing or incomplete commands. */
    if(cmd[0]==0 && cmd[1]==0xFF && can_chassis_stage_failed) {
        can_chassis_stage_failed=0;
        ++can_sync_skipped;
        __set_BASEPRI(saved);
        return;
    }
    while(offset<len) {
        CanTxMsg frame={0};
        uint8_t payload=(uint8_t)(len-offset),i;
        if(payload>7) payload=7;
        frame.ExtId=((uint32_t)cmd[0]<<8)|packet++;
        frame.IDE=CAN_Id_Extended;
        frame.RTR=CAN_RTR_Data;
        frame.DLC=payload+1;
        frame.Data[0]=cmd[1];
        for(i=0;i<payload;i++) frame.Data[i+1]=cmd[offset++];
        if(!can_tx_frame(&frame)) {
            if(cmd[0]>=1 && cmd[0]<=4 &&
               (cmd[1]==0xFD || cmd[1]==0xF6 || cmd[1]==0xFE))
                can_chassis_stage_failed=1;
            break;
        }
    }
    __set_BASEPRI(saved);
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
