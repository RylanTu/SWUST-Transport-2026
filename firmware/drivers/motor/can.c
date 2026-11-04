#include "can.h"
#include "motion_raw_log.h"
#define CAN_RAW_SUBMIT(frame,box,cmd) motion_raw_can(2,(frame)->ExtId,(frame)->IDE,(frame)->RTR,(frame)->DLC,box,(frame)->Data,(cmd)->ticket,(cmd)->batch)
#define CAN_RAW_RESULT(box,status,reason,cmd) motion_raw_tx_result(box,status,reason,(cmd)->ticket,(cmd)->batch)
#include "can_position_trace.h"
static void can_position_trace_sent(const uint8_t *data,unsigned len,uint32_t batch,unsigned sync_address);
#define CAN_POSITION_TRACE_SENT(cmd) can_position_trace_sent((cmd)->data,(cmd)->len,(cmd)->batch,can_sync_address)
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
static volatile int32_t motor_actual_position[6];
static volatile uint32_t motor_actual_sequence[6];
static volatile uint32_t motor_actual_received_ms[6];
extern uint32_t pwm_sample_millis(void);
/* 记录完整FD与FF发送完成的批次；失败/过期的队列项不会进入已发送快照。 */
static CanPositionTrace position_tx_staged[4],position_tx_sent[4];
static void can_position_trace_sent(const uint8_t *d,unsigned len,uint32_t batch,unsigned sync_address)
{
    unsigned i;
    if(len==13 && d[0]>=1 && d[0]<=4 && d[1]==0xFD && d[10] && d[11]) {
        CanPositionTrace *p=&position_tx_staged[d[0]-1];
        uint32_t magnitude=((uint32_t)d[6]<<24)|((uint32_t)d[7]<<16)|((uint32_t)d[8]<<8)|d[9];
        p->target=d[2]?-(int32_t)magnitude:(int32_t)magnitude;
        p->rpm=((uint16_t)d[3]<<8)|d[4];p->batch=batch;
    } else if(d[1]==0xFF && batch) {
        for(i=0;i<4;i++) if(position_tx_staged[i].batch==batch && (!sync_address || sync_address==i+1)) {
            position_tx_sent[i]=position_tx_staged[i];
            position_tx_sent[i].sent_ms=pwm_sample_millis();
        }
    }
}
void chassis_position_tx_snapshot(uint8_t address,CanPositionTrace *out)
{
    uint32_t saved=__get_PRIMASK();__disable_irq();
    if(address>=1 && address<=4) *out=position_tx_sent[address-1];
    else {out->target=0;out->rpm=0;out->batch=out->sent_ms=0;}
    __set_PRIMASK(saved);
}
/* 接收时刻与值、序号原子读取，不能把控制周期发现新回复的时刻当采样时刻。 */
uint32_t chassis_position_timed_snapshot(uint8_t address,int32_t *position,uint32_t *received_ms)
{
    uint32_t saved,sequence=0;
    if(address<1 || address>4) return 0;
    saved=__get_PRIMASK();__disable_irq();
    sequence=motor_actual_sequence[address-1];
    *position=motor_actual_position[address-1];*received_ms=motor_actual_received_ms[address-1];
    __set_PRIMASK(saved);return sequence;
}


/* 0x36没有电机采样时间字段。这里只记录CAN完整接收时刻，不能冒充采样时刻。
 * 同一次临界区读取值、序号、接收时间，避免两个反馈拼成一个快照。 */
uint32_t arm_position_timed_snapshot(uint8_t addr,int32_t *position,uint32_t *received_ms)
{
    uint32_t saved,sequence;
    if(addr<5 || addr>6) return 0;
    saved=__get_PRIMASK();__disable_irq();
    sequence=motor_actual_sequence[addr-1];
    *position=motor_actual_position[addr-1];
    *received_ms=motor_actual_received_ms[addr-1];
    __set_PRIMASK(saved);
    return sequence;
}
static uint32_t motor_position_snapshot(uint8_t addr,int32_t *position)
{
    uint32_t saved,sequence;
    if(addr<1 || addr>6) return 0;
    /* Read position and sequence in one IRQ-protected snapshot. */
    saved=__get_PRIMASK();__disable_irq();
    sequence=motor_actual_sequence[addr-1];
    *position=motor_actual_position[addr-1];
    __set_PRIMASK(saved);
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
    motion_raw_can(1,can.CAN_RxMsg.IDE==CAN_Id_Extended?can.CAN_RxMsg.ExtId:can.CAN_RxMsg.StdId,
        can.CAN_RxMsg.IDE,can.CAN_RxMsg.RTR,can.CAN_RxMsg.DLC,can.CAN_RxMsg.FMI,can.CAN_RxMsg.Data,0,0);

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
           (can.CAN_RxMsg.ExtId&255)==0 && addr>=1 && addr<=6 &&
           can.CAN_RxMsg.DLC==7 && can.CAN_RxMsg.Data[0]==0x36 &&
           can.CAN_RxMsg.Data[1]<=1 && can.CAN_RxMsg.Data[6]==0x6B) {
            uint32_t magnitude=((uint32_t)can.CAN_RxMsg.Data[2]<<24)|
                ((uint32_t)can.CAN_RxMsg.Data[3]<<16)|
                ((uint32_t)can.CAN_RxMsg.Data[4]<<8)|can.CAN_RxMsg.Data[5];
            if(magnitude<=0x7fffffffUL) {
                motor_actual_position[addr-1]=can.CAN_RxMsg.Data[1] ? -(int32_t)magnitude:(int32_t)magnitude;
                motor_actual_received_ms[addr-1]=pwm_sample_millis();
                ++motor_actual_sequence[addr-1];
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

uint32_t chassis_position_snapshot(uint8_t addr,int32_t *position)
{
    return addr>=1 && addr<=4 ? motor_position_snapshot(addr,position):0;
}
uint32_t arm_position_snapshot(uint8_t addr,int32_t *position)
{
    return addr>=5 && addr<=6 ? motor_position_snapshot(addr,position):0;
}

/* 队列失败计数；CAN发送成功不等于电机应用层确认。 */
uint32_t can_motion_failure_count(void)
{
    return can_sync_skipped+can_tx_failures+can_queue_dropped;
}
