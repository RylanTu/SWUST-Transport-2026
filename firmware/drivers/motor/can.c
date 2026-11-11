#include "can.h"
#include "motion_raw_log.h"
#define CAN_RAW_SUBMIT(frame,box,cmd) motion_raw_can(2,(frame)->ExtId,(frame)->IDE,(frame)->RTR,(frame)->DLC,box,(frame)->Data,(cmd)->ticket,(cmd)->batch)
#define CAN_RAW_RESULT(box,status,reason,cmd) motion_raw_tx_result(box,status,reason,(cmd)->ticket,(cmd)->batch)
#include "can_position_trace.h"
static void can_position_trace_sent(const uint8_t *data,unsigned len,uint32_t batch,unsigned sync_address);
#define CAN_POSITION_TRACE_SENT(cmd) can_position_trace_sent((cmd)->data,(cmd)->len,(cmd)->batch,can_sync_address)
#include "can_tx_ordered.h"


/**********************************************************
***	ZDT_X57²½½ø±Õ»·¿ØÖÆÀı³Ì
***	±àĞ´×÷Õß£ºZHANGDATOU
***	¼¼ÊõÖ§³Ö£ºÕÅ´óÍ·±Õ»·ËÅ·ş
***	ÌÔ±¦µêÆÌ£ºhttps://zhangdatou.taobao.com
***	CSDN²©¿Í£ºhttp s://blog.csdn.net/zhangdatou666
***	qq½»Á÷Èº£º262438510
**********************************************************/

uint8_t can_RxFlag = 0;
uint8_t test4 = 0;

__IO CAN_t can = {0};
/* Arm query diagnostics: IRQ only copies; foreground formats after failure. */
static volatile uint32_t arm_query_count[2],arm_raw_count[2],arm_raw_id[2];
static volatile uint8_t arm_raw_dlc[2],arm_raw_bytes[2][8];
void arm_can_diagnostic(uint8_t addr,uint32_t *queries,uint32_t *received,uint32_t *id,uint8_t *dlc,uint8_t *data)
{
    uint32_t saved;unsigned i,index;
    if(addr<5 || addr>6) return;
    index=addr-5;saved=__get_PRIMASK();__disable_irq();
    *queries=arm_query_count[index];*received=arm_raw_count[index];*id=arm_raw_id[index];*dlc=arm_raw_dlc[index];
    for(i=0;i<8;i++) data[i]=arm_raw_bytes[index][i];
    __set_PRIMASK(saved);
}
static volatile int32_t motor_actual_position[6];
static volatile uint32_t motor_actual_sequence[6];
static volatile uint32_t motor_actual_received_ms[6];
extern uint32_t pwm_sample_millis(void);
/* ¼ÇÂ¼ÍêÕûFDÓëFF·¢ËÍÍê³ÉµÄÅú´Î£»Ê§°Ü/¹ıÆÚµÄ¶ÓÁĞÏî²»»á½øÈëÒÑ·¢ËÍ¿ìÕÕ¡£ */
static CanPositionTrace position_tx_staged[4],position_tx_sent[4];
static uint32_t zero_staged[4],zero_sent_batch,zero_trigger_batch;
static unsigned zero_trigger_mask;
uint32_t chassis_zero_speed_tx_snapshot(void)
{
    uint32_t saved=__get_PRIMASK(),batch;__disable_irq();
    batch=zero_sent_batch;__set_PRIMASK(saved);return batch;
}

static void can_position_trace_sent(const uint8_t *d,unsigned len,uint32_t batch,unsigned sync_address)
{
    unsigned i;
    if(len==8 && d[0]>=1 && d[0]<=4 && d[1]==0xF6 && !d[3] && !d[4] && d[6])
        zero_staged[d[0]-1]=batch;
    if(d[1]==0xFF && batch) {
        if(zero_trigger_batch!=batch) {zero_trigger_batch=batch;zero_trigger_mask=0;}
        for(i=0;i<4;i++)
            if(zero_staged[i]==batch && (!sync_address || sync_address==i+1))
                zero_trigger_mask|=1U<<i;
        if(zero_trigger_mask==15U) zero_sent_batch=batch;
    }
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
/* ½ÓÊÕÊ±¿ÌÓëÖµ¡¢ĞòºÅÔ­×Ó¶ÁÈ¡£¬²»ÄÜ°Ñ¿ØÖÆÖÜÆÚ·¢ÏÖĞÂ»Ø¸´µÄÊ±¿Ìµ±²ÉÑùÊ±¿Ì¡£ */
uint32_t chassis_position_timed_snapshot(uint8_t address,int32_t *position,uint32_t *received_ms)
{
    uint32_t saved,sequence=0;
    if(address<1 || address>4) return 0;
    saved=__get_PRIMASK();__disable_irq();
    sequence=motor_actual_sequence[address-1];
    *position=motor_actual_position[address-1];*received_ms=motor_actual_received_ms[address-1];
    __set_PRIMASK(saved);return sequence;
}


/* 0x36Ã»ÓĞµç»ú²ÉÑùÊ±¼ä×Ö¶Î¡£ÕâÀïÖ»¼ÇÂ¼CANÍêÕû½ÓÊÕÊ±¿Ì£¬²»ÄÜÃ°³ä²ÉÑùÊ±¿Ì¡£
 * Í¬Ò»´ÎÁÙ½çÇø¶ÁÈ¡Öµ¡¢ĞòºÅ¡¢½ÓÊÕÊ±¼ä£¬±ÜÃâÁ½¸ö·´À¡Æ´³ÉÒ»¸ö¿ìÕÕ¡£ */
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
	* @brief   CAN1_RX0½ÓÊÕÖĞ¶Ï
	* @param   ÎŞ
	* @retval  ÎŞ
	*/
void CAN1_RX0_IRQHandler (void)
{
	// ½ÓÊÕÒ»°üÊı¾İ
	CAN_Receive(CAN1, CAN_FIFO0, (CanRxMsg *)(&can.CAN_RxMsg));
    motion_raw_can(1,can.CAN_RxMsg.IDE==CAN_Id_Extended?can.CAN_RxMsg.ExtId:can.CAN_RxMsg.StdId,
        can.CAN_RxMsg.IDE,can.CAN_RxMsg.RTR,can.CAN_RxMsg.DLC,can.CAN_RxMsg.FMI,can.CAN_RxMsg.Data,0,0);

//	if(can.CAN_RxMsg.Data[1] == 0x9F && can.CAN_RxMsg.ExtId == 0x00000200){
//		can.CAN_RxMsg.Data[1] = 0x00;
//		can_RxFlag = 1;
//	}

	// Ò»Ö¡Êı¾İ½ÓÊÕÍê³É£¬ÖÃÎ»Ö¡±êÖ¾Î»
	/* Decode chassis actual position in native signed 65536/rev units.
     * Do not consume or alter the existing CAN frame used by arm feedback. */
    {
        uint32_t addr=can.CAN_RxMsg.ExtId>>8;
        if(addr>=5 && addr<=6) {
            unsigned i,index=addr-5;
            ++arm_raw_count[index];arm_raw_id[index]=can.CAN_RxMsg.ExtId;
            arm_raw_dlc[index]=can.CAN_RxMsg.DLC;
            for(i=0;i<8;i++) arm_raw_bytes[index][i]=can.CAN_RxMsg.Data[i];
        }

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
	// Çå³ıÖĞ¶Ï¹ÒÆğ±êÖ¾Î»
	CAN_ClearITPendingBit(CAN1, CAN_IT_FMP0);
}

/**
	* @brief   CAN·¢ËÍ¶à¸ö×Ö½Ú
	* @param   ÎŞ
	* @retval  ÎŞ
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
    if(cmd[0]>=5 && cmd[0]<=6 && cmd[1]==0x36) ++arm_query_count[cmd[0]-5];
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
	if (can_RxFlag == 1)			//Èç¹û±êÖ¾Î»Îª1
	{
		can_RxFlag = 0;
		return 1;					//Ôò·µ»Ø1£¬²¢×Ô¶¯ÇåÁã±êÖ¾Î»
	}
	return 0;						//Èç¹û±êÖ¾Î»Îª0£¬Ôò·µ»Ø0
}

uint32_t chassis_position_snapshot(uint8_t addr,int32_t *position)
{
    return addr>=1 && addr<=4 ? motor_position_snapshot(addr,position):0;
}
uint32_t arm_position_snapshot(uint8_t addr,int32_t *position)
{
    return addr>=5 && addr<=6 ? motor_position_snapshot(addr,position):0;
}

/* ¶ÓÁĞÊ§°Ü¼ÆÊı£»CAN·¢ËÍ³É¹¦²»µÈÓÚµç»úÓ¦ÓÃ²ãÈ·ÈÏ¡£ */
uint32_t can_motion_failure_count(void)
{
    return can_sync_skipped+can_tx_failures+can_queue_dropped;
}

#if MOTION_RAW_LOG_ACTIVE && MOTOR_READONLY_DIAGNOSTICS
#include "driver_readonly_plan.h"
/* ä»…ä»å‰å°æ—¥å¿—æœåŠ¡è°ƒç”¨ã€‚é˜Ÿåˆ—ç©ºä¸”æ²¡æœ‰æœªæäº¤åŒæ­¥ç»„æ‰æ’å…¥æŸ¥è¯¢ï¼›
 * æŒé”æ£€æŸ¥å¹¶å…¥é˜Ÿï¼Œä¸ç­‰å¾…å›å¤ã€ä¸æ‰“å°ã€ä¸å‡å°‘CPOSæŸ¥è¯¢ã€‚
 * å·²æ”¶åˆ°å››è½®ä½ç½®åæ‰å¼€å§‹ï¼Œé¿å…åœ¨CANåˆå§‹åŒ–å‰è®¿é—®å¤–è®¾ã€‚ */
void can_driver_readonly_poll(void)
{
    static DriverReadonlyPlan plan;
    uint32_t saved,now;uint8_t cmd[4];unsigned i,len;
    if(__get_IPSR()!=0 || __get_PRIMASK()!=0 || __get_BASEPRI()!=0) return;
    for(i=0;i<4;i++) if(!motor_actual_sequence[i]) return;
    now=pwm_sample_millis();saved=can_tx_lock();
    if(can_count || can_stage[0].mask || can_stage[1].mask) {
        __set_BASEPRI(saved);return;
    }
    len=driver_readonly_next(&plan,now,cmd);
    if(len) (void)can_enqueue(cmd,(uint8_t)len,0,DWT->CYCCNT);
    __set_BASEPRI(saved);
}
#endif
