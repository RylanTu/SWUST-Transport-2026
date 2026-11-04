#ifndef CAN_TX_ORDERED_H
#define CAN_TX_ORDERED_H

/* 生产端只复制定长上限内的命令，TIM7 每次服务推进一次硬件操作。
 * 中断里不循环等待邮箱或发送完成；等待状态跨服务周期保存。
 * ticket 标识命令完成进度，batch 标识同步批次，两者不能混用。 */
#define CAN_TX_PREEMPT_MASK (1U << 6)
#define CAN_TX_QUEUE_SIZE 32U
#define CAN_TX_CMD_MAX 24U
#define CAN_TX_TIMEOUT_US 2000U
#define CAN_TX_STALE_MS 100U
#define CAN_TX_COMMAND_GAP_US 1000U
#define CAN_CHASSIS_MEMBERS 0x0FU /* 1..4号底盘电机 */
#define CAN_ARM_MEMBERS     0x30U /* 5..6号升降、前推电机 */

/* 生产实现记录已发送位置；主机队列测试可提供同名钩子。默认无副作用。 */
#ifndef CAN_POSITION_TRACE_SENT
#define CAN_POSITION_TRACE_SENT(cmd) ((void)0)
#endif

/* 被动记录邮箱提交及结果；默认测试钩子无副作用。 */
#ifndef CAN_RAW_SUBMIT
#define CAN_RAW_SUBMIT(frame,box,cmd) ((void)0)
#define CAN_RAW_RESULT(box,status,reason,cmd) ((void)0)
#endif

typedef struct {
    uint8_t data[CAN_TX_CMD_MAX],len;
    uint32_t batch,ticket,stamp;
    uint8_t members;
} CanQueuedCommand;
typedef struct {
    CanQueuedCommand axis[6];
    uint8_t mask,bad;
} CanAxisStage;
static CanQueuedCommand can_queue[CAN_TX_QUEUE_SIZE];
/* 前台与 TIM4 使用独立暂存槽，防止抢占时把两组四轮目标混成一批。 */
static CanAxisStage can_stage[2];
static unsigned can_head,can_tail,can_count;
static uint32_t can_next_ticket,can_next_batch;
static volatile uint32_t can_done_ticket;
static volatile uint32_t can_tx_failures,can_sync_skipped,can_queue_dropped,can_queue_expired;
static volatile uint32_t can_queue_peak,can_tx_max_age_cycles;
static uint8_t can_mailbox=CAN_TxStatus_NoMailBox,can_offset=2,can_packet;
static uint8_t can_frame_bytes,can_attempt_started,can_gap_active;
static uint32_t can_attempt_stamp,can_gap_stamp;
/* 发送失败不能证明驱动器没收到目标。保留可能残留的同步目标位图。
 * 若下一批属于另一个机构，其FF改为逐地址触发，绝不广播启动残留目标。
 * 同组下一批完整覆盖后恢复广播；正常四轮批次的发送顺序和时序不变。 */
static uint8_t can_pending_members,can_sync_remaining,can_sync_address;

static uint32_t can_tx_lock(void)
{
    uint32_t saved=__get_BASEPRI();
    if(saved==0 || saved>CAN_TX_PREEMPT_MASK) __set_BASEPRI(CAN_TX_PREEMPT_MASK);
    __DSB(); __ISB();
    return saved;
}
static uint32_t can_cycles_us(uint32_t us) {return (SystemCoreClock/1000000U)*us;}
static void can_copy_command(CanQueuedCommand *out,const volatile uint8_t *cmd,uint8_t len)
{
    unsigned i;
    out->len=len;
    for(i=0;i<len;i++) out->data[i]=cmd[i];
}
static void can_push(CanQueuedCommand *cmd,uint32_t batch,uint32_t now)
{
    cmd->batch=batch;cmd->stamp=now;cmd->ticket=++can_next_ticket;
    can_queue[can_tail]=*cmd;
    can_tail=(can_tail+1U)%CAN_TX_QUEUE_SIZE;
    ++can_count;
    if(can_count>can_queue_peak) can_queue_peak=can_count;
}
/* 持生产者锁入队。同一同步批次在队列中整体提交，
 * 不允许另一个生产者的命令插入到轴目标与启动命令之间。 */
static uint32_t can_enqueue(const volatile uint8_t *cmd,uint8_t len,unsigned context,uint32_t now)
{
    CanAxisStage *stage=&can_stage[context?1:0];
    CanQueuedCommand item;
    unsigned axis=cmd[0]>=1 && cmd[0]<=6;
    unsigned sync_axis=axis && ((len==13 && cmd[1]==0xFD && cmd[11]) ||
                      (len==8 && cmd[1]==0xF6 && cmd[6]) ||
                      (len==5 && cmd[1]==0xFE && cmd[3]));
    if(sync_axis) {
        unsigned index=cmd[0]-1U,bit=1U<<index;
        if(stage->mask & bit) stage->bad=1;
        can_copy_command(&stage->axis[index],cmd,len);
        stage->mask|=bit;
        return 0;
    }
    if(cmd[0]==0 && cmd[1]==0xFF) {
        uint32_t batch;
        unsigned i;
        unsigned members=stage->mask,count=members==CAN_ARM_MEMBERS ? 2U:4U;
        static const unsigned order[6]={1,0,2,3,5,4};
        /* 底盘1..4、机械臂5..6各自成组，不允许残缺或跨机构混组。 */
        if((members!=CAN_CHASSIS_MEMBERS && members!=CAN_ARM_MEMBERS) || stage->bad || can_count>CAN_TX_QUEUE_SIZE-count-1U) {
            ++can_sync_skipped;++can_queue_dropped;
            stage->mask=stage->bad=0;
            return 0;
        }
        batch=++can_next_batch;
        if(batch==0) batch=++can_next_batch;
        for(i=0;i<6;i++) if(members & (1U<<order[i])) {
            stage->axis[order[i]].members=(uint8_t)members;
            can_push(&stage->axis[order[i]],batch,now);
        }
        can_copy_command(&item,cmd,len);item.members=(uint8_t)members;can_push(&item,batch,now);
        stage->mask=stage->bad=0;
        return can_next_ticket;
    }
    if(can_count==CAN_TX_QUEUE_SIZE) {++can_queue_dropped;return 0;}
    can_copy_command(&item,cmd,len);item.members=0;can_push(&item,0,now);
    return can_next_ticket;
}
static void can_pop(void)
{
    can_done_ticket=can_queue[can_head].ticket;
    can_head=(can_head+1U)%CAN_TX_QUEUE_SIZE;--can_count;
    can_offset=2;can_packet=0;can_attempt_started=0;
    can_sync_remaining=can_sync_address=0;
}
static void can_discard_batch(void)
{
    uint32_t batch=can_queue[can_head].batch;
    /* 整批取消，尤其不能在某个轴发送失败后继续发同步触发。 */
    if(batch) ++can_sync_skipped;
    do {can_pop();} while(batch && can_count && can_queue[can_head].batch==batch);
}
static void can_tx_service(uint32_t now)
{
    CanQueuedCommand *cmd;
    uint32_t saved=can_tx_lock();
    if(!can_count) goto done;
    cmd=&can_queue[can_head];
    if(can_mailbox!=CAN_TxStatus_NoMailBox) {
        uint8_t status=CAN_TransmitStatus(CAN1,can_mailbox);
        if(status==CAN_TxStatus_Ok) {
            CAN_RAW_RESULT(can_mailbox,status,0,cmd);
            can_mailbox=CAN_TxStatus_NoMailBox;
            can_offset+=can_frame_bytes;++can_packet;can_attempt_started=0;
            if(can_offset>=cmd->len) {
                CAN_POSITION_TRACE_SENT(cmd);
                if(cmd->data[1]==0xFF && cmd->members) {
                    if(can_sync_address) {
                        uint8_t bit=(uint8_t)(1U<<(can_sync_address-1U));
                        can_pending_members &= (uint8_t)~bit;
                        can_sync_remaining &= (uint8_t)~bit;
                        if(can_sync_remaining) {
                            can_offset=2;can_packet=0;can_sync_address=0;
                            can_gap_stamp=now;can_gap_active=1;
                            goto done;
                        }
                    } else can_pending_members=0;
                }
                can_pop();can_gap_stamp=now;can_gap_active=1;
            }
        } else if(status==CAN_TxStatus_Failed ||
                  (uint32_t)(now-can_attempt_stamp)>=can_cycles_us(CAN_TX_TIMEOUT_US)) {
            CAN_RAW_RESULT(can_mailbox,status,1,cmd);
            CAN_CancelTransmit(CAN1,can_mailbox);
            can_mailbox=CAN_TxStatus_NoMailBox;
            ++can_tx_failures;can_discard_batch();
            can_gap_stamp=now;can_gap_active=1;
        }
        goto done;
    }
    if(can_gap_active) {
        if((uint32_t)(now-can_gap_stamp)<can_cycles_us(CAN_TX_COMMAND_GAP_US)) goto done;
        can_gap_active=0;
    }
    if((uint32_t)(now-cmd->stamp)>=can_cycles_us(CAN_TX_STALE_MS*1000U)) {
        CAN_RAW_RESULT(CAN_TxStatus_NoMailBox,0xff,2,cmd);
        ++can_queue_expired;can_discard_batch();goto done;
    }
    if(!can_attempt_started) {can_attempt_stamp=now;can_attempt_started=1;}
    {
        CanTxMsg frame={0};
        unsigned i;
        uint8_t address=cmd->data[0];
        uint32_t age=now-cmd->stamp;
        if(age>can_tx_max_age_cycles) can_tx_max_age_cycles=age;
        can_frame_bytes=cmd->len-can_offset;
        if(can_frame_bytes>7) can_frame_bytes=7;
        if(cmd->members && cmd->data[1]!=0xFF)
            can_pending_members |= (uint8_t)(1U<<(address-1U));
        if(cmd->data[1]==0xFF && cmd->members) {
            if(!can_sync_remaining && (can_pending_members & (uint8_t)~cmd->members))
                can_sync_remaining=cmd->members;
            if(can_sync_remaining) {
                for(address=1;address<=6;address++)
                    if(can_sync_remaining & (1U<<(address-1U))) break;
                can_sync_address=address;
            }
        }
        frame.ExtId=((uint32_t)address<<8)|can_packet;
        frame.IDE=CAN_Id_Extended;frame.RTR=CAN_RTR_Data;
        frame.DLC=can_frame_bytes+1;frame.Data[0]=cmd->data[1];
        for(i=0;i<can_frame_bytes;i++) frame.Data[i+1]=cmd->data[can_offset+i];
        can_mailbox=CAN_Transmit(CAN1,&frame);
        if(can_mailbox!=CAN_TxStatus_NoMailBox) CAN_RAW_SUBMIT(&frame,can_mailbox,cmd);
        if(can_mailbox==CAN_TxStatus_NoMailBox &&
           (uint32_t)(now-can_attempt_stamp)>=can_cycles_us(CAN_TX_TIMEOUT_US)) {
            CAN_RAW_RESULT(CAN_TxStatus_NoMailBox,0xff,3,cmd);
            ++can_tx_failures;can_discard_batch();
        }
    }
done:
    __set_BASEPRI(saved);
}
#endif
