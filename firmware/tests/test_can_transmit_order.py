"""Run actual asynchronous CAN queue against a deterministic mailbox model."""
from pathlib import Path
import subprocess,tempfile
from source_for_tests import c_function
root=Path(__file__).resolve().parents[2]
source=(root/'firmware/drivers/motor/can.c').read_bytes().decode('latin1')
send=c_function(source,'can_SendCmd')
trace=c_function(source,'can_position_trace_sent')
harness=r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define CAN1 0
#define CAN_Id_Extended 4
#define CAN_RTR_Data 0
#define CAN_TxStatus_NoMailBox 4
#define CAN_TxStatus_Ok 1
#define CAN_TxStatus_Failed 0
typedef struct {uint32_t StdId,ExtId;uint8_t Data[8],IDE,RTR,DLC;} CanTxMsg;
static struct {uint32_t CYCCNT;} dwt;
#define DWT (&dwt)
static uint32_t now;
#define __IO volatile
static uint32_t SystemCoreClock=1000000,mask;
static unsigned interrupt_context=1;
static unsigned __get_IPSR(void){return interrupt_context;}
static unsigned __get_PRIMASK(void){return 0;}
void can_SendCmd(volatile uint8_t *cmd,uint8_t len);
static unsigned accepted,completed,cancelled,busy,fail_frame,hang,operations,active;
static uint32_t tx_started,tx_duration=500;
static CanTxMsg frames[2048];
static uint32_t stamps[2048];
static uint32_t __get_BASEPRI(void){return mask;}
static void __set_BASEPRI(uint32_t x){mask=x;}
static void __DSB(void){}
static void __ISB(void){}
static uint8_t CAN_Transmit(int bus,CanTxMsg *tx){
 assert(bus==0 && mask && mask<=64 && !active);++operations;
 if(busy)return CAN_TxStatus_NoMailBox;
 frames[accepted]=*tx;stamps[accepted++]=now;tx_started=now;active=1;return 0;
}
static uint8_t CAN_TransmitStatus(int bus,uint8_t box){
 assert(bus==0 && box==0 && active);++operations;
 if(hang || (uint32_t)(now-tx_started)<tx_duration)return 2;
 if(accepted==fail_frame)return CAN_TxStatus_Failed;
 active=0;++completed;return CAN_TxStatus_Ok;
}
static void CAN_CancelTransmit(int bus,uint8_t box){assert(bus==0 && box==0 && active);active=0;++cancelled;}
#include "can_position_trace.h"
static CanPositionTrace position_tx_staged[4],position_tx_sent[4];
static uint32_t zero_staged[4],zero_sent_batch,zero_trigger_batch;
static unsigned zero_trigger_mask;
static uint32_t pwm_sample_millis(void){return now/1000;}
static void can_position_trace_sent(const uint8_t *d,unsigned len,uint32_t batch,unsigned sync_address);
#define CAN_POSITION_TRACE_SENT(cmd) can_position_trace_sent((cmd)->data,(cmd)->len,(cmd)->batch,can_sync_address)
#include "can_tx_ordered.h"
static void tick(void){operations=0;can_tx_service(now);assert(operations<=1 && mask==0);now+=250;}
static void __WFI(void){tick();dwt.CYCCNT=now;}
static void drain(void){unsigned n=0;while(can_count && n++<1000)tick();assert(!can_count && !active);}
static void reset(void){
 memset(zero_staged,0,sizeof(zero_staged));zero_sent_batch=zero_trigger_batch=zero_trigger_mask=0;
 memset(position_tx_staged,0,sizeof(position_tx_staged));memset(position_tx_sent,0,sizeof(position_tx_sent));
 can_head=can_tail=can_count=0;can_next_ticket=can_next_batch=can_done_ticket=0;
 can_mailbox=CAN_TxStatus_NoMailBox;can_offset=2;can_packet=can_attempt_started=can_gap_active=0;
 can_tx_failures=can_sync_skipped=can_queue_dropped=can_queue_expired=can_queue_peak=can_tx_max_age_cycles=0;
 memset(can_stage,0,sizeof(can_stage));accepted=completed=cancelled=busy=fail_frame=hang=active=0;mask=now=dwt.CYCCNT=0;tx_duration=500;
 can_pending_members=can_sync_remaining=can_sync_address=0;
}
static uint8_t p[13]={2,0xFD,0,0,200,0,0,0,1,0,1,1,0x6B};
static uint8_t sync_cmd[4]={0,0xFF,0x66,0x6B};
static uint32_t batch(unsigned ctx){
 for(unsigned addr=1;addr<=4;addr++){p[0]=addr;assert(!can_enqueue(p,13,ctx,now));}
 return can_enqueue(sync_cmd,4,ctx,now);
}
static void zero_batch(void){
 uint8_t z[8]={0,0xF6,0,0,0,230,1,0x6b};
 for(unsigned a=1;a<=4;a++){z[0]=a;can_enqueue(z,8,1,now);}
 can_enqueue(sync_cmd,4,1,now);
}
int main(void){
 reset();zero_batch();assert(!zero_sent_batch);drain();assert(zero_sent_batch==1);
 reset();zero_batch();fail_frame=3;drain();assert(!zero_sent_batch);
 fail_frame=0;zero_batch();drain();assert(zero_sent_batch==2);
 /* 模拟另一组残留同步缓存，四个逐地址触发全部完成才算零速已发。 */
 reset();can_pending_members=CAN_ARM_MEMBERS;zero_batch();drain();assert(zero_sent_batch==1);

 /* Production ISR entry returns without advancing time or touching a mailbox. */
 reset();for(unsigned a=1;a<=4;a++){p[0]=a;can_SendCmd(p,13);}
 can_SendCmd(sync_cmd,4);assert(now==0 && accepted==0 && can_count==5);
 assert(!position_tx_sent[0].batch); /* 入队不等于已发送。 */
 drain();assert(accepted==9 && frames[8].Data[0]==0xff);
 for(unsigned i=0;i<4;i++) assert(position_tx_sent[i].batch==1 && position_tx_sent[i].target==256 && position_tx_sent[i].rpm==200);
 reset();uint32_t ticket=batch(1);assert(can_count==5 && !accepted);drain();
 assert(accepted==9 && completed==9 && can_done_ticket==ticket);
 assert(frames[0].ExtId==512 && frames[1].ExtId==513 && frames[0].DLC==8 && frames[1].DLC==5);
 assert(frames[8].Data[0]==0xFF);assert(stamps[2]-stamps[1]>=1000);
 assert(now<20000); /* Healthy full position batch drains before next 20 ms tick. */
 /* Interleaved producers: each sync still follows its own four complete wheels. */
 reset();p[0]=1;can_enqueue(p,13,0,now);batch(1);
 for(unsigned addr=2;addr<=4;addr++){p[0]=addr;can_enqueue(p,13,0,now);}
 can_enqueue(sync_cmd,4,0,now);drain();assert(accepted==18 && frames[8].Data[0]==0xFF && frames[17].Data[0]==0xFF);
 /* A partial wheel frame failure discards its entire remaining batch and sync. */
 reset();batch(1);fail_frame=2;drain();assert(accepted==2 && cancelled==1 && can_tx_failures==1 && can_sync_skipped==1);
 for(unsigned i=0;i<4;i++) assert(!position_tx_sent[i].batch);
 fail_frame=0;batch(1);drain();assert(accepted==11 && frames[10].Data[0]==0xFF);
 reset();batch(1);hang=1;drain();assert(can_tx_failures==1 && cancelled==1 && accepted==1);
 reset();batch(1);busy=1;drain();assert(can_tx_failures==1 && !accepted && now<=2500);
 /* Queue capacity rejects a whole batch, never a prefix or its sync. */
 reset();for(unsigned i=0;i<6;i++)assert(batch(1));assert(!batch(1));
 assert(can_count==30 && can_queue_dropped==1 && can_sync_skipped==1);drain();assert(accepted==54);
 reset();batch(1);now=100001;drain();assert(!accepted && can_queue_expired==1 && can_sync_skipped==1);
 reset();p[0]=1;can_enqueue(p,13,1,now);can_enqueue(sync_cmd,4,1,now);
 assert(!can_count && can_sync_skipped==1);
 /* Foreground waits with interrupts enabled and remains command synchronous. */
 reset();interrupt_context=0;uint8_t read[3]={5,0x36,0x6b};can_SendCmd(read,3);
 assert(completed==1 && !can_count && !mask);
 mask=128;unsigned before=accepted;can_SendCmd(read,3);assert(mask==128 && accepted==before);
 mask=0;drain();interrupt_context=1;
 /* Counter wrap and raw three-frame arm command. */
 reset();now=0xfffffc00U;batch(1);drain();assert(accepted==9);
 reset();uint8_t arm[20]={5,0x4c};arm[19]=0x6b;can_enqueue(arm,20,0,now);drain();assert(accepted==3 && frames[2].ExtId==1282);
 /* 机械臂两轴与四轮同样必须整批排队；任一分片失败不能触发另一轴。 */
 reset();p[0]=6;can_enqueue(p,13,0,now);p[0]=5;can_enqueue(p,13,0,now);
 can_enqueue(sync_cmd,4,0,now);assert(can_count==3);fail_frame=3;drain();
 assert(can_tx_failures==1 && can_sync_skipped==1 && accepted==3);
 /* 失败可能在驱动器留有缓存，后续四轮批次只逐地址触发四轮。 */
 fail_frame=0;unsigned arm_failed_end=accepted;batch(1);drain();
 unsigned wheel_triggers=0;
 for(unsigned i=arm_failed_end;i<accepted;i++) if(frames[i].Data[0]==0xff){
  unsigned addr=frames[i].ExtId>>8;assert(addr>=1 && addr<=4);wheel_triggers++;
 }
 assert(wheel_triggers==4);
 /* 同组新目标完整覆盖后可以重新广播；不存在迟到的旧目标。 */
 p[0]=5;can_enqueue(p,13,0,now);p[0]=6;can_enqueue(p,13,0,now);
 can_enqueue(sync_cmd,4,0,now);drain();assert(frames[accepted-1].ExtId==0 && !can_pending_members);
 reset();p[0]=5;can_enqueue(p,13,0,now);can_enqueue(sync_cmd,4,0,now);assert(!can_count && can_sync_skipped==1);
 /* Steady 50 Hz traffic does not grow a backlog. */
 reset();for(unsigned latency=500;latency<=1500;latency+=500)
 for(unsigned n=0;n<50;n++){
  tx_duration=latency;
  uint32_t start=now;batch(1);drain();assert((uint32_t)(now-start)<20000);now=start+20000;
 }assert(can_queue_peak==5 && !can_queue_dropped && !can_tx_failures);
 puts("CAN async: bounded service, order, spacing, atomic batches, interleaved producers, failure, overflow, expiry, wrap and 50 Hz passed");
}
'''
with tempfile.TemporaryDirectory(dir=root/'tmp') as d:
 c=Path(d)/'can.c';exe=Path(d)/'can.exe';c.write_text(harness+send+trace,encoding="utf8")
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I',str(root/'firmware/drivers/motor'),str(c),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
