"""Exercise production CAN framing, bounded waits and failed-batch gating."""
from pathlib import Path
import subprocess
import tempfile

root=Path(__file__).resolve().parents[2]
source=(root/'firmware/drivers/motor/can.c').read_bytes().decode('latin1')
function=source[source.index('void can_SendCmd('):source.index('uint8_t can_GetRxFlag')]
harness=r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#define __IO volatile
#define CAN1 0
#define CAN_Id_Extended 4
#define CAN_RTR_Data 0
#define CAN_TxStatus_NoMailBox 4
#define CAN_TxStatus_Ok 1
#define CAN_TxStatus_Failed 0
#define CoreDebug_DEMCR_TRCENA_Msk 1
#define DWT_CTRL_CYCCNTENA_Msk 1
typedef struct { uint32_t StdId,ExtId; uint8_t Data[8],IDE,RTR,DLC; } CanTxMsg;
static struct { uint32_t DEMCR; } debug_regs;
static struct { uint32_t CTRL,CYCCNT; } dwt_regs;
#define CoreDebug (&debug_regs)
#define DWT (&dwt_regs)
static uint32_t SystemCoreClock=1000000,mask;
static unsigned attempts,accepted,completed,cancelled,busy,fail_frame,hang;
static CanTxMsg frames[32];
static uint32_t __get_BASEPRI(void) { return mask; }
static void __set_BASEPRI(uint32_t x) { mask=x; }
static void __DSB(void) {}
static void __ISB(void) {}
static uint8_t CAN_Transmit(int bus,CanTxMsg *tx) {
    assert(bus==0 && mask>0 && mask<=64);
    DWT->CYCCNT+=100; ++attempts;
    if(busy) { --busy;return CAN_TxStatus_NoMailBox; }
    assert(accepted==completed+cancelled); /* Earlier frame already resolved. */
    frames[accepted++]=*tx;
    return 0;
}
static uint8_t CAN_TransmitStatus(int bus,uint8_t box) {
    assert(bus==0 && box==0);
    DWT->CYCCNT+=100;
    if(hang) return 2;
    if(accepted==fail_frame) return CAN_TxStatus_Failed;
    ++completed;return CAN_TxStatus_Ok;
}
static void CAN_CancelTransmit(int bus,uint8_t box) {
    assert(bus==0 && box==0);++cancelled;
}
#include "can_tx_ordered.h"
'''
suite=r'''
static void reset(void) {
    attempts=accepted=completed=cancelled=busy=fail_frame=hang=0;
    mask=0;DWT->CYCCNT=0;can_chassis_stage_failed=0;
}
int main(void) {
    uint8_t p[13]={2,0xFD,0,0,200,0,0,0,1,0,1,1,0x6B};
    uint8_t sync[4]={0,0xFF,0x66,0x6B};
    reset();busy=5;
    can_SendCmd(p,13);can_SendCmd(sync,4);
    assert(accepted==3 && completed==3 && attempts==8 && mask==0);
    assert(frames[0].ExtId==512 && frames[1].ExtId==513);
    assert(frames[2].ExtId==0 && frames[2].Data[0]==0xFF);
    assert(frames[0].DLC==8 && frames[1].DLC==5);
    reset();fail_frame=2;
    unsigned failures=can_tx_failures,skipped=can_sync_skipped;
    can_SendCmd(p,13);can_SendCmd(sync,4);
    assert(accepted==2 && cancelled==1 && mask==0);
    assert(can_tx_failures==failures+1 && can_sync_skipped==skipped+1);
    fail_frame=0;
    for(unsigned addr=1;addr<=4;addr++) {p[0]=addr;can_SendCmd(p,13);}
    can_SendCmd(sync,4);
    assert(accepted==11 && frames[10].Data[0]==0xFF);
    reset();busy=1000;
    can_SendCmd(p,13);assert(accepted==0 && attempts<=21 && mask==0);
    reset();hang=1;
    can_SendCmd(p,13);assert(accepted==1 && cancelled==1 && DWT->CYCCNT<=2200 && mask==0);
    reset();p[0]=5;fail_frame=1;
    can_SendCmd(p,13);assert(!can_chassis_stage_failed);
    reset();mask=32;can_SendCmd(p,13);assert(mask==32);
    reset();mask=128;can_SendCmd(p,13);assert(mask==128);
    puts("CAN: multipart completion order, mailbox retry, bounded failure, skipped partial batch and recovery passed");
}
'''
with tempfile.TemporaryDirectory() as directory:
    c=Path(directory)/'can.c';exe=Path(directory)/'can.exe'
    c.write_text(harness+function+suite,encoding='latin1')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I',str(root/'firmware/drivers/motor'),str(c),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
