#ifndef CAN_TX_ORDERED_H
#define CAN_TX_ORDERED_H

/* Bound polling by the Cortex-M4 cycle counter, not a timer interrupt.
 * IMU priority 0 remains live while a multipart command is serialized. */
static volatile uint32_t can_tx_failures,can_sync_skipped;
static uint8_t can_chassis_stage_failed;

static uint32_t can_tx_lock(void)
{
    uint32_t saved=__get_BASEPRI();
    if(saved==0 || saved>64) __set_BASEPRI(64); /* Group 2: preemption >=1. */
    __DSB(); __ISB();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    return saved;
}

static int can_tx_frame(CanTxMsg *frame)
{
    uint32_t start=DWT->CYCCNT;
    uint32_t budget=SystemCoreClock/500; /* At most 2 ms per CAN frame. */
    uint8_t mailbox;
    do {
        mailbox=CAN_Transmit(CAN1,frame);
        if(mailbox!=CAN_TxStatus_NoMailBox) break;
    } while((uint32_t)(DWT->CYCCNT-start)<budget);
    if(mailbox!=CAN_TxStatus_NoMailBox) {
        uint8_t status;
        do {
            status=CAN_TransmitStatus(CAN1,mailbox);
            if(status==CAN_TxStatus_Ok) return 1;
            if(status==CAN_TxStatus_Failed) break;
        } while((uint32_t)(DWT->CYCCNT-start)<budget);
        CAN_CancelTransmit(CAN1,mailbox);
    }
    ++can_tx_failures;
    return 0;
}
#endif
