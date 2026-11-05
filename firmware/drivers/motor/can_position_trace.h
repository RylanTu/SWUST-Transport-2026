#ifndef CAN_POSITION_TRACE_H
#define CAN_POSITION_TRACE_H
#include <stdint.h>
/* 最后一个已完成CAN发送且同步触发成功的绝对位置批次。
 * 这是总线发送事实，不是驱动器已执行到位的确认。 */
typedef struct {
    int32_t target;
    uint32_t sent_ms,batch;
    uint16_t rpm;
} CanPositionTrace;
void chassis_position_tx_snapshot(uint8_t address,CanPositionTrace *out);
/* 四轮零速及广播同步均发送完成的批次；不代表驱动器已经停稳。 */
uint32_t chassis_zero_speed_tx_snapshot(void);
uint32_t chassis_position_timed_snapshot(uint8_t address,int32_t *position,uint32_t *received_ms);
#endif
