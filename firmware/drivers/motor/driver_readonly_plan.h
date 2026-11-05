#ifndef DRIVER_READONLY_PLAN_H
#define DRIVER_READONLY_PLAN_H
#include <stdint.h>
/* 查询调度不依赖硬件：四轮轮流读取；元数据每60秒重采，避免日志晚启动漏掉。
 * 不发送写参数、清零、使能、同步或运动命令。只记录，不参与控制。 */
typedef struct { uint32_t last_ms,metadata_ms; unsigned started,metadata,slot; } DriverReadonlyPlan;
static unsigned driver_readonly_next(DriverReadonlyPlan *s,uint32_t now,uint8_t cmd[4])
{
    static const uint8_t meta[4]={0x1F,0x21,0x23,0x42};
    static const uint8_t status[3]={0x3A,0x37,0x24};
    unsigned length=3;
    if(s->started && (uint32_t)(now-s->last_ms)<100U) return 0;
    if(!s->started || (uint32_t)(now-s->metadata_ms)>=60000U) {
        s->metadata=0;s->metadata_ms=now;
    }
    s->started=1;s->last_ms=now;
    if(s->metadata<16U) {
        cmd[0]=(uint8_t)(s->metadata%4U+1U);cmd[1]=meta[s->metadata/4U];
        ++s->metadata;
        if(cmd[1]==0x42) {cmd[2]=0x6C;length=4;}
    } else {
        /* 连续三组四轮转速，然后一组状态/误差/母线电压。每轮转速约1.9Hz。
         * 这是低频辅助诊断，不能据此重建快速振荡；CPOS轮询保持原频率。 */
        cmd[0]=(uint8_t)(s->slot%4U+1U);
        cmd[1]=(s->slot%16U<12U) ? 0x35:status[(s->slot/16U)%3U];
        s->slot=(s->slot+1U)%48U;
    }
    cmd[length-1]=0x6B;return length;
}
#endif
