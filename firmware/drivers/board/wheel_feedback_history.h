#ifndef WHEEL_FEEDBACK_HISTORY_H
#define WHEEL_FEEDBACK_HISTORY_H
#include <stdint.h>
#include <string.h>

/* 保存真实系统时钟下的名义轮位置，不保存未来预览目标。
 * 32点在20ms周期下覆盖620ms；超出历史的数据拒绝外推。
 * 接收时刻只能提供对齐估计，不能冒充驱动器采样时刻。
 * 固定容量、无分配、无硬件访问，仅由位置流控制上下文使用。 */
#define WHEEL_HISTORY_CAPACITY 32U
typedef struct {
    uint32_t stamp[WHEEL_HISTORY_CAPACITY];
    double position[WHEEL_HISTORY_CAPACITY][4];
    unsigned next,count;
} WheelFeedbackHistory;

static void wheel_history_push(WheelFeedbackHistory *h,uint32_t stamp,const double position[4])
{
    unsigned slot=h->next;
    if(h->count) {
        unsigned last=(h->next+WHEEL_HISTORY_CAPACITY-1U)%WHEEL_HISTORY_CAPACITY;
        if(h->stamp[last]==stamp) {
            memcpy(h->position[last],position,sizeof(h->position[last]));
            return;
        }
    }
    h->stamp[slot]=stamp;
    memcpy(h->position[slot],position,sizeof(h->position[slot]));
    h->next=(slot+1U)%WHEEL_HISTORY_CAPACITY;
    if(h->count<WHEEL_HISTORY_CAPACITY) ++h->count;
}

static int wheel_history_at(const WheelFeedbackHistory *h,uint32_t stamp,unsigned wheel,double *position)
{
    unsigned n,older;
    if(!h->count || wheel>=4) return 0;
    older=(h->next+WHEEL_HISTORY_CAPACITY-h->count)%WHEEL_HISTORY_CAPACITY;
    if(stamp==h->stamp[older]) {*position=h->position[older][wheel];return 1;}
    for(n=1;n<h->count;n++) {
        unsigned newer=(older+1U)%WHEEL_HISTORY_CAPACITY;
        uint32_t span=h->stamp[newer]-h->stamp[older];
        uint32_t offset=stamp-h->stamp[older];
        /* 无符号时间差支持毫秒计数回绕；只接受历史区间内的插值。 */
        if(span && offset<=span) {
            *position=h->position[older][wheel]+
                (h->position[newer][wheel]-h->position[older][wheel])*(double)offset/span;
            return 1;
        }
        older=newer;
    }
    return 0;
}
#endif
