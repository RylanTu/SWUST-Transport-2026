#ifndef CHASSIS_PROGRESS_H
#define CHASSIS_PROGRESS_H
#include <math.h>
#include <stdint.h>

/* 四轮共同进度内核，由pid.c统一推进路线，模块自身不访问硬件。
 * 调用方必须给出已按各轮接收时间对齐的名义误差，而非预览目标误差。
 * 阈值由调用方依据反馈延迟、轮速和实测动态提供，本模块不内置最佳值。
 * 进度暂停/减慢不代表已发出的预览目标停止执行。 */
typedef struct {
    double progress_ms, rate;
    uint32_t sequence[4], received[4];
    unsigned seen;
    double persistent_ms[4];
} ChassisProgress;

typedef struct {
    double minimum_rate, deceleration_per_s, recovery_per_s;
    double persistence_ms;
    uint32_t maximum_age_ms;
} ChassisProgressConfig;

static void chassis_progress_reset(ChassisProgress *s)
{
    unsigned i;
    s->progress_ms=0;s->rate=1;s->seen=0;
    for(i=0;i<4;i++) {
        s->sequence[i]=s->received[i]=0;s->persistent_ms[i]=0;
    }
}

/* direction为同一历史时刻的轮运动方向；换向处没有明确方向时传0。
 * 重复序号不累计持续落后；迟包、时间回绕及不可信数据不冒充新反馈。
 * 返回共同倍率。反馈失效时平滑回到名义速率，遵循只记录、不自动停车约定。 */
static double chassis_progress_update(ChassisProgress *s,const ChassisProgressConfig *c,
    uint32_t now,uint32_t wall_dt,const double error[4],const double direction[4],
    const double allowed_lag[4],const uint32_t sequence[4],const uint32_t received[4],
    unsigned valid)
{
    unsigned i;double desired=1,dt=wall_dt/1000.0;
    for(i=0;i<4;i++) {
        unsigned bit=1U<<i;
        int usable=(valid&bit) && sequence[i] &&
            (uint32_t)(now-received[i])<=c->maximum_age_ms &&
            isfinite(error[i]) && isfinite(direction[i]) &&
            isfinite(allowed_lag[i]) && allowed_lag[i]>0 && direction[i]!=0;
        if(!usable) {s->persistent_ms[i]=0;s->seen&=~bit;continue;}
        if(!(s->seen&bit) || sequence[i]!=s->sequence[i]) {
            uint32_t interval=received[i]-s->received[i];
            double lag=direction[i]>0 ? error[i]:-error[i];
            if((s->seen&bit) && interval && interval<=c->maximum_age_ms &&
               lag>allowed_lag[i]) s->persistent_ms[i]+=interval;
            else s->persistent_ms[i]=0;
            s->sequence[i]=sequence[i];s->received[i]=received[i];s->seen|=bit;
        }
        if(s->persistent_ms[i]>=c->persistence_ms) desired=c->minimum_rate;
    }
    if(desired<s->rate) s->rate=fmax(desired,s->rate-c->deceleration_per_s*dt);
    else s->rate=fmin(desired,s->rate+c->recovery_per_s*dt);
    return s->rate;
}

/* 返回本周期路线增量，真实控制周期不随之改变。最终余量只积分一次。
 * 四轮目标、航向和前馈必须全部使用[start,start+返回值]。
 * 速度由该区间位移/真实周期计算，不能再除以缩短后的路线周期。 */
static double chassis_progress_advance(ChassisProgress *s,double total,uint32_t wall_dt)
{
    double step=fmin(fmax(0,total-s->progress_ms),wall_dt*s->rate);
    s->progress_ms+=step;return step;
}
#endif
