#ifndef WHEEL_PREVIEW_H
#define WHEEL_PREVIEW_H
#include <math.h>
#include <string.h>

/* 制动区内平滑收回时间预览。四轮使用同一时刻，始终包含当前完整周期。
 * smoothstep在两端导数为零；只改预览，不改轨迹积分、补偿或最终位置。
 * 短动作最多使用后半段，避免从起步就收回预览。 */
static float wheel_preview_end(float now,float total,float tick,float lookahead,float brake)
{
    float current=fminf(now+tick,total);
    float window=fminf(brake,total*0.5f);
    float fraction=window>0 ? fmaxf(0,fminf(1,(total-now)/window)):1;
    float blend=fraction*fraction*(3-2*fraction);
    /* 短动作的预览跨度也须受窗口约束，保证截止时刻单调前进，不能收回到
     * 已发目标之后：smoothstep最大斜率1.5，取window/2使时间导数至少0.25。 */
    float extra=fmaxf(0,lookahead-tick);
    if(window>0) extra=fminf(extra,window*0.5f);
    return fminf(total,current+extra*blend);
}

/* 四轮共用截止时刻的单调预览。输入均为未乘安装方向的轮脉冲，不重标定路线。
 * 5ms小段若与当前方向相反，就让四轮共同保留该小段起点，绝不越过首次换向。
 * 这是保守离散约束，不声称求出了连续轨迹的精确极值。 */
typedef struct {
    double offset[4];
    float horizon_ms[4];
    int direction[4];
    unsigned clipped;
} WheelPreview;
static int wheel_preview_direction(double x)
{ return x>0.0001 ? 1:(x< -0.0001 ? -1:0); }
static void wheel_preview_begin(WheelPreview *p,const double step[4],float dt)
{
    unsigned i;memset(p,0,sizeof(*p));
    for(i=0;i<4;i++) {p->direction[i]=wheel_preview_direction(step[i]);p->horizon_ms[i]=dt;}
}
static void wheel_preview_append(WheelPreview *p,const double delta[4],float end_ms)
{
    unsigned i;
    /* 必须先检查全部轮子，再提交整组增量；否则轮序会影响截止位置。
     * 任一轮换向后四轮一起冻结预览，保持同一轨迹时刻和规划航向。 */
    if(p->clipped) return;
    for(i=0;i<4;i++) {
        int direction=wheel_preview_direction(delta[i]);
        if(direction && p->direction[i] && direction!=p->direction[i]) {
            p->clipped=0x0f;return;
        }
    }
    for(i=0;i<4;i++) {
        int direction=wheel_preview_direction(delta[i]);
        if(direction) p->direction[i]=direction;
        p->offset[i]+=delta[i];p->horizon_ms[i]=end_ms;
    }
}
/* 规划之后叠加航向反馈，可能改变某轮本周期方向。
 * 任一轮冲突时四轮统一退到本周期末；当前周期位移仍完整执行。
 * 不逐轮选择不同的未来时刻，也不把航向PID外推到未来。 */
static void wheel_preview_guard_heading(WheelPreview *p,const double step[4],float dt)
{
    unsigned i;
    for(i=0;i<4;i++) if(step[i]*p->offset[i]<-0.0001) break;
    if(i==4) return;
    for(i=0;i<4;i++) {p->offset[i]=0;p->horizon_ms[i]=dt;}
    p->clipped=0x0f;
}
/* 限速与实际目标残差对应：落后轮即使已进入名义反转段，仍可能先正向追赶。
 * 不篡改绝对目标符号。位置模式的方向由目标-实际位置决定，RPM只是正的限速。
 * 反馈过期时不能据此加速追赶，只按当前名义位置估算；状态另行记录。
 * 限速只在换向附近或方向冲突时使用，不改变普通单调直线的速度策略。 */
static unsigned wheel_preview_limit(double target,double actual,double nominal_start,
                                   float horizon,unsigned base,int fresh,double pulses_per_rev,double catchup_cap)
{
    double error=target-(fresh?actual:nominal_start);
    double cap=fresh?fmax((double)base,catchup_cap):(double)base;
    double rpm=ceil(fabs(error)*60000.0/(pulses_per_rev*fmax(1.0,horizon)));
    return (unsigned)fmin(1000.0,fmax(1.0,fmin(cap,rpm)));
}
#endif
