#ifndef CHASSIS_POSITION_SETTLE_H
#define CHASSIS_POSITION_SETTLE_H

#include <math.h>
#include <stdint.h>
#include "robot_config.h"

/* 停车收尾只调整到固定终点的速度，不增加距离补偿。
 * 四轮按剩余误差比例分配同一个速度包络，尽量同时收敛。
 * 本模块没有硬件访问，便于独立测试单位、边界和异常反馈。 */
typedef struct {
    double envelope_rpm; /* 最大剩余误差对应车轮的限速。 */
    uint16_t previous_rpm[4];
    unsigned captured; /* 四轮位置及有效低速均达标后保持。 */
    unsigned command_initialized;
    unsigned approach_initialized;
    uint16_t approach_rpm[4]; /* 本段固定的收尾限速，不随CPOS噪声反复换档。 */
    double limited_rpm[4]; /* 连续限速状态，保留不足1RPM的变化，避免重复取整加速。 */
} ChassisPositionSettle;

/* 只在接管一次：继承已发命令的限速，不把实测回摆速度变成新限速。
 * 限速不是实际速度；有效低速仍由独立反馈验收。 */
static void chassis_settle_begin(ChassisPositionSettle *state,const uint16_t rpm[4])
{
    unsigned i;
    state->envelope_rpm=0;
    state->captured=0;
    state->approach_initialized=0;
    for(i=0;i<4;i++) {
        state->previous_rpm[i]=rpm[i] ? rpm[i]:1;
        state->limited_rpm[i]=state->previous_rpm[i];
        state->envelope_rpm=fmax(state->envelope_rpm,state->limited_rpm[i]);
    }
    state->command_initialized=1;
}

static void chassis_settle_speeds(ChassisPositionSettle *state,
                                  const double error[4], uint32_t elapsed_ms,
                                  uint16_t rpm[4])
{
    unsigned i;
    double maximum_error=0, desired_rpm, change;
    for(i=0;i<4;i++) maximum_error=fmax(maximum_error,fabs(error[i]));
    /* 所有轮子都在原绝对目标上时，1RPM只是保持指令的限速，不产生新增行程。 */
    if(maximum_error<0.001) {
        state->envelope_rpm=0;
        for(i=0;i<4;i++) rpm[i]=1;
        return;
    }
    desired_rpm=fmin(NAV_POSITION_FINISH_MAX_RPM,
        maximum_error*60000.0/(NAV_POSITION_PULSES_PER_REV*NAV_POSITION_FINISH_RESPONSE_MS));
    /* 调度延迟不允许一次跳升多倍速度；正常周期按真实耗时推进。 */
    change=(desired_rpm>=state->envelope_rpm ? NAV_POSITION_FINISH_ACCEL_RPM_S:
        NAV_POSITION_FINISH_DECEL_RPM_S)*fmin(elapsed_ms,50U)/1000.0;
    state->envelope_rpm+=fmax(-change,fmin(change,desired_rpm-state->envelope_rpm));
    for(i=0;i<4;i++) {
        double coordinated=state->envelope_rpm*fabs(error[i])/maximum_error;
        /* Emm转速为整数RPM。向上取整保留小误差纠正能力，方向由绝对目标决定。 */
        rpm[i]=(uint16_t)fmax(1.0,ceil(coordinated));
    }
}

/* 收尾专用的限速防反复加速保护，不是新增位置PID，也不改变最终绝对目标。
 * 速度必须来自两次不同有效CPOS及其接收时间；无效/过期速度不能视作零。
 * 只有四轮进入原位置窗口且有效速度均足够低，才锁住1RPM保持目标，继续用原低速与稳定窗口验收。
 * 捕获后的明显逸出允许重新接近；若无法收敛，原超时路径仍然生效。
 * 目标改变只解除捕获；不能丢弃已有命令速度，否则小幅纠偏也会重新起步。 */
static void chassis_settle_feedback_speeds(ChassisPositionSettle *state,
        const double error[4],const double velocity[4],unsigned velocity_valid_mask,
        uint32_t elapsed_ms,uint16_t rpm[4])
{
    unsigned i,inside=velocity_valid_mask==15U;
    unsigned feedback_valid=velocity_valid_mask==15U;
    double maximum=0;
    double fraction=1,dt=fmin(elapsed_ms,50U)/1000.0;
    if(!state->command_initialized) {
        const uint16_t initial[4]={1,1,1,1};
        chassis_settle_begin(state,initial);
    }
    chassis_settle_speeds(state,error,elapsed_ms,rpm);
    for(i=0;i<4;i++) {
        maximum=fmax(maximum,fabs(error[i]));
        if(!isfinite(error[i]) || !isfinite(velocity[i])) feedback_valid=0;
        if(!isfinite(error[i]) || fabs(error[i])>NAV_POSITION_TOLERANCE_PULSES ||
           !isfinite(velocity[i]) || fabs(velocity[i])>NAV_POSITION_SETTLE_PULSES_PER_S)
            inside=0;
    }
    /* 捕获不是永久锁存：负载扰动或回摆可能让车轮重新离开目标。
     * 以两倍原位置窗口解除保持形成迟滞，避免8脉冲边界的取整噪声
     * 反复切档。这只是重新接近门槛，最终验收仍严格使用原8脉冲。
     * 只使用四轮有效反馈；随后仍经过方向保护及共同限速斜坡，
     * 不重置已发速度、不移动绝对终点，也不将解除保持当成成功。 */
    if(state->captured && feedback_valid &&
       maximum>2.0*NAV_POSITION_TOLERANCE_PULSES) state->captured=0;
    if(inside) state->captured=1;
    for(i=0;i<4;i++) {
        uint16_t previous=state->previous_rpm[i] ? state->previous_rpm[i]:1;
        double continuous=maximum>0 ? state->envelope_rpm*fabs(error[i])/maximum:0;
        unsigned valid=(velocity_valid_mask&(1U<<i)) && isfinite(velocity[i]);
        double toward=error[i]>=0 ? velocity[i]:-velocity[i];
        /* 回摆时误差增大不代表需要加速：实际远离目标，应先降低限速，
         * 由驱动器保持原绝对目标完成制动/换向。目标方向绝不人为翻转。
         * 单轮已经进入位置窗口也不再追高限速；整车成功仍要求四轮有效
         * 低速和完整稳定窗口，不能把此处的1RPM候选当作已经停稳。 */
        if(isfinite(error[i]) &&
           (fabs(error[i])<=NAV_POSITION_TOLERANCE_PULSES ||
            (valid && toward < -NAV_POSITION_SETTLE_PULSES_PER_S)))
            rpm[i]=1;
        if(state->captured) rpm[i]=1;
        else if(rpm[i]>previous) {
            double requested=rpm[i]*NAV_POSITION_PULSES_PER_REV/60.0;
            /* 整数限速升级需越过半个RPM，抑制临界误差引起的1/2档切换。
             * 实际向目标速度已达到候选限速时，不再上调限速追赶。
             * 不反转指令方向，不把速度误差累加到终点。 */
            if(!valid ||
               toward>=requested || continuous<=previous+0.5)
                rpm[i]=previous;
        }
    }
    /* 先完成四轮误差比例分配和反馈约束，再限制最终输出。
     * 使用一个共同插值比例，避免每轮各走不同的速度过渡进度。
     * 捕获仅发生在四轮位置和有效低速均达标时，可直接进入1RPM保持。
     * 整数RPM指令有小于1RPM的量化误差，但连续状态不丢失小数预算。 */
    if(!state->captured) for(i=0;i<4;i++) {
        double delta=rpm[i]-state->limited_rpm[i];
        double budget=(delta>=0 ? NAV_POSITION_FINISH_ACCEL_RPM_S:
                                      NAV_POSITION_FINISH_DECEL_RPM_S)*dt;
        if(fabs(delta)>budget) fraction=fmin(fraction,budget/fabs(delta));
    }
    for(i=0;i<4;i++) {
        if(state->captured) state->limited_rpm[i]=1;
        else state->limited_rpm[i]+=fraction*(rpm[i]-state->limited_rpm[i]);
        rpm[i]=(uint16_t)fmax(1,ceil(state->limited_rpm[i]));
        state->previous_rpm[i]=rpm[i];
    }
}


/* 固定终点的稳定限速收尾：STM32不再根据每次差分速度切换1/2/3RPM。
 * 这里只提供驱动器位置闭环的速度上限，不是速度指令或新增位置PID。
 * 接管限速取已发限速与“初始残差/原150ms响应时间”的较大值，仍受
 * 原30RPM上限约束。之后保持该限速，避免重新规划驱动器内部轨迹。
 * 位置/速度均满足后才进入保持；新鲜度、航向及稳定窗口由调用方验收。
 * 不把无效速度当零，不改变终点，不将到位窗口内的运动视作成功。 */
static inline void chassis_settle_stable_speeds(ChassisPositionSettle *state,
        const double error[4],const double velocity[4],unsigned valid_mask,
        uint32_t elapsed_ms,uint16_t rpm[4])
{
    unsigned i,quiet=valid_mask==15U,valid=valid_mask==15U;
    double maximum=0,fraction=1,dt=fmin(elapsed_ms,50U)/1000.0;
    if(!state->command_initialized) {
        const uint16_t seed[4]={1,1,1,1};chassis_settle_begin(state,seed);
    }
    for(i=0;i<4;i++) {
        if(!isfinite(error[i]) || !isfinite(velocity[i])) valid=quiet=0;
        if(isfinite(error[i])) maximum=fmax(maximum,fabs(error[i]));
        if(fabs(error[i])>NAV_POSITION_TOLERANCE_PULSES ||
           fabs(velocity[i])>NAV_POSITION_SETTLE_PULSES_PER_S) quiet=0;
    }
    if(!state->approach_initialized) {
        for(i=0;i<4;i++) {
            double residual=isfinite(error[i]) ? fabs(error[i])*60000.0/
                (NAV_POSITION_PULSES_PER_REV*NAV_POSITION_FINISH_RESPONSE_MS):0;
            state->approach_rpm[i]=(uint16_t)fmax(1,ceil(fmin(NAV_POSITION_FINISH_MAX_RPM,
                fmax(state->limited_rpm[i],residual))));
        }
        state->approach_initialized=1;
    }
    if(state->captured && valid && maximum>2*NAV_POSITION_TOLERANCE_PULSES)
        state->captured=0;
    if(quiet) state->captured=1;
    for(i=0;i<4;i++) {
        double delta=state->approach_rpm[i]-state->limited_rpm[i];
        double budget=(delta>=0 ? NAV_POSITION_FINISH_ACCEL_RPM_S:
                                  NAV_POSITION_FINISH_DECEL_RPM_S)*dt;
        /* 无效速度时允许降限速，但不得据此升限速。 */
        if(delta>0 && (!(valid_mask&(1U<<i)) || !isfinite(velocity[i]))) fraction=0;
        if(fabs(delta)>budget) fraction=fmin(fraction,budget/fabs(delta));
    }
    for(i=0;i<4;i++) {
        if(state->captured) state->limited_rpm[i]=1;
        else state->limited_rpm[i]+=fraction*(state->approach_rpm[i]-state->limited_rpm[i]);
        rpm[i]=(uint16_t)fmax(1,ceil(state->limited_rpm[i]));
        state->previous_rpm[i]=rpm[i];
    }
}

#endif
