#ifndef STATION_ARC_PROFILE_H
#define STATION_ARC_PROFILE_H
#include <math.h>
/* 整次回转共用五次曲线：首尾速度、加速度为零，过渡角不停转。 */
static float station_arc_progress(float t)
{
    double u=t;
    if(t<=0) return 0;
    if(t>=1) return 1;
    return (float)(u*u*u*(10.0+u*(-15.0+6.0*u)));
}
static float station_arc_gate_time(float fraction)
{
    float lo=0,hi=1,mid;
    unsigned i;
    for(i=0;i<24;i++) {
        mid=(lo+hi)*0.5f;
        if(station_arc_progress(mid)<fraction) lo=mid; else hi=mid;
    }
    return (lo+hi)*0.5f;
}
/* 径向运动沿用单次位置命令的硬件缓起停；为其预留完整时长，
 * 不在20度过渡角把舵机刹停。这里依据指令模型，不代表实际到位反馈。 */
/* 两侧分别分配时间，仅外伸/收回的一侧受径向时间限制。
 * 过渡角共用非零速度和零加速度，不再把整段回转一起拖慢。 */
static void station_arc_times(float span,float rate,float radial_ms,float gate_time,
                              int departing,float *first,float *second,float *velocity)
{
    float f=station_arc_progress(gate_time),a=span*f,b=span-a;
    *first=fmaxf(50.0f,1875.0f*a/rate);
    *second=fmaxf(50.0f,1875.0f*b/rate);
    if(departing) *first=fmaxf(*first,radial_ms+40.0f);
    else *second=fmaxf(*second,radial_ms+40.0f);
    *velocity=fminf(a/(*first),b/(*second));
}
static float station_arc_duration(float span,float rate,float radial_ms,
                                  float gate_time,int departing)
{
    float a,b,v;
    station_arc_times(span,rate,radial_ms,gate_time,departing,&a,&b,&v);
    return a+b;
}
/* 五次Hermite段；端点位置、速度、加速度连续，速度单位deg/ms。 */
static float station_arc_piece(float t,float distance,float ms,float v0,float v1)
{
    float t2=t*t,t3=t2*t,t4=t3*t,t5=t4*t;
    return distance*station_arc_progress(t)+ms*(v0*(t-6*t3+8*t4-3*t5)
                                               +v1*(-4*t3+7*t4-3*t5));
}
static float station_arc_sample(float elapsed,float span,float rate,float radial_ms,
                                float gate_time,int departing)
{
    float a,b,v,f=station_arc_progress(gate_time),d=span*f;
    station_arc_times(span,rate,radial_ms,gate_time,departing,&a,&b,&v);
    if(elapsed<=0) return 0;
    if(elapsed>=a+b) return span;
    if(elapsed<a) return station_arc_piece(elapsed/a,d,a,0,v);
    return d+station_arc_piece((elapsed-a)/b,span-d,b,v,0);
}
#endif
