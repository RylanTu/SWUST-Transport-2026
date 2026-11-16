#ifndef RAW_RETURN_PLANNER_H
#define RAW_RETURN_PLANNER_H
#include <math.h>
#include <stdint.h>
#include "raw_carry_profile.h"

/* 抓取点→放料点的一条连续曲线。仅描述原料盘两块的平面圆包络，
 * 不把普通PWM角度估计当成角度回读，不声称车载料盘完整CAD已验收。
 * 参数由调用者传入：速度/尺寸不藏在算法里，便于实测后修正。 */
typedef struct {
    float cx,cy,base,scale,zero,sign;
    float push_min,push_max,yaw_min,yaw_max;
    float orbit,clearance,phase_error_deg,omega_deg_s;
    float push_rate,yaw_rate;
    float tray_guard_yaw,tray_bypass_push;
} RawReturnGeometry;
typedef struct { float q[7][2],m[7][2],knot[7],seconds,gap; unsigned count; } RawReturnPlan;

static int raw_return_geometry_valid(const RawReturnGeometry *g)
{
    const float values[]={g->cx,g->cy,g->base,g->scale,g->zero,g->sign,
        g->push_min,g->push_max,g->yaw_min,g->yaw_max,g->orbit,g->clearance,
        g->phase_error_deg,g->omega_deg_s,g->push_rate,g->yaw_rate,
        g->tray_guard_yaw,g->tray_bypass_push};
    unsigned i;
    for(i=0;i<sizeof(values)/sizeof(values[0]);i++) if(!isfinite(values[i])) return 0;
    return g->base>0 && g->scale>0 && g->orbit>0 && g->clearance>0 &&
        g->phase_error_deg>=0 && g->omega_deg_s>=0 && g->push_rate>0 && g->yaw_rate>0 &&
        g->push_min<g->push_max && g->yaw_min<g->yaw_max && (g->sign==1 || g->sign==-1);
}

/* 按两轴行程分配节点进度。短退出段不再占整程四分之一时间，
 * 长回转段也不必为赶同样的时间片抬高整程限速需求。 */
static void raw_return_knots(RawReturnPlan *p,const RawReturnGeometry *g)
{
    unsigned i;float total=0;
    p->knot[0]=0;
    for(i=1;i<p->count;i++) {
        total+=fmaxf(.04f,fmaxf(fabsf(p->q[i][0]-p->q[i-1][0])/g->push_rate,
                               fabsf(p->q[i][1]-p->q[i-1][1])/g->yaw_rate));
        p->knot[i]=total;
    }
    for(i=1;i<p->count;i++) p->knot[i]/=total;
}

static void raw_return_xy(const RawReturnGeometry *g,float p,float y,float *x,float *z)
{
    float a=(y-g->zero)*g->sign*.0174532925199433f;
    float r=g->base+p*g->scale;
    *x=r*cosf(a);*z=r*sinf(a);
}
/* 单调五次Hermite连接（位置、速度、加速度连续）：控制点是经过点但不是停靠点。前推在外绕段保持，
 * 回转穿过连接点仍有速度；只有整条轨迹的首尾使用缓起停。 */
static void raw_return_tangents(RawReturnPlan *p)
{
    unsigned a,i;
    for(a=0;a<2;a++) {
        p->m[0][a]=(p->q[1][a]-p->q[0][a])/(p->knot[1]-p->knot[0]);
        p->m[p->count-1][a]=(p->q[p->count-1][a]-p->q[p->count-2][a])/(p->knot[p->count-1]-p->knot[p->count-2]);
        for(i=1;i+1<p->count;i++) {
            float left=(p->q[i][a]-p->q[i-1][a])/(p->knot[i]-p->knot[i-1]);
            float right=(p->q[i+1][a]-p->q[i][a])/(p->knot[i+1]-p->knot[i]);
            p->m[i][a]=left*right<=0 ? 0 : 2*left*right/(left+right);
            /* 五次曲线导数的Bezier控制值保持同号，避免连接处过冲。 */
            if(left*right>0) p->m[i][a]=copysignf(fminf(fabsf(p->m[i][a]),
                1.25f*fminf(fabsf(left),fabsf(right))),left);
        }
    }
}
static float raw_return_axis(const RawReturnPlan *p,float s,unsigned axis,float *derivative)
{
    float u,A,B,C,h,m0,m1;unsigned k;
    if(s<0)s=0;
    if(s>1)s=1;
    for(k=0;k+2<p->count && s>=p->knot[k+1];k++) {}
    h=p->knot[k+1]-p->knot[k];u=(s-p->knot[k])/h;
    m0=p->m[k][axis]*h;m1=p->m[k+1][axis]*h;
    A=6*(p->q[k+1][axis]-p->q[k][axis])-3*m0-3*m1;
    B=-15*(p->q[k+1][axis]-p->q[k][axis])+8*m0+7*m1;
    C=10*(p->q[k+1][axis]-p->q[k][axis])-6*m0-4*m1;
    *derivative=(5*A*u*u*u*u+4*B*u*u*u+3*C*u*u+m0)/h;
    return (((A*u+B)*u+C)*u*u+m0)*u+p->q[k][axis];
}
/* 首尾各15%的余弦速度斜坡，中段匀速推进。与整程五次缓动相比，
 * 不把大半路程花在慢速起步；位置/速度/加速度在斜坡连接处连续。 */
static float raw_return_progress(float t,float *speed)
{
    const float ramp=.15f,pi=3.14159265359f;
    float u=t;
    if(t<=0) {*speed=0;return 0;}
    if(t>=1) {*speed=0;return 1;}
    if(t>1-ramp) u=1-t;
    if(u<ramp) {
        float s=(u-ramp/pi*sinf(pi*u/ramp))/(2*(1-ramp));
        *speed=(1-cosf(pi*u/ramp))/(2*(1-ramp));
        return t>1-ramp ? 1-s:s;
    }
    *speed=1/(1-ramp);return (t-ramp*.5f)/(1-ramp);
}
static void raw_return_sample(const RawReturnPlan *p,float t,float *push,float *yaw)
{
    float derivative,s=raw_return_progress(t,&derivative);
    *push=raw_return_axis(p,s,0,&derivative);
    *yaw=raw_return_axis(p,s,1,&derivative);
}
static float raw_return_rate_bound(const RawReturnPlan *p,unsigned axis)
{
    float peak=0,second=0,first=0;unsigned i;
    for(i=0;i+1<p->count;i++) {
        float delta=p->q[i+1][axis]-p->q[i][axis];
        float h=p->knot[i+1]-p->knot[i];
        float m0=p->m[i][axis]*h,m1=p->m[i+1][axis]*h;
        float C=10*delta-6*m0-4*m1,B=-15*delta+8*m0+7*m1;
        second=fmaxf(second,fmaxf(fabsf(2*C),fabsf(4*C+4*B))/(h*h));
        first=fmaxf(first,fmaxf(fabsf(m0),fmaxf(fabsf(m1),fabsf(5*delta-2*m0-2*m1)))/h);
    }
    for(i=0;i<=256;i++) {
        float u=i/256.f,derivative,speed,s;
        s=raw_return_progress(u,&speed);
        (void)raw_return_axis(p,s,axis,&derivative);
        peak=fmaxf(peak,fabsf(derivative*speed));
    }
    /* |s'|<=1/.85，|s''|<=pi/(2*.15*.85)，补足采样点之间的峰值。 */
    return peak+(second/(.85f*.85f)+first*12.319972f)/512.f;
}
/* 固定回车通道：只绑定起点并计算两轴所需时长，不搜索候选、不采样障碍。
 * 先随回转收至外绕半径以内，再接入车载盘外绕通道，最后20度收至落点。
 * 中间节点共用连续时间进度，不作为独立运动指令或停靠点。 */
static int raw_return_fixed(float push,float yaw,float drop_push,float drop_yaw,
                            const RawReturnGeometry *g,RawReturnPlan *out)
{
    unsigned i;
    if(!raw_return_geometry_valid(g)||!isfinite(push)||!isfinite(yaw)||!isfinite(drop_push)||!isfinite(drop_yaw)||
       !isfinite(g->push_rate)||!isfinite(g->yaw_rate)||
       g->push_rate<=0||g->yaw_rate<=0||yaw<=g->tray_guard_yaw||
       g->tray_guard_yaw<=drop_yaw+20) return 0;
    out->count=5;
    out->q[0][0]=push;out->q[0][1]=yaw;
    out->q[1][0]=fminf(push,g->tray_bypass_push);
    out->q[1][1]=yaw-fminf(30,(yaw-g->tray_guard_yaw)*.5f);
    out->q[2][0]=g->tray_bypass_push;out->q[2][1]=g->tray_guard_yaw;
    out->q[3][0]=g->tray_bypass_push;out->q[3][1]=drop_yaw+20;
    out->q[4][0]=drop_push;out->q[4][1]=drop_yaw;
    for(i=0;i<out->count;i++) {
        if(!isfinite(out->q[i][0])||!isfinite(out->q[i][1])||
           out->q[i][0]<g->push_min||out->q[i][0]>g->push_max||
           out->q[i][1]<g->yaw_min||out->q[i][1]>g->yaw_max) return 0;
    }
    raw_return_knots(out,g);raw_return_tangents(out);
    out->seconds=fmaxf(.2f,fmaxf(raw_return_rate_bound(out,0)/g->push_rate,
                               raw_return_rate_bound(out,1)/g->yaw_rate));
    out->gap=NAN; /* 固定通道没有进行本次碰撞验算，日志不得伪造间隙。 */
    return 1;
}

static float raw_return_arc_distance(float x,float y,float phase,float elapsed,const RawReturnGeometry *g)
{
    float dx=x-g->cx,dy=y-g->cy,r=sqrtf(dx*dx+dy*dy);
    float span=g->omega_deg_s*.0174532925199433f*elapsed;
    float half=span*.5f+g->phase_error_deg*.0174532925199433f;
    float angle=atan2f(dy,dx)-(phase-span*.5f);
    angle=fmodf(angle+3.14159265359f,6.28318530718f);
    if(angle<0) angle+=6.28318530718f;
    angle-=3.14159265359f;
    angle=fmaxf(0,fabsf(angle)-half);
    return sqrtf(fmaxf(0,r*r+g->orbit*g->orbit-2*r*g->orbit*cosf(angle)));
}
static int raw_return_candidate_mask(RawReturnPlan *p,const RawReturnGeometry *g,
                                float phase,float elapsed,float best_seconds,int warning_only,unsigned mask)
{
    float vp,vy,rmax=0,allowance,gap=1e9f,push_travel=0,yaw_travel=0;
    unsigned i,n;
    if(p->count<2 || p->count>7 || !raw_return_geometry_valid(g) ||
       !isfinite(phase) || !isfinite(elapsed) || elapsed<0 || mask>3) return 0;
    for(i=0;i<p->count;i++) {
        if(!isfinite(p->q[i][0]) || !isfinite(p->q[i][1]) ||
           p->q[i][0]<g->push_min || p->q[i][0]>g->push_max ||
           p->q[i][1]<g->yaw_min || p->q[i][1]>g->yaw_max) return 0;
        rmax=fmaxf(rmax,g->base+g->scale*p->q[i][0]);
        if(i) {
            push_travel+=fabsf(p->q[i][0]-p->q[i-1][0]);
            yaw_travel+=fabsf(p->q[i][1]-p->q[i-1][1]);
        }
    }
    /* 即使全程满速也不可能更快的候选，直接跳过昂贵的曲线/碰撞采样。 */
    if(fmaxf(push_travel/g->push_rate,yaw_travel/g->yaw_rate)>best_seconds+.0001f) return 0;
    raw_return_knots(p,g);raw_return_tangents(p);
    vp=raw_return_rate_bound(p,0);vy=raw_return_rate_bound(p,1);
    p->seconds=fmaxf(.2f,fmaxf(vp/g->push_rate,vy/g->yaw_rate));
    if(p->seconds>best_seconds+.0001f) return 0;
    n=(unsigned)ceilf(p->seconds/.01f);
    allowance=(g->scale*vp/p->seconds+rmax*vy/p->seconds*.0174532925199433f+
               g->orbit*g->omega_deg_s*.0174532925199433f)*p->seconds/n*.5f;
    for(i=0;i<=n;i++) {
        float push,yaw,x,y,d;
        raw_return_sample(p,i/(float)n,&push,&yaw);
        /* 保留已在使用的车载盘外绕区，不为原料盘优化删掉车上避让。
         * 最后20度才允许收至放料点；这仍不是完整车载物块CAD验收。 */
        if(yaw>=p->q[p->count-1][1]+20 && yaw<=g->tray_guard_yaw && push<g->tray_bypass_push) return 0;
        raw_return_xy(g,push,yaw,&x,&y);
        d=1e9f;
        if(mask&1U) d=fminf(d,raw_return_arc_distance(x,y,phase+2.09439510239f,elapsed+p->seconds*i/n,g));
        if(mask&2U) d=fminf(d,raw_return_arc_distance(x,y,phase-2.09439510239f,elapsed+p->seconds*i/n,g));
        gap=fminf(gap,d-g->clearance-allowance);
        if(gap<=0 && !warning_only) return 0;
    }
    p->gap=mask ? gap:NAN;return 1;
}
static int raw_return_candidate(RawReturnPlan *p,const RawReturnGeometry *g,
                                float phase,float elapsed,float best_seconds,int warning_only)
{
    return raw_return_candidate_mask(p,g,phase,elapsed,best_seconds,warning_only,3U);
}

/* 不要求额外视觉。剩一块但不知是哪侧时仍检查两侧的并集；
 * 只有批次内前两块已完成放料，第三块抓取完成后才允许清空障碍。
 * 两侧退出、保持半径、先伸后收是真正不同的候选，不是失败后原路重试。 */
/* 盘心坐标中，靠车槽在 -X，另外两槽同 X、分居左右。
 * 实抓位置仅用于判定取走的是哪个槽，其余障碍固定在名义停位。 */
static float raw_return_stopped_phase(float measured)
{
    const float near_phase=3.14159265359f;
    const float slot_pitch=2.09439510239f;
    return near_phase+roundf((measured-near_phase)/slot_pitch)*slot_pitch;
}

/* 盘心和回车侧两槽之间的空隙均使用盘心坐标，再换算为滑台与舵机指令。 */
static void raw_return_waypoint(const RawReturnGeometry *g,float x,float y,float q[2])
{
    q[0]=(hypotf(x,y)-g->base)/g->scale;
    q[1]=g->zero+atan2f(y,x)*57.2957795131f/g->sign;
}

/* 三停位固定回车通道，几何检查在主机测试中完成。 */
static int raw_return_fixed_slot(float push,float yaw,float drop_push,float drop_yaw,
                                 const RawReturnGeometry *g,RawReturnPlan *out,unsigned *slot)
{
    float x,y,phase;
    unsigned i;
    if(!raw_return_geometry_valid(g) || !isfinite(push) || !isfinite(yaw) ||
       !isfinite(drop_push) || !isfinite(drop_yaw)) return 0;
    if(push<g->push_min-0.1f || push>g->push_max+0.1f) return 0;
    push=fminf(g->push_max,fmaxf(g->push_min,push));
    raw_return_xy(g,push,yaw,&x,&y);
    if(hypotf(x-g->cx,y-g->cy)<1) return 0;
    phase=raw_return_stopped_phase(atan2f(y-g->cy,x-g->cx));
    *slot=cosf(phase)<0 ? 0U:(sinf(phase)>0 ? 1U:2U);
    /* 离线确定的蓝线通道：出口为盘心-130度、轨道半径1.5倍。
     * 远侧1号先经过盘心；0/2号直接接出口。节点共用连续曲线，途中不停。
     * 运行时只绑定实际起点和计算限速时长，不作碰撞筛选、不切换旧路线。
     * 这是理想停位附近的固定路径，不是现场实时避碰。 */
    out->count=*slot==1 ? 4U:3U;
    out->q[0][0]=push;out->q[0][1]=yaw;
    if(*slot==1) raw_return_waypoint(g,g->cx,g->cy,out->q[1]);
    raw_return_waypoint(g,g->cx-.642787610f*1.5f*g->orbit,
                         g->cy-.766044443f*g->sign*1.5f*g->orbit,
                         out->q[out->count-2]);
    out->q[out->count-1][0]=drop_push;
    out->q[out->count-1][1]=drop_yaw;
    for(i=0;i<out->count;i++) {
        if(!isfinite(out->q[i][0]) || !isfinite(out->q[i][1]) ||
           out->q[i][0]<g->push_min || out->q[i][0]>g->push_max ||
           out->q[i][1]<g->yaw_min || out->q[i][1]>g->yaw_max) return 0;
    }
    raw_return_knots(out,g);raw_return_tangents(out);
    out->seconds=fmaxf(.2f,fmaxf(raw_return_rate_bound(out,0)/g->push_rate,
                               raw_return_rate_bound(out,1)/g->yaw_rate));
    out->gap=NAN; /* 运行时没有测量现场间隙，不能填成有效净空。 */
    return 1;
}

static int raw_return_fast(float push,float yaw,float drop_push,float drop_yaw,float elapsed,
                           unsigned remaining,const RawReturnGeometry *g,RawReturnPlan *out)
{
    RawReturnPlan candidate,seed={0};
    float x,y,phase,best=1e9f;
    const float offsets[5]={-30,-15,0,15,30};
    float radii[3]={g->push_min,g->tray_bypass_push,g->push_max};
    unsigned a,b,mask=remaining ? 3U:0U;
    if(remaining>2 || !isfinite(elapsed) || elapsed<0 ||
       !isfinite(g->omega_deg_s) || g->omega_deg_s<0 ||
       !raw_return_fixed(push,yaw,drop_push,drop_yaw,g,&seed)) return 0;
    raw_return_xy(g,push,yaw,&x,&y);
    if(hypotf(x-g->cx,y-g->cy)<1) return 0;
    phase=raw_return_stopped_phase(atan2f(y-g->cy,x-g->cx));
    candidate=seed;
    if(raw_return_candidate_mask(&candidate,g,phase,elapsed,best,0,mask)) {
        *out=candidate;best=candidate.seconds;
    }
    for(a=0;a<5;a++) for(b=0;b<3;b++) {
        candidate=seed;
        candidate.q[1][0]=radii[b];candidate.q[1][1]=yaw+offsets[a];
        if(candidate.q[1][1]<=g->tray_guard_yaw) continue;
        if(raw_return_candidate_mask(&candidate,g,phase,elapsed,best,0,mask)) {
            *out=candidate;best=candidate.seconds;
        }
    }
    /* 远侧的斜向快速回收通道；只用三个离散半径，不作实时网格搜索。 */
    for(a=0;a<3;a++) {
        candidate=seed;
        candidate.q[1][0]=40.f+20.f*a;candidate.q[1][1]=yaw-40.f;
        if(candidate.q[1][1]<=g->tray_guard_yaw) continue;
        if(raw_return_candidate_mask(&candidate,g,phase,elapsed,best,0,mask)) {
            *out=candidate;best=candidate.seconds;
        }
    }
    /* 转盘上侧抓取时，立即收回会切进近侧物块；伸到最大行程又绕得过远。
     * 补充中间半径的“略伸出并回转→收回”通道，不改变最终放料位置。
     * 最后一条多绕一点，覆盖相邻相位的过渡缝隙；主控只检查四条候选。 */
    for(a=0;a<4;a++) {
        const float turn[4]={10.f,16.f,30.f,60.f};
        candidate=seed;
        candidate.q[1][0]=a==3 ? 150.f:145.f;candidate.q[1][1]=yaw-turn[a];
        if(candidate.q[1][1]<=g->tray_guard_yaw) continue;
        if(raw_return_candidate_mask(&candidate,g,phase,elapsed,best,0,mask)) {
            *out=candidate;best=candidate.seconds;
        }
    }
    /* 远侧抓取不能直接穿过盘面收回。先沿抓取半径向两侧退出，
     * 再在侧面收小半径，绕到车侧后接入原有车载盘通道。 */
    for(a=0;a<6;a++) {
        float side=(a<3 ? 1.f:-1.f)*(30.f+15.f*(a%3));
        candidate=seed;candidate.count=7;
        candidate.q[1][0]=push;candidate.q[1][1]=yaw+side;
        candidate.q[2][0]=g->push_min;candidate.q[2][1]=yaw+side;
        candidate.q[3][0]=g->push_min;candidate.q[3][1]=g->tray_guard_yaw+20;
        candidate.q[4][0]=g->tray_bypass_push;candidate.q[4][1]=g->tray_guard_yaw;
        candidate.q[5][0]=g->tray_bypass_push;candidate.q[5][1]=drop_yaw+20;
        candidate.q[6][0]=drop_push;candidate.q[6][1]=drop_yaw;
        if(raw_return_candidate_mask(&candidate,g,phase,elapsed,best,0,mask)) {
            *out=candidate;best=candidate.seconds;
        }
    }
    return best<1e8f;
}
/* 从实抓位置反推盘相位，另外两个物块只可能在±120度及其顺时针扫掠区。
 * 固定候选优先；若不通，依次试小角度绕行及三条直线撤离，不做网格搜索。 */
static int raw_return_avoid_neighbors(float push,float yaw,float drop_push,float drop_yaw,
                                      float elapsed,const RawReturnGeometry *g,RawReturnPlan *out)
{
    RawReturnPlan candidate;
    float x,y,phase;
    float escape_pushes[3]={g->push_min,55.0f,g->tray_bypass_push};
    unsigned i;
    if(!raw_return_fixed(push,yaw,drop_push,drop_yaw,g,&candidate)) return 0;
    raw_return_xy(g,push,yaw,&x,&y);
    if(hypotf(x-g->cx,y-g->cy)<1.0f) return 0;
    phase=atan2f(y-g->cy,x-g->cx);
    if(raw_return_candidate(&candidate,g,phase,elapsed,1e9f,0)) {
        *out=candidate;
        return 1;
    }
    candidate.q[1][0]=fminf(80.f,g->tray_bypass_push);
    candidate.q[1][1]=yaw-fminf(15.f,(yaw-g->tray_guard_yaw)*.5f);
    if(raw_return_candidate(&candidate,g,phase,elapsed,1e9f,0)) {
        *out=candidate;
        return 1;
    }
    for(i=0;i<3;i++) {
        /* 第一段先沿抓取方位伸缩，再转向车载盘外绕区。 */
        candidate.q[1][0]=escape_pushes[i];
        candidate.q[1][1]=yaw;
        if(raw_return_candidate(&candidate,g,phase,elapsed,1e9f,0)) {
            *out=candidate;
            return 1;
        }
    }
    return 0;
}

static int raw_return_plan_mode(float push,float yaw,float drop_push,float drop_yaw,
                           float elapsed,const RawReturnGeometry *g,RawReturnPlan *out,int warning_only)
{
    RawReturnPlan q;
    float x,y,phase,best=1e9f,best_cost=1e9f,best_gap=-1e9f;
    float pushes[9]={g->push_min,55,80,100,110,125,150,push,g->push_max};
    float values[]={g->cx,g->cy,g->base,g->scale,g->zero,g->sign,g->push_min,g->push_max,
        g->yaw_min,g->yaw_max,g->orbit,g->clearance,g->phase_error_deg,g->omega_deg_s,g->push_rate,g->yaw_rate,
        g->tray_guard_yaw,g->tray_bypass_push};
    unsigned a,b;
    for(a=0;a<sizeof(values)/sizeof(values[0]);a++) if(!isfinite(values[a])) return 0;
    if(!isfinite(elapsed)||elapsed<0||g->scale<=0||g->push_rate<=0||g->yaw_rate<=0||
       g->orbit<=0||g->clearance<=0||g->omega_deg_s<0||g->phase_error_deg<0||
       g->base<=0||g->push_min>=g->push_max||g->yaw_min>=g->yaw_max||
       (g->sign!=1 && g->sign!=-1)) return 0;
    raw_return_xy(g,push,yaw,&x,&y);
    /* 实际夹取点确定方位，不用0/1/2槽替代。径向误差只由上层留档，
     * 不因实测与名义轨道相差几毫米阻断回车；实际关节目标仍不得裁剪。 */
    if(!isfinite(x)||!isfinite(y)||hypotf(x-g->cx,y-g->cy)<1) return 0;
    phase=atan2f(y-g->cy,x-g->cx);
    q.count=5;
    q.q[0][0]=push;q.q[0][1]=yaw;
    q.q[2][0]=g->tray_bypass_push;q.q[2][1]=g->tray_guard_yaw;
    q.q[3][0]=g->tray_bypass_push;q.q[3][1]=drop_yaw+20;
    q.q[4][0]=drop_push;q.q[4][1]=drop_yaw;
    for(a=0;a<5;a++) for(b=0;b<9;b++) {
        q.q[1][0]=pushes[b];q.q[1][1]=yaw-30+15*a;
        if(q.q[1][1]<=g->tray_guard_yaw)continue;
        if(raw_return_candidate(&q,g,phase,elapsed,warning_only?1e9f:best,warning_only)) {
            unsigned i;float cost=0;
            for(i=0;i+1<q.count;i++)cost+=fabsf(q.q[i+1][0]-q.q[i][0]);
            /* 告警模式优先最大化最差间隙；负间隙不能冒充验收通过。 */
            if((warning_only && q.gap>best_gap+.0001f) ||
               ((!warning_only || fabsf(q.gap-best_gap)<=.0001f) &&
                (q.seconds<best-.0001f || (fabsf(q.seconds-best)<=.0001f && cost<best_cost)))) {
                *out=q;best=q.seconds;best_cost=cost;best_gap=q.gap;
            }
        }
    }
    return best<1e8f;
}
static int raw_return_plan(float push,float yaw,float drop_push,float drop_yaw,
                           float elapsed,const RawReturnGeometry *g,RawReturnPlan *out)
{
    return raw_return_plan_mode(push,yaw,drop_push,drop_yaw,elapsed,g,out,0);
}
/* 碰撞检查仅留档：静态检查失败也选间隙最大的回车路径。
 * 不放开机械行程、速度、非有限数和车载外绕约束。 */
static int raw_return_plan_warning(float push,float yaw,float drop_push,float drop_yaw,
                                 const RawReturnGeometry *g,RawReturnPlan *out)
{
    if(raw_return_plan(push,yaw,drop_push,drop_yaw,0,g,out)) return 1;
    return raw_return_plan_mode(push,yaw,drop_push,drop_yaw,0,g,out,1);
}
#endif
