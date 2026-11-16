/* 纯主机回放：静盘模型、不同剩余数量、全程限速与节点连续性。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../app/raw_return_planner.h"

static void verify(const RawReturnPlan *p,const RawReturnGeometry *g,unsigned remaining)
{
    float x,y,phase,previous_p=p->q[0][0],previous_y=p->q[0][1];
    unsigned i,j;
    raw_return_xy(g,previous_p,previous_y,&x,&y);
    phase=atan2f(y-g->cy,x-g->cx);
    /* 理想停位是 -X 近侧和 +X 的两个并列点。验证使用名义障碍坐标。 */
    {
        const float stops[3]={-1.0471975512f,1.0471975512f,3.14159265359f};
        unsigned nearest=0;
        for(i=1;i<3;i++)
            if(cosf(phase-stops[i])>cosf(phase-stops[nearest])) nearest=i;
        phase=stops[nearest];
    }
    for(i=0;i<=10000;i++) {
        float push,yaw;
        raw_return_sample(p,i/10000.f,&push,&yaw);
        assert(isfinite(push)&&isfinite(yaw));
        assert(push>=g->push_min-.001f && push<=g->push_max+.001f);
        assert(yaw>=g->yaw_min-.001f && yaw<=g->yaw_max+.001f);
        if(i) {
            assert(fabsf(push-previous_p)*10000/p->seconds<=g->push_rate+1);
            assert(fabsf(yaw-previous_y)*10000/p->seconds<=g->yaw_rate+1);
        }
        if(yaw>175.201f && yaw<223.499f) assert(push>=g->tray_bypass_push-.001f);
        raw_return_xy(g,push,yaw,&x,&y);
        /* 独立枚举静止障碍相位±3度，验证不只检查最终点。 */
        if(remaining) for(j=0;j<14;j++) {
            float a=phase+(j<7 ? 2.09439510239f:-2.09439510239f)+
                ((int)(j%7)-3)*.0174532925199433f;
            assert(hypotf(x-g->cx-g->orbit*cosf(a),y-g->cy-g->orbit*sinf(a))>g->clearance);
        }
        previous_p=push;previous_y=yaw;
    }
    assert(fabsf(previous_p-55)<.001f && fabsf(previous_y-155.2f)<.001f);
    for(i=1;i+1<p->count;i++) for(j=0;j<2;j++) {
        float left,right,dl,dr;
        left=raw_return_axis(p,p->knot[i]-1e-6f,j,&dl);
        right=raw_return_axis(p,p->knot[i]+1e-6f,j,&dr);
        assert(fabsf(left-right)<.01f && fabsf(dl-dr)<.1f);
    }
    if(isfinite(p->gap)) {
        /* 短路线的中间路点不能让两轴同时停住。 */
        for(i=1;i+1<p->count;i++)
            assert(fabsf(p->m[i][0])+fabsf(p->m[i][1])>.001f);
    }
    {float v;
     assert(raw_return_progress(0,&v)==0 && v==0);
     assert(raw_return_progress(1,&v)==1 && v==0);}
}

int main(void)
{
    RawReturnGeometry g={242.6227512f,0,115.74828255f,1.059669354f,283.5f,1,
        1,200,0,360,100,60,3,0,600,400,223.5f,55};
    const float poses[][2]={{35.89f,275.9f},{198.83f,294.4f},{131.71f,294.2f},
        {79.22f,287.6f},{77.9f,285.5f},{25.4f,283.5f}};
    RawReturnPlan p={0},other={0};
    unsigned i,n,slot,reachable=0,accepted=0,shortcuts[3]={0};
    assert(fabsf(raw_return_stopped_phase(1.02f)-1.0471975512f)<.0001f);
    assert(fabsf(raw_return_stopped_phase(-1.08f)+1.0471975512f)<.0001f);
    assert(fabsf(raw_return_stopped_phase(-3.12f)+3.14159265359f)<.0001f);
    assert(fabsf(raw_return_stopped_phase(1.2f)-1.0471975512f)<.0001f);
    /* 三个名义槽及附近抓取起点，外加实车报停的精确坐标。 */
    g.cx-=10.f; /* 停车点北移，基座到盘心近10mm。 */
    for(i=0;i<3;i++) {
        const float phases[3]={180.f,60.f,-60.f};
        int offset,radius;
        for(offset=-10;offset<=10;offset+=5) for(radius=90;radius<=110;radius+=5) {
            float a=(phases[i]+offset)*.0174532925199433f;
            float x=g.cx+radius*cosf(a),y=g.cy+radius*sinf(a);
            float push=(hypotf(x,y)-g.base)/g.scale,yaw=g.zero+atan2f(y,x)*57.2957795131f;
            assert(raw_return_fixed_slot(push,yaw,55,155.2f,&g,&p,&slot));
            assert(slot==i);
            assert(!isfinite(p.gap));
            assert(p.count==(slot==1?4U:3U)); ++shortcuts[i];
            verify(&p,&g,2);
        }
    }
    printf("fixed blue routes by slot: %u/%u/%u of 25 each\n",shortcuts[0],shortcuts[1],shortcuts[2]);
    assert(shortcuts[0]==25 && shortcuts[1]==25 && shortcuts[2]==25);
    g.cx+=10.f;
    for(i=0;i<6;i++) {
        assert(raw_return_fixed_slot(poses[i][0],poses[i][1],55,155.2f,&g,&p,&slot));
        g.omega_deg_s=.01f; /* 禁用静盘捷径，获得原固定路线的时长。 */
        assert(raw_return_fixed_slot(poses[i][0],poses[i][1],55,155.2f,&g,&other,&slot));
        g.omega_deg_s=0.f;
        assert(p.seconds<=other.seconds);
        printf("fixed pose %u: %.0f -> %.0f ms\n",i,other.seconds*1000,p.seconds*1000);
    }
    assert(raw_return_fixed_slot(199.53f,303.30f,55,155.2f,&g,&p,&slot));
    assert(raw_return_fixed_slot(0.97f,289.90f,55,155.2f,&g,&p,&slot));
    assert(p.q[0][0]==g.push_min && slot==0);
    assert(raw_return_fixed_slot(0.999f,282.30f,55,155.2f,&g,&p,&slot));
    assert(p.q[0][0]==g.push_min && slot==0);
    assert(raw_return_fixed_slot(200.03f,303.30f,55,155.2f,&g,&p,&slot));
    assert(p.q[0][0]==g.push_max);
    assert(!raw_return_fixed_slot(0.8f,282.30f,55,155.2f,&g,&p,&slot));
    assert(!raw_return_fixed_slot(200.2f,303.30f,55,155.2f,&g,&p,&slot));
    assert(raw_return_fixed_slot(199.53f,303.30f,55,155.2f,&g,&p,&slot));
    assert(slot==1);
    verify(&p,&g,1);
    /* 当前运行使用固定三停位：400度/秒已在上方逐段验证。
     * 旧任意相位搜索器保持其原验证速度，不将其扩展为400度/秒保证。 */
    puts("PASS: fixed three-stop paths at 400 deg/s");
    g.yaw_rate=320.f;
    g.tray_bypass_push=110.f; /* 旧任意相位规划器原配置。 */
    for(i=0;i<6;i++) for(n=0;n<3;n++) {
        assert(raw_return_fast(poses[i][0],poses[i][1],55,155.2f,.6f,n,&g,&p));
        verify(&p,&g,n);
        assert(n ? p.gap>0:isnan(p.gap));
        assert(raw_return_fast(poses[i][0],poses[i][1],55,155.2f,10.f,n,&g,&other));
        assert(p.seconds==other.seconds); /* 静盘模型不因旧时间戳改变规划。 */
        printf("pose %u left %u: %.3fs margin %.2f\n",i,n,p.seconds,p.gap);
    }
    /* 不同颜色排列不能凭数量删掉其中一侧，第一和第二次采用相同包络。 */
    assert(raw_return_fast(198.83f,294.4f,55,155.2f,0,1,&g,&p));
    assert(raw_return_fast(198.83f,294.4f,55,155.2f,0,2,&g,&other));
    assert(p.seconds==other.seconds && p.gap==other.gap);
    assert(!raw_return_fast(201,294.4f,55,155.2f,0,1,&g,&p));
    assert(!raw_return_fast(150,294.4f,55,155.2f,0,3,&g,&p));
    g.cx=NAN;assert(!raw_return_fast(150,294.4f,55,155.2f,0,1,&g,&p));g.cx=242.6227512f;
    g.omega_deg_s=30;
    assert(!raw_return_fast(198.83f,294.4f,55,155.2f,.6f,1,&g,&p));
    g.omega_deg_s=0;
    /* 加密到0.25度；原5度扫描会漏掉105.75～107.75度的过渡缺口。
     * 不只打印覆盖率：任何可达起点无候选都必须使回归失败。 */
    for(i=0;i<1440;i++) {
        float angle=i*.25f*.0174532925199433f;
        float x=g.cx+g.orbit*cosf(angle),y=g.orbit*sinf(angle);
        float push=(hypotf(x,y)-g.base)/g.scale,yaw=g.zero+atan2f(y,x)*57.2957795131f;
        if(push<g.push_min || push>g.push_max) continue;
        reachable++;
        assert(raw_return_fast(push,yaw,55,155.2f,0,2,&g,&p));
        accepted++;verify(&p,&g,2);
    }
    assert(reachable==1141 && accepted==reachable);
    printf("static phase sweep: %u / %u reachable poses found candidates (not a hardware success rate)\n",accepted,reachable);
    puts("PASS: static return, remaining count, dense clearance/speed, continuity, invalid inputs");
    return 0;
}
