#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../app/raw_return_planner.h"

int main(void)
{
    RawReturnGeometry g={242.6227512f,0,115.74828255f,1.059669354f,283.5f,1,
        1,200,0,360,100,60,3,30,600,240,223.5f,110};
    RawReturnPlan p;
    unsigned phase,i,static_count=0;
    for(phase=60;phase<=300;phase+=120) {
        float a=phase*.0174532925199433f;
        float x=g.cx+100*cosf(a),y=100*sinf(a);
        float start_push=(hypotf(x,y)-g.base)/g.scale,start_yaw=g.zero+atan2f(y,x)*57.2957795131f;
        float previous_p=start_push,previous_y=start_yaw;
        assert(raw_return_fixed(start_push,start_yaw,55,155.2f,&g,&p));
        for(i=0;i<=10000;i++) {
            float push,yaw;
            raw_return_sample(&p,i/10000.f,&push,&yaw);
            if(i) {
                assert(fabsf(push-previous_p)*10000/p.seconds<601);
                assert(fabsf(yaw-previous_y)*10000/p.seconds<241);
            }
            if(yaw>=175.201f&&yaw<=223.499f)assert(push>=109.999f);
            previous_p=push;previous_y=yaw;
        }
        assert(fabsf(previous_p-55)<.001f&&fabsf(previous_y-155.2f)<.001f);
        /* 提速会重新分配节点进度；控制点和终点不变，逐点验证两轴速度。 */
        {
            RawReturnPlan fast;float pp=start_push,yy=start_yaw;
            g.yaw_rate=320;
            assert(raw_return_fixed(start_push,start_yaw,55,155.2f,&g,&fast));
            assert(fast.seconds<=p.seconds);
            printf("fixed phase %u: %.3fs -> %.3fs\n",phase,p.seconds,fast.seconds);
            for(i=0;i<=10000;i++) {
                float push,yaw;
                raw_return_sample(&fast,i/10000.f,&push,&yaw);

                if(i) {
                    assert(fabsf(push-pp)*10000/fast.seconds<601);
                    assert(fabsf(yaw-yy)*10000/fast.seconds<321);
                }
                pp=push;yy=yaw;
            }
            for(i=0;i<5;i++){assert(fast.q[i][0]==p.q[i][0]);assert(fast.q[i][1]==p.q[i][1]);}
            g.yaw_rate=240;
        }
        previous_p=start_push;previous_y=start_yaw;
        g.omega_deg_s=30;
        if(!raw_return_plan(start_push,start_yaw,55,155.2f,.5f,&g,&p)) {
            g.omega_deg_s=0;static_count++;
            assert(raw_return_plan(start_push,start_yaw,55,155.2f,0,&g,&p));
        }
        for(i=0;i<=10000;i++) {
            float push,yaw;
            raw_return_sample(&p,i/10000.f,&push,&yaw);
            assert(isfinite(push)&&isfinite(yaw));
            assert(push>=.999f&&push<=200.001f&&yaw>=0&&yaw<=360);
            if(yaw>=175.201f&&yaw<=223.499f)assert(push>=109.999f);
            if(i) {
                assert(fabsf(push-previous_p)*10000/p.seconds<601);
                assert(fabsf(yaw-previous_y)*10000/p.seconds<241);
            }
            previous_p=push;previous_y=yaw;
        }
        assert(fabsf(previous_p-55)<.001f&&fabsf(previous_y-155.2f)<.001f);
        /* 中间连接点回转仍有速度，而不是新一次启动。 */
        for(i=1;i<4;i++)assert(fabsf(p.m[i][1])>.01f);
        printf("phase %u: %.3fs, gap %.2f, %s\n",phase,p.seconds,p.gap,g.omega_deg_s?"dynamic":"static fallback");
    }
    assert(static_count>0);
    g.omega_deg_s=0;g.clearance=1000; /* 所有候选碰撞检查失败仍生成返回轨迹。 */
    assert(!raw_return_plan(25.4f,283.5f,55,155.2f,0,&g,&p));
    assert(raw_return_plan_warning(25.4f,283.5f,55,155.2f,&g,&p));
    assert(p.gap<0);
    {float push,yaw;raw_return_sample(&p,1,&push,&yaw);
     assert(fabsf(push-55)<.001f&&fabsf(yaw-155.2f)<.001f);}
    assert(!raw_return_plan_warning(201,283.5f,55,155.2f,&g,&p));
    g.clearance=60;
    g.omega_deg_s=NAN;
    assert(!raw_return_plan(25.4f,283.5f,55,155.2f,0,&g,&p));
    g.omega_deg_s=30;
    assert(!raw_return_plan(201,283.5f,55,155.2f,0,&g,&p));
    /* 最近实车日志姿态。静盘有可用路线；运动时按保守扫掠验收。 */
    {
        float measured[][2]={{131.71f,294.20f},{79.22f,287.60f},{77.90f,285.50f}};
        g.yaw_rate=320;g.omega_deg_s=0;
        for(i=0;i<3;i++) {
            assert(raw_return_avoid_neighbors(measured[i][0],measured[i][1],55,155.2f,.6f,&g,&p));
            assert(p.gap>0);
            printf("measured return %u: %.3fs, modeled margin %.1fmm\n",i,p.seconds,p.gap);
        }
        g.omega_deg_s=30;
        assert(raw_return_avoid_neighbors(25.4f,283.5f,55,155.2f,.6f,&g,&p));
        assert(!raw_return_avoid_neighbors(131.71f,294.20f,55,155.2f,.6f,&g,&p));
        assert(!raw_return_avoid_neighbors(79.22f,287.60f,55,155.2f,10.f,&g,&p));
    }
    puts("continuous return: limits, speed, tray corridor, fallback, invalid input passed");
    return 0;
}
