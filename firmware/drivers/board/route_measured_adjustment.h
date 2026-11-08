#ifndef ROUTE_MEASURED_ADJUSTMENT_H
#define ROUTE_MEASURED_ADJUSTMENT_H
#include "route_path_profile.h"

/* 2026-11-07实测：tools/路线动作标定记录.csv，模式16的24项。
 * 数值为“理论跨度 - 实测位移幅值”，单位mm；不是比例，也不是导航点偏移。
 * 列顺序：前进右/左、后退右/左。左右指车头转向，倒车不交换列。
 * 匹配同速度、R150的完整单弯动作；仅额外允许下方明确列出的道路累计左移80mm几何。
 * 这是一次端点测量得到的一阶修正，不能据此证明中间轨迹或末航向准确。
 */
typedef struct {
    float incoming, outgoing;
    float correction[4][2];
} RouteMeasuredAction;
static const RouteMeasuredAction route_measured_actions[6]={
    {940,925,  {{25,-15},{5,-5},{10,15},{20,-30}}},
    {1340,925, {{25,-20},{25,-5},{15,5},{30,-10}}},
    {850,850,  {{15,-10},{-5,-5},{-15,30},{20,-20}}},
    {940,850,  {{15,-10},{0,-10},{-5,20},{20,-15}}},
    {850,1775, {{35,-5},{-25,25},{-15,15},{30,0}}},
    {940,1775, {{20,0},{20,10},{-5,10},{25,5}}}
};

/* 暂存侧x由350改270：相关道路直线累计增加80mm，沿用最近一次实测误差。
 * 原始标定跨度及CSV保持不变，不能把新几何伪称为已经实测。
 * 其他任意距离仍不匹配；这一几何迁移须在完整路线复测。 */
static const float route_temp_shifted_spans[6][2]={
    {940,925},{1340,925},{930,850},{940,930},{850,1855},{940,1855}
};
/* 原料任务点单独左移20mm；连接点不变。沿用对应动作误差，尚待实测。 */
static const float route_raw_shifted_spans[6][2]={
    {940,945},{1340,945},{930,850},{940,910},{850,1855},{940,1855}
};
/* 在无旧经验补偿的平滑路径上调用一次，在速度曲线生成之前修改两侧直线。
 * 同向节点可能把直线拆成多段，匹配必须累加整段而不能只看紧邻弯道的段。
 * 出库连接、多弯、非共线几何不使用这组测量。返回1..24便于日志核对，0未匹配。
 */
static unsigned route_measured_adjust(RoutePathProfile *path,int drive,float speed,int start_connector)
{
    unsigned i,corner=0,corners=0,group,column;
    float incoming=0,outgoing=0,extent,cross,entry,exit;
    RoutePathPart *c;
    if(start_connector || (drive!=1 && drive!=-1) || fabsf(speed-200.0f)>.01f)return 0;
    for(i=0;i<path->count;i++)if(path->parts[i].radius>0){corner=i;corners++;}
    if(corners!=1 || corner==0 || corner+1>=path->count)return 0;
    c=&path->parts[corner];
    if(!c->smooth || fabsf(c->radius-150.0f)>.01f)return 0;
    for(i=0;i<path->count;i++) {
        RoutePathPart *p=&path->parts[i];
        if(i==corner)continue;
        if(i<corner) {
            if(fabsf(p->ax-c->ax)>.0001f || fabsf(p->ay-c->ay)>.0001f)return 0;
            incoming+=p->length;
        } else {
            if(fabsf(p->ax-c->bx)>.0001f || fabsf(p->ay-c->by)>.0001f)return 0;
            outgoing+=p->length;
        }
    }
    extent=route_smooth_extent(c->radius);
    incoming+=extent;outgoing+=extent;
    cross=c->ax*c->by-c->ay*c->bx;
    column=(drive>0?0:2)+(cross>0?0:1);
    for(group=0;group<6;group++) {
        const RouteMeasuredAction *m=&route_measured_actions[group];
        int original=fabsf(incoming-m->incoming)<=.1f && fabsf(outgoing-m->outgoing)<=.1f;
        int shifted=fabsf(incoming-route_temp_shifted_spans[group][0])<=.1f &&
                    fabsf(outgoing-route_temp_shifted_spans[group][1])<=.1f;
        int raw_shifted=fabsf(incoming-route_raw_shifted_spans[group][0])<=.1f &&
                        fabsf(outgoing-route_raw_shifted_spans[group][1])<=.1f;
        if(!original && !shifted && !raw_shifted)continue;
        entry=m->correction[column][0];exit=m->correction[column][1];
        if(path->parts[corner-1].length+entry<=0 || path->parts[corner+1].length+exit<=0)return 0;
        path->parts[corner-1].length+=entry;
        path->parts[corner+1].length+=exit;
        path->length+=entry+exit;
        return group*4+column+1;
    }
    return 0;
}
#endif
