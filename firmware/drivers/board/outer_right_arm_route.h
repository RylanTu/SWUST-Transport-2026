#ifndef OUTER_RIGHT_ARM_ROUTE_H
#define OUTER_RIGHT_ARM_ROUTE_H

#include <stdint.h>

/* 起点2无障碍省赛混合路线。两次原料→粗加工经N5中心点直穿；其余路段沿外圈行驶。
 * 粗加工→暂存、暂存→原料使用倒车，保证到站时右侧机械臂朝向工位。 */
static const uint8_t nav_outer_zone2_count[NAV_LEG_COUNT]={2,3,3,3,3,3,3,4};
static const uint8_t nav_outer_zone2_nodes[NAV_LEG_COUNT][5]={
    {8,5,0,0,0},       /* 起点2侧→扫码 */
    {5,2,1,0,0},       /* 扫码→原料 */
    {1,4,7,0,0},       /* 原料→粗加工：N2→N5→N8中心直线 */
    {7,6,3,0,0},       /* 粗加工→暂存：N8→道路14→N7→道路19→N4，全程倒车 */
    {3,0,1,0,0},       /* 暂存→原料：沿左上外圈倒车 */
    {1,4,7,0,0},       /* 原料→粗加工：N2→N5→N8中心直线 */
    {7,6,3,0,0},       /* 粗加工→暂存：N8→道路14→N7→道路19→N4，全程倒车 */
    {3,6,7,8,0}        /* 暂存→起点2侧：下侧外圈 */
};

static uint8_t nav_outer_right_arm_active(uint8_t zone,uint32_t mask)
{
    return NAV_OUTER_RIGHT_ARM_ROUTE_ENABLED && (zone==1 || zone==2) && mask==0;
}

#endif
