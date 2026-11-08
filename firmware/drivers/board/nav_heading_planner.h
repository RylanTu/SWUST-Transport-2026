#ifndef NAV_HEADING_PLANNER_H
#define NAV_HEADING_PLANNER_H
#include "route_feed_profile.h"
#include <string.h>

/* 九节点路线规划：枚举不重复经过节点的路径，再选择前进/倒退连续段。
 * 搜索边界与执行器的九点缓冲区一致；这里的最优仅限可执行候选和当前代价模型。
 * 临时数组采用静态存储以节省栈，因此规划器不可重入，不得从中断并发调用。
 * 距离单位 mm、车头航向单位度、时间代价单位 ms。 */
typedef struct
{
    uint8_t facing, reverse, turns_before, turns_after; /* 是否采用优化方案、首段倒退、转向次数 */
    float before_ms, after_ms; /* 原路线与候选路线的预计耗时，不是实测比赛成绩 */
    uint8_t chunks, ends[8], reverses[8]; /* 连续段数量、各段终点下标、各段倒退标志 */
} NavHeadingChoice;
static NavHeadingChoice nav_heading_choice[NAV_LEG_COUNT];
static RoutePathProfile nav_plan_path;
static RouteFeedProfile nav_plan_feed;
static RoutePathPoint nav_plan_points[9];
static NavLeg nav_plan_work, nav_plan_best;
static uint32_t nav_plan_mask;
static uint8_t nav_plan_goal, nav_plan_best_reverse;
static float nav_plan_start_yaw, nav_plan_goal_yaw, nav_plan_radius, nav_plan_best_ms;
static uint8_t nav_plan_baseline_turns, nav_plan_index;
static const float nav_plan_yaws[5] = NAV_STATION_YAW_INITIALIZER;

static float nav_plan_angle(float a, float b)
{
    float d = fabsf(a - b);
    while (d > 360.0f)
        d -= 360.0f;
    return d > 180.0f ? 360.0f - d : d;
}
static float nav_plan_heading(uint8_t a, uint8_t b, uint8_t reverse)
{
    /* a→b 是地图位移方向；倒退时车头与位移相反。先转换到执行器轴约定，
     * 再求车头角度，不能只按地图左/右判断实车前进或倒退转弯。 */
    float sign = reverse ? -1.0f : 1.0f;
    float forward = -sign * NAV_WORLD_Y_SIGN * (nav_points[b].y - nav_points[a].y);
    float lateral = -sign * NAV_WORLD_X_SIGN * (nav_points[b].x - nav_points[a].x);
    return -atan2f(lateral, forward) * 57.2957795f;
}
static float nav_plan_motion_ms_mode(const NavLeg *leg, float radius, float speed, int facing,
                                     int reverse)
{
    unsigned i, center_corner = 0;
    for (i = 0; i < leg->count; i++)
    {
        if (i > 0 && i + 1 < leg->count && leg->nodes[i] == 4)
            center_corner = i;
        nav_plan_points[i].x = nav_points[leg->nodes[i]].x;
        nav_plan_points[i].y = nav_points[leg->nodes[i]].y;
        if (facing)
        {
            float x = nav_plan_points[i].x, y = nav_plan_points[i].y, sign = reverse ? -1.0f : 1.0f;
            nav_plan_points[i].x = -sign * NAV_WORLD_Y_SIGN * y;
            nav_plan_points[i].y = -sign * NAV_WORLD_X_SIGN * x;
        }
    }
    if (!route_path_build(&nav_plan_path, nav_plan_points, leg->count, radius))
        return 1.0e9f;
    if (facing)
    {
        int station_forward = nav_plan_index == 3 || nav_plan_index == 4 || nav_plan_index == 6;
        /* 耗时评估与实际执行共用补偿开关，不能在关闭补偿后仍按旧入弯/出弯偏移选路。 */
        route_path_upgrade_motion_adjusted(
            &nav_plan_path, station_forward ? 1 : (reverse ? -1 : 1), 0,
            NAV_CURVE_DISTANCE_COMP_ENABLED, station_forward,
            nav_plan_index == 4 ? 26.0f : 0.0f, nav_plan_index == 4 ? -30.0f : 0.0f);
    }
    if (!route_feed_build_scan_corner_soft(&nav_plan_feed, &nav_plan_path, speed, NAV_CURVE_SPEED,
                                           NAV_ROUTE_RAMP_MS, center_corner, NAV_CENTER_CURVE_SPEED,
                                           0, NAV_QR_SPEED, NAV_ROUTE_BRAKE_MS,
                                           NAV_CENTER_CURVE_BRAKE_MS, NAV_CENTER_CURVE_RAMP_MS))
        return 1.0e9f;
    return nav_plan_feed.total_ms;
}
static float nav_plan_motion_ms(const NavLeg *leg, float radius, float speed)
{
    return nav_plan_motion_ms_mode(leg, radius, speed, 0, 0);
}
/* 对每条简单路径作分段动态规划，状态为“路径内位置 + 四向车头航向”。
 * 每次转移是一段连续前进或倒退；节点停车后可换挡，无须一定原地掉头。
 * cost 是到达此状态的最小预计时间，prev/heading 用于反向还原方案。 */
typedef struct
{
    float cost;
    uint8_t prev, heading, reverse, runs, turns;
} NavPlanState;
static NavPlanState nav_dp[9][4];
static NavHeadingChoice nav_plan_solution;
static unsigned nav_yaw_slot(float yaw)
{
    int q = (int)roundf(yaw / 90.0f);
    return (unsigned)((q % 4 + 4) % 4);
}
static void nav_plan_evaluate(void)
{
    unsigned a, b, h, r, k, n = nav_plan_work.count;
    NavLeg segment;
    for (a = 0; a < 9; a++)
        for (h = 0; h < 4; h++)
        {
            memset(&nav_dp[a][h], 0, sizeof(nav_dp[a][h]));
            nav_dp[a][h].cost = 1.0e9f;
        }
    nav_dp[0][nav_yaw_slot(nav_plan_start_yaw)].cost = 0;
    for (a = 0; a + 1 < n; a++)
        for (b = a + 1; b < n; b++)
            for (r = 0; r < 2; r++)
            {
                float motion, first, last;
                unsigned end;
                segment.count = b - a + 1;
                for (k = a; k <= b; k++)
                    segment.nodes[k - a] = nav_plan_work.nodes[k];
                motion = nav_plan_motion_ms_mode(&segment, nav_plan_radius, NAV_ROUTE_SPEED, 1, r);
                if (!isfinite(motion) || motion >= 1.0e8f)
                    continue;
                first = nav_plan_heading(segment.nodes[0], segment.nodes[1], r);
                last = nav_plan_heading(segment.nodes[segment.count - 2],
                                        segment.nodes[segment.count - 1], r);
                end = nav_yaw_slot(last);
                for (h = 0; h < 4; h++)
                {
                    NavPlanState *src = &nav_dp[a][h], *dst = &nav_dp[b][end];
                    unsigned turn = nav_plan_angle(h * 90.0f, first) > .5f;
                    float cost = src->cost + motion + turn * NAV_PLAN_STATIONARY_TURN_BUDGET_MS;
                    if (cost < dst->cost)
                    {
                        dst->cost = cost;
                        dst->prev = a;
                        dst->heading = h;
                        dst->reverse = r;
                        dst->runs = src->runs + 1;
                        dst->turns = src->turns + turn;
                    }
                }
            }
    for (h = 0; h < 4; h++)
    {
        NavPlanState *end = &nav_dp[n - 1][h];
        unsigned turn = nav_plan_angle(h * 90.0f, nav_plan_goal_yaw) > .5f;
        float cost = end->cost + turn * NAV_PLAN_STATIONARY_TURN_BUDGET_MS;
        if (cost < nav_plan_best_ms)
        {
            unsigned pos = n - 1, yaw = h, run = end->runs;
            nav_plan_best_ms = cost;
            nav_plan_best = nav_plan_work;
            memset(&nav_plan_solution, 0, sizeof(nav_plan_solution));
            nav_plan_solution.chunks = run;
            nav_plan_solution.turns_after = end->turns + turn;
            while (run)
            {
                NavPlanState *state = &nav_dp[pos][yaw];
                --run;
                nav_plan_solution.ends[run] = pos;
                nav_plan_solution.reverses[run] = state->reverse;
                pos = state->prev;
                yaw = state->heading;
            }
            nav_plan_best_reverse = nav_plan_solution.reverses[0];
        }
    }
}
static void nav_plan_visit(uint16_t visited)
{
    uint8_t n = nav_plan_work.count, node = nav_plan_work.nodes[n - 1], next;
    if (node == nav_plan_goal)
    {
        if (n >= 2)
            nav_plan_evaluate();
        return;
    }
    if (n >= 9)
        return;
    for (next = 0; next < 9; next++)
    {
        if ((visited & (1U << next)) || !nav_edge_open(nav_plan_mask, node, next))
            continue;
        nav_plan_work.nodes[n] = next;
        nav_plan_work.count = n + 1;
        nav_plan_visit((uint16_t)(visited | (1U << next)));
        nav_plan_work.count = n;
    }
}
static void nav_plan_optimize(uint8_t zone, uint32_t mask, uint8_t index, NavLeg *leg)
{
    static const uint8_t from_station[8] = {0, 1, 2, 3, 4, 2, 3, 4};
    static const uint8_t to_station[8] = {1, 2, 3, 4, 2, 3, 4, 0};
    uint8_t from, to;
    uint8_t outer = nav_outer_right_arm_active(zone, mask);
    uint8_t center, reverse;
    float departure, arrival;
    float baseline;
    NavHeadingChoice *choice;
    if (index >= NAV_LEG_COUNT || index >= 8)
        return;
    choice = &nav_heading_choice[index];
    memset(choice, 0, sizeof(*choice));
    if (!leg || leg->count < 2 || leg->count > 9)
        return;
    from = from_station[index];
    to = to_station[index];
    nav_plan_index = index;
    center = outer && from == 2 && to == 3;
    choice = &nav_heading_choice[index];
    choice->facing = choice->reverse = 0;
    choice->before_ms = choice->after_ms = 0;
    choice->turns_before = choice->turns_after = 0;
    /* 保留扫码接近/衔接和回库段；规划仅应用于允许优化的工位间路段。 */
    if (!NAV_HEADING_PLANNER_ENABLED || !NAV_OUTER_PATH_HEADING_ENABLED || !NAV_CURVE_ENABLED ||
        NAV_POINT_CALIBRATION_MODE || index < 2 || index > 6)
        return;
    nav_plan_radius =
        from == 3 && to == 4 ? NAV_ROUGH_TO_TEMP_CURVE_RADIUS_MM : NAV_CURVE_RADIUS_MM;
    nav_plan_start_yaw = nav_plan_yaws[from];
    nav_plan_goal_yaw = nav_plan_yaws[to];
    baseline =
        nav_plan_motion_ms(leg, nav_plan_radius, center ? NAV_CENTER_CROSS_SPEED : NAV_ROUTE_SPEED);
    /* 与原执行器采用相同航向选择，计入明确命令的原地转向次数。
     * 行驶中的 IMU 小幅纠偏不算一次独立原地转向。 */
    reverse = outer ? ((from == 3 && to == 4) || (from == 4 && to == 2))
                    : (NAV_TEMP_REVERSE_DEPARTURE_ENABLED && from == 4);
    departure = (outer && !center) ? nav_plan_heading(leg->nodes[0], leg->nodes[1], reverse)
                                   : ((center || reverse) ? nav_plan_start_yaw : 0);
    arrival = (outer && !center) ? nav_plan_heading(leg->nodes[leg->count - 2],
                                                    leg->nodes[leg->count - 1], reverse)
                                 : departure;
    nav_plan_baseline_turns = (nav_plan_angle(departure, nav_plan_start_yaw) > .5f) +
                              (nav_plan_angle(arrival, nav_plan_goal_yaw) > .5f);
    choice->turns_before = choice->turns_after = nav_plan_baseline_turns;
    if (!isfinite(baseline))
        baseline = 1.0e9f;
    /* 转向预算取配置中的 2000 ms 阶段加 50 ms IMU 检查。
     * 实际可能提前稳定或重试，因此代价是规划估计，不是实测时间。 */
    baseline += nav_plan_baseline_turns * NAV_PLAN_STATIONARY_TURN_BUDGET_MS;
    choice->before_ms = choice->after_ms = baseline;
    nav_plan_best_ms = baseline;
    nav_plan_best.count = 0;
    nav_plan_mask = mask;
    nav_plan_goal = leg->nodes[leg->count - 1];
    nav_plan_work.count = 1;
    nav_plan_work.nodes[0] = leg->nodes[0];
    nav_plan_visit((uint16_t)(1U << leg->nodes[0]));
    if (nav_plan_best.count && nav_plan_best_ms < baseline)
    {
        *leg = nav_plan_best;
        *choice = nav_plan_solution;
        choice->facing = 1;
        choice->reverse = nav_plan_best_reverse;
        choice->before_ms = baseline;
        choice->after_ms = nav_plan_best_ms;
        choice->turns_before = nav_plan_baseline_turns;
    }
}
#endif
