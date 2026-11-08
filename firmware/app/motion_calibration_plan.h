#ifndef MOTION_CALIBRATION_PLAN_H
#define MOTION_CALIBRATION_PLAN_H

#include <math.h>
#include "robot_config.h"
#include "route_feed_profile.h"

typedef struct {
    unsigned id,case_id,group,repeat,direction;
    int curve,drive,turn;
    float forward_mm,lateral_mm;
    float entry_mm,exit_mm,speed; /* 圆角两侧实际直线长度、该项速度参数 */
    const char *name;
} MotionCalibrationStep;

#include "motion_route_calibration.h"

/* 主模式保留原执行顺序：组→重复次数→方向。
 * case_id为主模式内固定项目号，id为筛选后实际执行序号，二者不能混用。 */
static unsigned motion_calibration_groups(void)
{
    /* 编译期选择，避免单项固件留下恒真分支后的不可达代码警告。 */
#if MOTION_CALIBRATION_MODE == 0
    return 0;
#elif MOTION_CALIBRATION_ACTION == 19 || MOTION_CALIBRATION_ACTION == 20
    /* 短距复测只用多距离直线的前两组：400、800mm。 */
    return 2;
#elif MOTION_CALIBRATION_MODE == 4
    return 3;
#elif MOTION_CALIBRATION_MODE == 3
    return 2;
#else
    return 1;
#endif
}

static int motion_calibration_selected(unsigned group,unsigned direction)
{
    unsigned item=MOTION_CALIBRATION_ITEM;
    /* 前进已单独复测，补测只选后退和左右横移。 */
    if (MOTION_CALIBRATION_ACTION == 20) return direction != 0;
    if (!item) return 1;
    /* 横移复测只执行左、右两段，仍逐段手动发车。 */
    if (MOTION_CALIBRATION_MODE==1 && item==5) return direction>=2;
    /* 多距离模式13—16跨距离组选同一方向，其他非0状态均只选一个项目。 */
    if (MOTION_CALIBRATION_MODE==4 && item>=13)
        return direction==item-13;
    return group*4+direction+1==item;
}

static unsigned motion_calibration_route_turn_case(void)
{
    return MOTION_CALIBRATION_ACTION == 16 ? MOTION_ROUTE_TURN_CASE : 0;
}

static unsigned motion_calibration_count(void)
{
    if (motion_calibration_route_turn_case()) return 1;
    if(MOTION_CALIBRATION_MODE==5)
        return motion_route_calibration_count()*MOTION_CALIBRATION_REPEATS;
    unsigned group,direction,count=0;
    for (group=0;group<motion_calibration_groups();group++)
        for (direction=0;direction<4;direction++)
            if (motion_calibration_selected(group,direction)) count++;
    return count*MOTION_CALIBRATION_REPEATS;
}

static int motion_calibration_step(unsigned index,MotionCalibrationStep *step)
{
    static const float distances[3]={400,800,1600};
    static const int f[4]={1,-1,0,0},l[4]={0,0,-1,1};
    static const char *line_names[4]={"FORWARD","BACKWARD","LEFT","RIGHT"};
    static const char *curve_names[4]={"FWD YAW RIGHT90","FWD YAW LEFT90",
                                      "BACK YAW RIGHT90","BACK YAW LEFT90"};
    unsigned group,repeat,d,selected=0;
    float distance;
    if (!step || index>=motion_calibration_count()) return 0;
    if(MOTION_CALIBRATION_MODE==5) {
        unsigned turn_case = motion_calibration_route_turn_case();
        if (turn_case) {
            if (!motion_route_calibration_step(turn_case - 1, step)) return 0;
            step->id = 1;
            return 1;
        }
        unsigned count=motion_route_calibration_count();
        if(!motion_route_calibration_step(index%count,step)) return 0;
        step->id=index+1;step->repeat=index/count+1;
        return 1;
    }
    for (group=0;group<motion_calibration_groups();group++) {
        for (repeat=1;repeat<=MOTION_CALIBRATION_REPEATS;repeat++) {
            for (d=0;d<4;d++) {
                if (!motion_calibration_selected(group,d)) continue;
                if (selected++!=index) continue;
                step->id=index+1;
                step->case_id=group*4+d+1;
                step->group=group;
                step->repeat=repeat;
                step->direction=d+1;
                step->curve=MOTION_CALIBRATION_MODE==2 ||
                            (MOTION_CALIBRATION_MODE==3 && group==1);
                step->drive=step->curve && d>=2 ? -1:1;
                step->turn=d%2==0 ? 1:-1;
                step->name=step->curve ? curve_names[d]:line_names[d];
                step->entry_mm=step->exit_mm=MOTION_CALIBRATION_CURVE_STRAIGHT_MM;
                step->speed=MOTION_CALIBRATION_SPEED;
                distance=MOTION_CALIBRATION_MODE==4 ? distances[group]:MOTION_CALIBRATION_DISTANCE_MM;
                step->forward_mm=step->curve ? 0:f[d]*distance;
                step->lateral_mm=step->curve ? 0:l[d]*distance;
                return isfinite(distance) && distance>0 && isfinite((float)MOTION_CALIBRATION_SPEED) &&
                       MOTION_CALIBRATION_SPEED>0;
            }
        }
    }
    return 0;
}

/* 与正式切线运动使用同一平滑几何，校准模式关闭经验补偿。
 * 输出为本段开始时“前正、右正”的局部终点。
 * 输入路径按陀螺仪航向旋转；后退由执行器drive=-1实现，不提前把路径再取反。
 * 不套用四方向通用补偿或工位专用调整，目标就是未经修正的几何终点。 */
static int motion_calibration_curve(const MotionCalibrationStep *step,float yaw,
                                     RoutePathPoint points[3],float *forward,float *right)
{
    RoutePathProfile path;
    float h=yaw*0.01745329252f;
    float extent=route_smooth_extent(NAV_CURVE_RADIUS_MM);
    float entry=step->entry_mm+extent,exit=step->exit_mm+extent;
    float x,y;
    if(!isfinite(yaw) || !isfinite(entry) || !isfinite(exit) || step->entry_mm<=0 || step->exit_mm<=0 ||
       NAV_CURVE_RADIUS_MM<=0) return 0;
    points[0].x=points[0].y=0;
    points[1].x=entry*cosf(h);points[1].y=-entry*sinf(h);
    points[2].x=points[1].x+step->turn*exit*sinf(h);
    points[2].y=points[1].y+step->turn*exit*cosf(h);
    if(!route_path_build(&path,points,3,NAV_CURVE_RADIUS_MM)) return 0;
    route_path_upgrade_motion_adjusted(&path,step->drive,0,NAV_CURVE_DISTANCE_COMP_ENABLED,0,0,0);
    if(path.count!=3 || !path.parts[1].smooth) return 0;
    route_path_position(&path,path.length,&x,&y);
    *forward=step->drive*(x*cosf(h)-y*sinf(h));
    *right=step->drive*(x*sinf(h)+y*cosf(h));
    return 1;
}

#endif
