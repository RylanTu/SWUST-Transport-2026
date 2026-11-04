#ifndef MOTION_CALIBRATION_PLAN_H
#define MOTION_CALIBRATION_PLAN_H

#include <math.h>
#include "robot_config.h"
#include "route_feed_profile.h"

typedef struct {
    unsigned id,case_id,group,repeat,direction;
    int curve,drive,turn;
    float forward_mm,lateral_mm;
    const char *name;
} MotionCalibrationStep;

/* 主模式保留原执行顺序：组→重复次数→方向。
 * case_id为主模式内固定项目号，id为筛选后实际执行序号，二者不能混用。 */
static unsigned motion_calibration_groups(void)
{
    /* 编译期选择，避免单项固件留下恒真分支后的不可达代码警告。 */
#if MOTION_CALIBRATION_MODE == 0
    return 0;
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
    if (!item) return 1;
    /* 多距离模式13—16跨距离组选同一方向，其他非0状态均只选一个项目。 */
    if (MOTION_CALIBRATION_MODE==4 && item>=13)
        return direction==item-13;
    return group*4+direction+1==item;
}

static unsigned motion_calibration_count(void)
{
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
    float leg=MOTION_CALIBRATION_CURVE_STRAIGHT_MM+route_smooth_extent(NAV_CURVE_RADIUS_MM);
    float x,y;
    if(!isfinite(yaw) || !isfinite(leg) || MOTION_CALIBRATION_CURVE_STRAIGHT_MM<=0 ||
       NAV_CURVE_RADIUS_MM<=0) return 0;
    points[0].x=points[0].y=0;
    points[1].x=leg*cosf(h);points[1].y=-leg*sinf(h);
    points[2].x=points[1].x+step->turn*leg*sinf(h);
    points[2].y=points[1].y+step->turn*leg*cosf(h);
    if(!route_path_build(&path,points,3,NAV_CURVE_RADIUS_MM)) return 0;
    route_path_upgrade_motion_adjusted(&path,step->drive,0,NAV_CURVE_DISTANCE_COMP_ENABLED,0,0,0);
    if(path.count!=3 || !path.parts[1].smooth) return 0;
    route_path_position(&path,path.length,&x,&y);
    *forward=step->drive*(x*cosf(h)-y*sinf(h));
    *right=step->drive*(x*sinf(h)+y*cosf(h));
    return 1;
}

#endif
