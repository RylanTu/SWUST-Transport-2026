#ifndef MOTION_ROUTE_CALIBRATION_H
#define MOTION_ROUTE_CALIBRATION_H

/* 当前两发车区无障碍外圈路线的六种单弯几何。
 * 存的是切线交点之间的轴向跨度，不是弧长。减去平滑弯的实际轴向
 * 占用后才得到直线长度，不能直接减R150。导航点变化后自动重新计算。
 * 本清单不覆盖障碍改道、出库斜线、扫码换向、原地旋转及回库特殊收尾。 */
static int motion_route_spans(unsigned group,float *entry,float *exit)
{
    float upper=NAV_GRID_Y1-NAV_GRID_Y0,lower=NAV_GRID_Y2-NAV_GRID_Y1;
    float left=NAV_GRID_X1-NAV_GRID_X0,right=NAV_GRID_X2-NAV_GRID_X1;
    float raw_left=NAV_RAW_TASK_X-NAV_GRID_X0,raw_right=NAV_GRID_X2-NAV_RAW_TASK_X;
    switch(group) {
    case 0:*entry=upper;*exit=raw_right;break; /* 起点2扫码→原料 */
    case 1:*entry=upper+400.0f;*exit=raw_right;break; /* 起点1扫码折返点→原料 */
    case 2:*entry=left;*exit=lower;break; /* 粗加工→暂存 */
    case 3:*entry=upper;*exit=raw_left;break; /* 暂存→原料 */
    case 4:*entry=lower;*exit=left+right;break; /* 暂存→起点2侧道路 */
    case 5:*entry=upper;*exit=left+right;break; /* 暂存→起点1侧道路 */
    default:return 0;
    }
    return isfinite(*entry) && isfinite(*exit) &&
           *entry>route_smooth_extent(NAV_CURVE_RADIUS_MM) &&
           *exit>route_smooth_extent(NAV_CURVE_RADIUS_MM);
}

/* 去重依据同时包含距离和速度。弯道两侧直线单独测用于诊断，不能
 * 当作连续弯道的替代：其边界速度与整段转弯不同，因此整段也必须测。 */
static unsigned motion_route_lines(float lengths[16],float speeds[16])
{
    unsigned group,side,n=0,i;
    float extent=route_smooth_extent(NAV_CURVE_RADIUS_MM);
    for(group=0;group<8;group++) {
        float values[2],speed=NAV_ROUTE_SPEED;
        if(group<6) {
            if(!motion_route_spans(group,&values[0],&values[1])) return 0;
            values[0]-=extent;values[1]-=extent;
        } else if(group==6) {
            values[0]=NAV_GRID_Y1-NAV_GRID_Y0;values[1]=NAV_GRID_Y2-NAV_GRID_Y1;
        } else {
            values[0]=NAV_GRID_Y2-NAV_GRID_Y0;values[1]=values[0];speed=NAV_CENTER_CROSS_SPEED;
        }
        for(side=0;side<2;side++) {
            for(i=0;i<n;i++)
                if(fabsf(lengths[i]-values[side])<.01f && speeds[i]==speed) break;
            if(i==n) {if(n>=16)return 0;lengths[n]=values[side];speeds[n++]=speed;}
        }
    }
    return n;
}

static unsigned motion_route_calibration_count(void)
{
    if(MOTION_CALIBRATION_ITEM==3) return 13;
    float lengths[16],speeds[16];unsigned lines=motion_route_lines(lengths,speeds);
    if(!lines) return 0;
    return (MOTION_CALIBRATION_ITEM==1?0:lines*4)+(MOTION_CALIBRATION_ITEM==2?0:24);
}

static int motion_route_calibration_step(unsigned index,MotionCalibrationStep *step)
{
    static const char *turn_names[]={"FWD RIGHT90","FWD LEFT90","BACK RIGHT90","BACK LEFT90"};
    static const char *line_names[]={"FORWARD","BACKWARD","LEFT","RIGHT"};
    float lengths[16],speeds[16],entry,exit;
    unsigned n=motion_route_lines(lengths,speeds),line_count=MOTION_CALIBRATION_ITEM==1?0:n*4;
    unsigned d=index%4;
    if(MOTION_CALIBRATION_ITEM==3) {
        /* 让位40/50mm各四向；出库斜线保持原实测值，新增回库连接逐段量。
         * 出库两项为单独诊断，不改变正式路线的连续起步过程。 */
        static const float starts[2][2]=NAV_START_INITIALIZER;
        static const float entries[2][2]=NAV_START_ENTRY_INITIALIZER;
        float dx,dy;
        if(index>=13)return 0;
        step->id=step->case_id=index+1;step->group=index/4;step->repeat=1;
        step->direction=d+1;step->curve=0;step->drive=1;step->turn=0;
        step->forward_mm=step->lateral_mm=step->entry_mm=step->exit_mm=0;
        step->speed=index<8?NAV_TRIM_SPEED:NAV_START_SPEED;
        if(index<8){
            float length=index<4?40:50;
            step->name=line_names[d];
            if(d<2)step->forward_mm=d==0?length:-length;
            else step->lateral_mm=d==2?-length:length;
        }else if(index<10){
            unsigned z=index-8;
            step->name=z?"START2 DIAG":"START1 DIAG";
            dx=entries[z][0]-starts[z][0];dy=entries[z][1]-starts[z][1];
            step->forward_mm=-NAV_WORLD_Y_SIGN*dy;
            step->lateral_mm=-NAV_WORLD_X_SIGN*dx;
        }else if(index==10){
            /* 一号最终道路倒车向右：车头朝地图左方，对应+90度航向。 */
            step->name="RETURN1 DIAG";
            dx=starts[0][0]-NAV_GRID_X2;dy=starts[0][1]-NAV_GRID_Y0;
            step->forward_mm=NAV_WORLD_X_SIGN*dx;
            step->lateral_mm=-NAV_WORLD_Y_SIGN*dy;
        }else{
            /* 二号最终道路前进向右，航向-90度；先横向世界X，再世界Y。 */
            step->name=index==11?"RETURN2 ENTER":"RETURN2 PARK";
            if(index==11)step->forward_mm=-NAV_WORLD_X_SIGN*(starts[1][0]-NAV_GRID_X2);
            else step->lateral_mm=NAV_WORLD_Y_SIGN*(starts[1][1]-NAV_GRID_Y2);
        }
        return 1;
    }
    if(!n || index>=motion_route_calibration_count())return 0;
    step->case_id=index+1;step->direction=d+1;step->repeat=1;step->id=index+1;
    step->forward_mm=step->lateral_mm=0;
    step->entry_mm=step->exit_mm=0;
    step->drive=1;step->turn=d%2==0?1:-1;
    step->curve=index>=line_count;
    if(!step->curve) {
        step->group=index/4;step->speed=speeds[step->group];step->name=line_names[d];
        if(d<2)step->forward_mm=(d==0?1:-1)*lengths[step->group];
        else step->lateral_mm=(d==2?-1:1)*lengths[step->group];
    } else {
        step->group=(index-line_count)/4;step->speed=NAV_ROUTE_SPEED;step->name=turn_names[d];
        if(!motion_route_spans(step->group,&entry,&exit))return 0;
        step->entry_mm=entry-route_smooth_extent(NAV_CURVE_RADIUS_MM);
        step->exit_mm=exit-route_smooth_extent(NAV_CURVE_RADIUS_MM);
        step->drive=d>=2?-1:1;
    }
    return 1;
}
#endif
