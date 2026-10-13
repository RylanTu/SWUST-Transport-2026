#ifndef ROUGH_PICKUP_TRANSITION_H
#define ROUGH_PICKUP_TRANSITION_H

/* 仅粗加工站内空爪过渡；升降数值向下增大，转臂和滑台移动前应高出最高物块20mm。 */
static uint8_t arm_prepare_rough_pickup(const PlacementPose *released,
                                      const PlacementPose *pickup)
{
    int clearance= released->lift_mm < pickup->lift_mm ?
                   released->lift_mm : pickup->lift_mm;
    if(released->push_mm<=ARM_PARALLEL_PUSH_MIN_MM ||
       pickup->push_mm<=ARM_PARALLEL_PUSH_MIN_MM) return 0;
    clearance-=ROUGH_TRANSFER_BLOCK_HEIGHT_MM+ROUGH_TRANSFER_CLEARANCE_MM;
    if(clearance<0) clearance=0;
    /* 上抬同时收滑台到21mm，在升降完成前不进入滑台≤20mm且升降≤30mm的禁止区域。 */
    move_all(ARM_PARALLEL_PUSH_WAYPOINT_MM,ARM_PUSH_SPEED_RPM,200,
             clearance,ARM_LIFT_SPEED_RPM,200,released->yaw_command_deg,13);
    move_all(ARM_RETRACT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,
             clearance,ARM_LIFT_SPEED_RPM,200,released->yaw_command_deg,13);
    /* 空爪已高于地面物块，可旋转与推出同步；夹着物块或转向车上时不能复用此路径。 */
    move_all(pickup->push_mm,ARM_PUSH_SPEED_RPM,200,
             clearance,ARM_LIFT_SPEED_RPM,200,pickup->yaw_command_deg,13);
    return 1;
}
#endif
