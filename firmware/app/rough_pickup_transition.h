#ifndef ROUGH_PICKUP_TRANSITION_H
#define ROUGH_PICKUP_TRANSITION_H

/* Empty claw only, within the rough station. Software lift increases down.
 * Clear the tallest block on the path by 20 mm before yaw/slide transfer.
 * With two 125 mm poses and a 60 mm block, clearance lift is 45 mm. */
static uint8_t arm_prepare_rough_pickup(const PlacementPose *released,
                                      const PlacementPose *pickup)
{
    int clearance= released->lift_mm < pickup->lift_mm ?
                   released->lift_mm : pickup->lift_mm;
    if(released->push_mm<=ARM_PARALLEL_PUSH_MIN_MM ||
       pickup->push_mm<=ARM_PARALLEL_PUSH_MIN_MM) return 0;
    clearance-=ROUGH_TRANSFER_BLOCK_HEIGHT_MM+ROUGH_TRANSFER_CLEARANCE_MM;
    if(clearance<0) clearance=0;
    /* Retract to 21 while rising: the slide never enters the forbidden
     * 0..20 / 0..30 corner until lift motion has completed. */
    move_all(ARM_PARALLEL_PUSH_WAYPOINT_MM,ARM_PUSH_SPEED_RPM,200,
             clearance,ARM_LIFT_SPEED_RPM,200,released->yaw_command_deg,13);
    move_all(ARM_RETRACT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,
             clearance,ARM_LIFT_SPEED_RPM,200,released->yaw_command_deg,13);
    /* Above the ground blocks, the empty claw can yaw and extend together.
     * Do not reuse this path for a loaded claw or a move toward the tray. */
    move_all(pickup->push_mm,ARM_PUSH_SPEED_RPM,200,
             clearance,ARM_LIFT_SPEED_RPM,200,pickup->yaw_command_deg,13);
    return 1;
}
#endif
