#ifndef PLACEMENT_CONFIG_H
#define PLACEMENT_CONFIG_H
#include "robot_build_config.h"

/* Absolute slide position (mm), lift software position (mm), and commanded
 * arm yaw (physical output degrees).
 * These poses are currently marked confirmed to allow the full run. Verify the
 * actual arm clearance and release height during the first supervised run.
 */
typedef struct {
    float push_mm;
    int lift_mm;
    float yaw_command_deg;
    unsigned char confirmed;
} PlacementPose;

/* Absolute slide coordinates are positive. The 10 mm fold waypoint is
 * separate from the shared 1 mm tray pickup/drop-off position. */
extern const float ARM_RETRACT_PUSH_MM;
/* Retract the empty gripper before processing/storage three-ring detection. */
extern const float STATION_DETECT_PUSH_MM;
/* Fast competition profile, RPM. Lift retains the faster lead during final
 * pickup clearance; all movement timing is recomputed from these speeds. */
extern const int ARM_PUSH_SPEED_RPM;
extern const int ARM_FINAL_RETRACT_SPEED_RPM;
extern const int ARM_LIFT_SPEED_RPM;
/* The slide/lift axes must not move together inside the 0..20 by 0..30 mm
 * corner. These are path boundaries, not a target-pose eligibility test. */
extern const float ARM_PARALLEL_PUSH_MIN_MM;
extern const int ARM_PARALLEL_LIFT_MIN_MM;
extern const float ARM_PARALLEL_PUSH_WAYPOINT_MM;
extern const int ARM_PARALLEL_LIFT_WAYPOINT_MM;
/* Arm yaw may start once the lift is below 25 mm and the slide has
 * reached its retracted clearance waypoint. */
extern const int ARM_YAW_START_LIFT_MM;
/* After picking FROM the tray, its next slot must wait until the arm rotates
 * outward to this physical PWM angle. The command is the physical angle. */
extern const float TRAY_INDEX_ARM_CLEAR_YAW_DEG;

/* Vehicle tray heights are independent software positions. Pickup means
 * taking a block FROM the tray; drop-off means placing a block ON the tray. */
extern const int TRAY_PICKUP_LIFT_MM;
extern const int TRAY_DROPOFF_LIFT_MM;
/* Physical rough slot 2 only: allow the claw to seat after its PWM ramp.
 * Extra milliseconds before ANY pickup retraction, including the final block. */
extern const int ROUGH_CENTER_GRIP_SETTLE_MS;
/* Empty-claw transition from the last rough placement to its first pickup. */
extern const int ROUGH_TRANSFER_BLOCK_HEIGHT_MM;
extern const int ROUGH_TRANSFER_CLEARANCE_MM;
/* Rise relative to the tray pickup pose before starting arm rotation.
 * Lift coordinates increase downward; this is travel, not absolute height. */
extern const int TRAY_PICKUP_CLEARANCE_MM;
#define TRAY_PICKUP_TURN_LIFT_MM (TRAY_PICKUP_LIFT_MM > TRAY_PICKUP_CLEARANCE_MM ? \
    TRAY_PICKUP_LIFT_MM - TRAY_PICKUP_CLEARANCE_MM : 0)
extern const PlacementPose placement_tray;

/* Ground labels 1, 2, 3: slot 1 uses 229 degrees, slot 3 uses
 * 134 degrees. Swap complete poses, including slide distance; tray IDs
 * and task-code slot numbers are independent and remain unchanged. */
extern const PlacementPose placement_rough_flat[3];
extern const PlacementPose placement_rough_pickup[3];
/* Both stations place in ground-slot order 1, 2, 3.
 * Rough retrieval uses the same order; colour/tray assignments stay intact. */
extern const unsigned char station_slot_order[3];
extern const PlacementPose placement_temp_flat[3];
/* A 60 mm lower block raises the release plane by 60 mm. Lift software
 * coordinates increase downward: 125 mm flat becomes 65 mm stacked. */
extern const int PLACEMENT_BLOCK_STACK_HEIGHT_MM;
extern const PlacementPose placement_temp_stack[3];

#endif
