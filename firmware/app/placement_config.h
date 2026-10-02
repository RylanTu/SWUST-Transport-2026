#ifndef PLACEMENT_CONFIG_H
#define PLACEMENT_CONFIG_H

/* Absolute slide position (mm), lift software position (mm), and commanded
 * arm yaw (degrees, including the +7.9 degree servo API offset).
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
#define ARM_RETRACT_PUSH_MM 10.0f
/* Fast competition profile, RPM. Lift retains the faster lead during final
 * pickup clearance; all movement timing is recomputed from these speeds. */
#define ARM_PUSH_SPEED_RPM 1600
#define ARM_FINAL_RETRACT_SPEED_RPM 1200
#define ARM_LIFT_SPEED_RPM 3000
/* The slide/lift axes must not move together inside the 0..20 by 0..30 mm
 * corner. These are path boundaries, not a target-pose eligibility test. */
#define ARM_PARALLEL_PUSH_MIN_MM 20.0f
#define ARM_PARALLEL_LIFT_MIN_MM 30
#define ARM_PARALLEL_PUSH_WAYPOINT_MM 21.0f
#define ARM_PARALLEL_LIFT_WAYPOINT_MM 31
/* Arm yaw may start once the lift is below 25 mm and the slide has
 * reached its retracted clearance waypoint. */
#define ARM_YAW_START_LIFT_MM 24
/* After picking FROM the tray, its next slot must wait until the arm rotates
 * outward to this physical PWM angle. Command angle is threshold + 7.9. */
#define TRAY_INDEX_ARM_CLEAR_YAW_DEG 120.0f
#ifndef PLACEMENT_TRAY_CONFIRMED
#define PLACEMENT_TRAY_CONFIRMED 1
#endif

/* Vehicle tray heights are independent software positions. Pickup means
 * taking a block FROM the tray; drop-off means placing a block ON the tray. */
#define TRAY_PICKUP_LIFT_MM 28
#define TRAY_DROPOFF_LIFT_MM 23
static const PlacementPose placement_tray = {
    1.0f, TRAY_PICKUP_LIFT_MM, 61.8f, PLACEMENT_TRAY_CONFIRMED
};

/* Slots 1, 2, 3 in physical order. Their old 150/180/210 degree physical
 * yaw references are shifted +2 degrees to 152/182/212. */
static const PlacementPose placement_rough_flat[3] = {
    {111.5f, 115, 141.9f, 1}, {47.0f, 115, 189.9f, 1}, {113.5f, 115, 236.9f, 1}
};
static const PlacementPose placement_rough_pickup[3] = {
    {111.5f, 115, 141.9f, 1}, {47.0f, 115, 189.9f, 1}, {113.5f, 115, 236.9f, 1}
};
static const PlacementPose placement_temp_flat[3] = {
    {111.5f, 115, 141.9f, 1}, {47.0f, 115, 189.9f, 1}, {113.5f, 115, 236.9f, 1}
};
/* A 60 mm lower block raises the release plane by 60 mm. Lift software
 * coordinates increase downward: 127 mm flat becomes 67 mm stacked. */
#define PLACEMENT_BLOCK_STACK_HEIGHT_MM 60
static const PlacementPose placement_temp_stack[3] = {
    {111.5f, 115 - PLACEMENT_BLOCK_STACK_HEIGHT_MM, 141.9f, 1},
    {47.0f, 115 - PLACEMENT_BLOCK_STACK_HEIGHT_MM, 189.9f, 1},
    {113.5f, 115 - PLACEMENT_BLOCK_STACK_HEIGHT_MM, 236.9f, 1}
};

#endif
