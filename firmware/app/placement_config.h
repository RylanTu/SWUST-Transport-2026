#ifndef PLACEMENT_CONFIG_H
#define PLACEMENT_CONFIG_H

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
#define ARM_RETRACT_PUSH_MM 10.0f
/* Retract the empty gripper before processing/storage three-ring detection. */
#define STATION_DETECT_PUSH_MM 1.0f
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
 * outward to this physical PWM angle. The command is the physical angle. */
#define TRAY_INDEX_ARM_CLEAR_YAW_DEG 120.0f
#ifndef PLACEMENT_TRAY_CONFIRMED
#define PLACEMENT_TRAY_CONFIRMED 1
#endif

/* Vehicle tray heights are independent software positions. Pickup means
 * taking a block FROM the tray; drop-off means placing a block ON the tray. */
#define TRAY_PICKUP_LIFT_MM 35
#define TRAY_DROPOFF_LIFT_MM 25
/* Physical rough slot 2 only: allow the claw to seat after its PWM ramp.
 * Extra milliseconds before ANY pickup retraction, including the final block. */
#define ROUGH_CENTER_GRIP_SETTLE_MS 120U
/* Empty-claw transition from the last rough placement to its first pickup. */
#define ROUGH_TRANSFER_BLOCK_HEIGHT_MM 60
#define ROUGH_TRANSFER_CLEARANCE_MM 20
/* Rise relative to the tray pickup pose before starting arm rotation.
 * Lift coordinates increase downward; this is travel, not absolute height. */
#define TRAY_PICKUP_CLEARANCE_MM 8
#define TRAY_PICKUP_TURN_LIFT_MM (TRAY_PICKUP_LIFT_MM > TRAY_PICKUP_CLEARANCE_MM ? \
    TRAY_PICKUP_LIFT_MM - TRAY_PICKUP_CLEARANCE_MM : 0)
static const PlacementPose placement_tray = {
    1.0f, TRAY_PICKUP_LIFT_MM, 52.9f, PLACEMENT_TRAY_CONFIRMED
};

/* Ground labels 1, 2, 3: slot 1 uses 229 degrees, slot 3 uses
 * 134 degrees. Swap complete poses, including slide distance; tray IDs
 * and task-code slot numbers are independent and remain unchanged. */
static const PlacementPose placement_rough_flat[3] = {//粗加工放置
    {111.5f, 128, 227.8f, 1},//第一个是前推 第二个是下降高度 第三个是角度
    {46.2f, 128, 180.0f, 1},//第二个放置位置
    {114.0f, 128, 133.8f, 1}
};
static const PlacementPose placement_rough_pickup[3] = {//粗加工拾取
    {111.5f, 128, 227.5f, 1},
    {46.5f, 128, 180.0f, 1},
    {114.0f, 128, 134.0f, 1}
};
/* Both stations place in ground-slot order 1, 2, 3.
 * Rough retrieval uses the same order; colour/tray assignments stay intact. */
static const unsigned char station_slot_order[3] = {1, 2, 3};
static const PlacementPose placement_temp_flat[3] = {
    {111.0f, 128, 227.8f, 1},
    {46.5f, 128, 180.0f, 1},
    {114.0f, 128, 134.0f, 1}
};
/* A 60 mm lower block raises the release plane by 60 mm. Lift software
 * coordinates increase downward: 125 mm flat becomes 65 mm stacked. */
#define PLACEMENT_BLOCK_STACK_HEIGHT_MM 60
static const PlacementPose placement_temp_stack[3] = {
    {112.5f, 128 - PLACEMENT_BLOCK_STACK_HEIGHT_MM, 228.0f, 1},
    {47.0f, 128 - PLACEMENT_BLOCK_STACK_HEIGHT_MM, 180.0f, 1},
    {114.5f, 128 - PLACEMENT_BLOCK_STACK_HEIGHT_MM, 134.0f, 1}
};

#endif
