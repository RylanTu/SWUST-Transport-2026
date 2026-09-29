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
#ifndef PLACEMENT_TRAY_CONFIRMED
#define PLACEMENT_TRAY_CONFIRMED 1
#endif

/* Vehicle tray heights are independent software positions. Pickup means
 * taking a block FROM the tray; drop-off means placing a block ON the tray. */
#define TRAY_PICKUP_LIFT_MM 35
#define TRAY_DROPOFF_LIFT_MM 32
static const PlacementPose placement_tray = {
    1.0f, TRAY_PICKUP_LIFT_MM, 61.8f, PLACEMENT_TRAY_CONFIRMED
};

/* Slots 1, 2, 3 in physical order. Their old 150/180/210 degree physical
 * yaw references are shifted +2 degrees to 152/182/212. */
static const PlacementPose placement_rough_flat[3] = {
    {114.0f, 127, 141.0f, 1}, {45.0f, 127, 187.0f, 1}, {109.0f, 127, 236.0f, 1}
};
static const PlacementPose placement_rough_pickup[3] = {
    {114.0f, 127, 141.0f, 1}, {45.0f, 127, 187.0f, 1}, {109.0f, 127, 236.0f, 1}
};
static const PlacementPose placement_temp_flat[3] = {
    {114.0f, 127, 141.0f, 1}, {45.0f, 127, 187.0f, 1}, {109.0f, 127, 236.0f, 1}
};
static const PlacementPose placement_temp_stack[3] = {
    {114.0f, 127, 141.0f, 1}, {45.0f, 127, 187.0f, 1}, {109.0f, 127, 236.0f, 1}
};

#endif
