#ifndef NAVIGATION_CONFIG_H
#define NAVIGATION_CONFIG_H
/* Exportable map geometry in world mm. Small node trims are reversed before
 * departing; graph connectivity and obstacle-mask numbering stay unchanged. */
#define NAV_GRID_X0 275
#define NAV_GRID_X1 1200
#define NAV_GRID_X2 2125
#define NAV_GRID_Y0 275
#define NAV_GRID_Y1 1200
#define NAV_GRID_Y2 2125
#define NAV_POINT_INITIALIZER { \
 {NAV_GRID_X0,NAV_GRID_Y0},{NAV_GRID_X1,NAV_GRID_Y0},{NAV_GRID_X2,NAV_GRID_Y0}, \
 {NAV_GRID_X0,NAV_GRID_Y1},{NAV_GRID_X1,NAV_GRID_Y1},{NAV_GRID_X2,NAV_GRID_Y1}, \
 {NAV_GRID_X0,NAV_GRID_Y2},{NAV_GRID_X1,NAV_GRID_Y2},{NAV_GRID_X2,NAV_GRID_Y2} }
#define NAV_TRIM_INITIALIZER {{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}}
#define NAV_STATION_YAW_INITIALIZER {0,0,90,-90,-180}
#define NAV_DOCK_INITIALIZER {0,0,0,0,0}
#define NAV_START_INITIALIZER {{2250,150},{2250,2250}}
#define NAV_WORLD_X_SIGN (-1.0f)
#define NAV_WORLD_Y_SIGN (1.0f)
#define NAV_ROUTE_SPEED 150
#define NAV_START_SPEED 130
#define NAV_DOCK_SPEED 55
/* Shorter acceleration/deceleration for quicker station transitions. */
#define NAV_ROUTE_RAMP_MS 300
#define NAV_CURVE_ENABLED 1
/* 80 mm radius keeps the curve centre within 24 mm of either road centreline
 * at a 90-degree junction. The nominal 400 mm lane and 300 mm vehicle leave
 * 50 mm centre allowance; this reserves over 26 mm for tracking error. */
#define NAV_CURVE_RADIUS_MM 80.0f
/* Slow only the rounded road bends; straights retain full route speed. */
#define NAV_CURVE_SPEED 100
/* Only turns at the centre junction N5 use this lower corner speed. */
#define NAV_CENTER_CURVE_SPEED 60
#define NAV_TRIM_SPEED 25
/* Road departure needs tighter yaw than the station's 2-degree acceptance.
 * One degree corresponds to about 16 mm lateral error over a 925 mm leg. */
#define NAV_ROAD_HEADING_TOLERANCE_DEG 1.0f
/* Trial correction for the observed ~100 mm short arrival at the raw station.
 * Extend only its last incoming segment; do not change other station routes.
 * Set to 0 to disable, or adjust after measuring the remaining arrival error. */
#define NAV_RAW_APPROACH_EXTRA_MM 100.0f
/* First raw visit: signed longitudinal distance correction; negative means
 * less travel. Applied once to the last longitudinal edge, never to X. */
#define NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM 50.0f
/* First raw visit from start zone 1 only. World X decreases to the left
 * when looking from start zone 2 toward raw. Included in the road move. */
#define NAV_START1_FIRST_RAW_LATERAL_EXTRA_MM (-60.0f)
/* Second raw visit only (temp -> raw): shorten the last longitudinal road
 * segment by this many mm. Lateral travel and first raw visit stay unchanged.
 * Applied before the existing raw-arrival extra above; 0 disables shortening. */
#define NAV_TEMP_TO_RAW_SHORTEN_MM 30.0f
#endif
