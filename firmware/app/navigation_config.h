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
/* 0: original timed velocity + heading PID; 1: experimental rolling
 * absolute wheel targets + heading PID. Stationary turns stay unchanged. */
#ifndef NAV_TRANSLATION_CONTROL_MODE
#define NAV_TRANSLATION_CONTROL_MODE 1
#endif
#if NAV_TRANSLATION_CONTROL_MODE != 0 && NAV_TRANSLATION_CONTROL_MODE != 1
#error Invalid NAV_TRANSLATION_CONTROL_MODE
#endif
/* Must match the chassis drivers' subdivision: 16 -> 3200 pulses/rev. */
#define NAV_POSITION_PULSES_PER_REV 3200.0f
#define NAV_POSITION_LOOKAHEAD_MS 150
#define NAV_POSITION_START_TIMEOUT_MS 150
#define NAV_POSITION_FINISH_TIMEOUT_MS 600
#define NAV_POSITION_TOLERANCE_PULSES 8.0f
#define NAV_IMU_STALE_MS 250
#define NAV_ROUTE_SPEED 200
#define NAV_START_SPEED 200
#define NAV_DOCK_SPEED 55
/* Oct 3 software acceleration/braking, with integrated distance preserved. */
#define NAV_ROUTE_RAMP_MS 300
/* Endpoint braking only; acceleration and corner transitions keep 300 ms. */
#define NAV_ROUTE_BRAKE_MS 600
/* Translation heading correction, updated every 50 ms. */
#define NAV_HEADING_KP 4.5f
#define NAV_HEADING_KD 1.8f
#define NAV_HEADING_MAX_OUTPUT 45.0f
/* Shared by timed motion and inverse position-pulse conversion. */
#define NAV_FORWARD_DISTANCE_SCALE 2.500f
#define NAV_LATERAL_DISTANCE_SCALE 2.500f
/* Lateral distance tuning: desired distance / measured distance.
 * 1.000 = unchanged; >1 moves farther; <1 moves less. Both modes use it. */
#define NAV_LATERAL_DISTANCE_GAIN 1.100f
#define NAV_QR_SPEED 130
#define NAV_COARSE_ALIGN_SPEED 100
#define NAV_FINE_ALIGN_SPEED 60
#define NAV_CURVE_ENABLED 1
/* 100 mm radius keeps the curve centre within 30 mm of either road centreline
 * at a 90-degree junction. The nominal 400 mm lane and 300 mm vehicle leave
 * 50 mm centre allowance; this reserves over 20 mm for tracking error. */
#define NAV_CURVE_RADIUS_MM 100.0f
/* Mid-arc offset normal to the planned path, in mm. Positive moves toward
 * the inside of each turn; negative moves outside. Offset fades smoothly
 * to zero at both arc joins, preserving straight lines and endpoints. */
#define NAV_CURVE_TRACK_OFFSET_MM 20.0f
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
#define NAV_RAW_APPROACH_EXTRA_MM 0.0f
/* First raw visit: signed longitudinal distance correction; negative means
 * less travel. Applied once to the last longitudinal edge, never to X. */
#define NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM 0.0f
/* Second raw visit only (temp -> raw): shorten the last longitudinal road
 * segment by this many mm. Lateral travel and first raw visit stay unchanged.
 * Applied before the existing raw-arrival extra above; 0 disables shortening. */
#define NAV_TEMP_TO_RAW_SHORTEN_MM 0.0f
#endif
