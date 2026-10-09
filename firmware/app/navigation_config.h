#ifndef NAVIGATION_CONFIG_H
#define NAVIGATION_CONFIG_H
#include "../drivers/motor/car_xy_scale.h"
/* Standalone chassis distance test. 0: competition; 1: manual test.
 * Each move waits for the screen Start button handshake.
 * Direction: 0=all four, 1=forward, 2=backward, 3=left, 4=right. */
#ifndef NAV_DISTANCE_TEST_MODE
#define NAV_DISTANCE_TEST_MODE 0
#endif
#define NAV_DISTANCE_TEST_DIRECTION 0
#define NAV_DISTANCE_TEST_DISTANCE_MM 1000.0f
#define NAV_DISTANCE_TEST_SPEED NAV_ROUTE_SPEED
#if NAV_DISTANCE_TEST_MODE != 0 && NAV_DISTANCE_TEST_MODE != 1
#error Invalid NAV_DISTANCE_TEST_MODE
#endif
#if NAV_DISTANCE_TEST_DIRECTION < 0 || NAV_DISTANCE_TEST_DIRECTION > 4
#error Invalid NAV_DISTANCE_TEST_DIRECTION
#endif
/* Exportable map geometry in world mm. Small node trims are reversed before
 * departing; graph connectivity and obstacle-mask numbering stay unchanged. */
/* Shift the whole temp-side road inward, for both travel directions.
 * Shared column geometry avoids adding a second departure retreat. */
#define NAV_TEMP_ROAD_INSET_MM 40
#define NAV_GRID_X0 (275 + NAV_TEMP_ROAD_INSET_MM)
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
#define NAV_POSITION_FINISH_RETRIES 1
#define NAV_POSITION_TOLERANCE_PULSES 16.0f
#define NAV_POSITION_FEEDBACK_STALE_MS 350U
#define NAV_POSITION_CATCHUP_MS 300.0f
#define NAV_POSITION_CATCHUP_MAX_RPM 60.0f
/* Independent speed boosts can compete with IMU yaw correction.
 * Default off: maintain wheel speed ratios from the chassis mixer. */
#ifndef NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED
#define NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED 0
#endif
#if NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED != 0 && NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED != 1
#error Invalid NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED
#endif
#define NAV_ROUTE_SPEED 200
#define NAV_START_SPEED 200
#define NAV_DOCK_SPEED 55
/* 1: leave temp facing -180 and reverse road commands; 0: return to yaw0. */
#ifndef NAV_TEMP_REVERSE_DEPARTURE_ENABLED
#define NAV_TEMP_REVERSE_DEPARTURE_ENABLED 1
#endif
#if NAV_TEMP_REVERSE_DEPARTURE_ENABLED != 0 && NAV_TEMP_REVERSE_DEPARTURE_ENABLED != 1
#error Invalid NAV_TEMP_REVERSE_DEPARTURE_ENABLED
#endif
/* Softer route acceleration; integrated distance and peak speed preserved. */
#define NAV_ROUTE_RAMP_MS 450
/* Endpoint braking only; corner transitions share the acceleration ramp. */
#define NAV_ROUTE_BRAKE_MS 600
/* Sensor output rate; controller consumes the latest frame at the period below.
 * Supported choices: 50 or 100 Hz. Configured at boot without flash save. */
#define NAV_IMU_OUTPUT_RATE_HZ 100
/* Translation tick: 25 ms = 40 Hz; 50 restores the former 20 Hz.
 * Stationary turn PID and its D reference remain at 50 ms. */
#ifndef NAV_HEADING_CONTROL_PERIOD_MS
#define NAV_HEADING_CONTROL_PERIOD_MS 25
#endif
#if NAV_HEADING_CONTROL_PERIOD_MS != 25 && NAV_HEADING_CONTROL_PERIOD_MS != 50
#error "NAV_HEADING_CONTROL_PERIOD_MS must be 25 or 50"
#endif
#define NAV_HEADING_KP 4.0f
#define NAV_HEADING_KD 7.5f
#define NAV_HEADING_D_FILTER_ALPHA 0.25f
#define NAV_HEADING_MAX_OUTPUT 30.0f
/* Stationary coarse turns: raise cruise output, retain slow final trim.
 * Turn D gains use the original 50 ms discrete PID cadence. */
#define NAV_TURN_ACCELERATION 150
#define NAV_TURN_KP 4.0f
#define NAV_TURN_KD 8.0f
/* Turn-only approach: brake near the target, without creeping outside it. */
#define NAV_TURN_D_FILTER_ALPHA 0.60f
#define NAV_TURN_BRAKE_ZONE_DEG 4.0f
#define NAV_TURN_APPROACH_MIN_OUTPUT 12.0f
#define NAV_TURN_APPROACH_SLOW_RATE 0.5f /* degrees per reference 50 ms */
#define NAV_TURN_FINAL_KD 1.0f
#define NAV_TURN_TOLERANCE_DEG 2.0f
#define NAV_TURN_D_BRAKE_FRACTION 0.70f
#define NAV_TURN_MAX_OUTPUT 170.0f
#define NAV_HALF_TURN_KP 3.6f
#define NAV_HALF_TURN_KD 6.0f
#define NAV_HALF_TURN_MAX_OUTPUT 115.0f
/* Apply the old axis coefficient relative to the 2.500 baseline.
 * Position target = baseline pulses/mm * distance_mm * axis scale / 2.500.
 * Each axis ratio is applied once; there is no separate multiplier. */
#define NAV_DISTANCE_SCALE_REFERENCE 2.500f
#ifndef NAV_FORWARD_DISTANCE_SCALE
#define NAV_FORWARD_DISTANCE_SCALE 2.500f
#endif
#ifndef NAV_LATERAL_DISTANCE_SCALE
#define NAV_LATERAL_DISTANCE_SCALE 2.590f
#endif
#define NAV_POSITION_FORWARD_PULSES_PER_MM \
    (CAR_Y_PULSES_PER_MM * NAV_FORWARD_DISTANCE_SCALE / NAV_DISTANCE_SCALE_REFERENCE)
#define NAV_POSITION_LATERAL_PULSES_PER_MM \
    (CAR_X_PULSES_PER_MM * NAV_LATERAL_DISTANCE_SCALE / NAV_DISTANCE_SCALE_REFERENCE)
#define NAV_QR_SPEED 130
/* No ground rings in 3 fresh frames: retreat along the station view's
 * longitudinal axis. One 25 mm step per alignment attempt; 2 attempts total.
 * Generic failure, unstable rings and serial errors do not trigger retreat. */
#ifndef NAV_STATION_NO_RING_RETREAT_ENABLED
#define NAV_STATION_NO_RING_RETREAT_ENABLED 1
#endif
#define NAV_STATION_NO_RING_RETREAT_MM 25.0f
#if NAV_STATION_NO_RING_RETREAT_ENABLED != 0 && NAV_STATION_NO_RING_RETREAT_ENABLED != 1
#error Invalid NAV_STATION_NO_RING_RETREAT_ENABLED
#endif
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
/* N5 uses the normal moving-corner profile, without an extra slow zone.
 * Entry/exit transitions match other bends; endpoint braking stays separate. */
#define NAV_CENTER_CURVE_SPEED NAV_CURVE_SPEED
#define NAV_CENTER_CURVE_BRAKE_MS NAV_ROUTE_RAMP_MS
#define NAV_CENTER_CURVE_RAMP_MS NAV_ROUTE_RAMP_MS
/* Shorten the incoming road edge only when turning 90 degrees at N5. */
#define NAV_CENTER_TURN_APPROACH_SHORTEN_MM 15.0f
#define NAV_TRIM_SPEED 25
/* Road departure needs tighter yaw than the station's 2-degree acceptance.
 * One degree corresponds to about 16 mm lateral error over a 925 mm leg. */
#define NAV_ROAD_HEADING_TOLERANCE_DEG 1.0f
/* Trial correction for the observed ~100 mm short arrival at the raw station.
 * Extend only its last incoming segment; do not change other station routes.
 * Set to 0 to disable, or adjust after measuring the remaining arrival error. */
#define NAV_RAW_APPROACH_EXTRA_MM 0.0f
/* First raw visit: +30 toward raw. Prefer N5 -> N2; detours use
 * their final longitudinal edge. Direction is fixed by the map, never X. */
#define NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM 30.0f
/* Start zone 2, first raw visit only: left, integrated into the road path. */
#define NAV_FIRST_RAW_LATERAL_EXTRA_MM (-40.0f)
/* Return from temp to raw: positive shortens, negative extends the last
 * longitudinal segment. Lateral travel and
 * the initial raw visit stay unchanged. 0 disables this correction. */
#define NAV_TEMP_TO_RAW_SHORTEN_MM 20.0f
/* Temp -> raw only: right in the start-zone-2-to-raw view, integrated in road X. */
#define NAV_TEMP_TO_RAW_LATERAL_EXTRA_MM 30.0f
#endif
