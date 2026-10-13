#ifndef NAVIGATION_CONFIG_H
#define NAVIGATION_CONFIG_H
#include "robot_build_config.h"
#include "../drivers/motor/car_xy_scale.h"
#include "navigation_ratio_test.h"
/* Standalone chassis distance test. 0: competition; 1: manual test.
 * Each move waits for the screen Start button handshake.
 * Direction: 0=all four, 1=forward, 2=backward, 3=left, 4=right. */
#if NAV_RATIO_TEST_MODE
#undef NAV_DISTANCE_TEST_MODE
#define NAV_DISTANCE_TEST_MODE 0
#endif
#ifndef NAV_DISTANCE_TEST_MODE
#define NAV_DISTANCE_TEST_MODE 0
#endif
#define NAV_DISTANCE_TEST_DIRECTION 0
extern const float NAV_DISTANCE_TEST_DISTANCE_MM;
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
#define NAV_TEMP_ROAD_INSET_MM 30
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
/* Final parking entry only, relative to the current vehicle heading.
 * Forward is positive; left is converted to negative lateral motion. */
extern const float NAV_PARK_FORWARD_EXTRA_MM;
extern const float NAV_PARK_LEFT_EXTRA_MM;
extern const float NAV_WORLD_X_SIGN;
extern const float NAV_WORLD_Y_SIGN;
/* 0: original timed velocity + heading PID; 1: experimental rolling
 * absolute wheel targets + heading PID. Stationary turns stay unchanged. */
#if NAV_TRANSLATION_CONTROL_MODE != 0 && NAV_TRANSLATION_CONTROL_MODE != 1
#error Invalid NAV_TRANSLATION_CONTROL_MODE
#endif
/* Must match the chassis drivers' subdivision: 16 -> 3200 pulses/rev. */
extern const float NAV_POSITION_PULSES_PER_REV;
extern const int NAV_POSITION_LOOKAHEAD_MS;
extern const int NAV_POSITION_START_TIMEOUT_MS;
extern const int NAV_POSITION_FINISH_TIMEOUT_MS;
extern const int NAV_POSITION_FINISH_RETRIES;
/* About 3 mm in the existing wheel-distance conversion. */
extern const float NAV_POSITION_TOLERANCE_PULSES;
/* Fresh wheel feedback + valid heading: warn and advance after the deadline. */
extern const int NAV_POSITION_FEEDBACK_STALE_MS;
extern const float NAV_POSITION_CATCHUP_MS;
extern const float NAV_POSITION_CATCHUP_MAX_RPM;
/* Independent speed boosts can compete with IMU yaw correction.
 * Default off: maintain wheel speed ratios from the chassis mixer. */
#if NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED != 0 && NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED != 1
#error Invalid NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED
#endif
extern const int NAV_ROUTE_SPEED;
extern const int NAV_START_SPEED;
extern const int NAV_DOCK_SPEED;
/* 1: leave temp facing -180 and reverse road commands; 0: return to yaw0. */
#if NAV_TEMP_REVERSE_DEPARTURE_ENABLED != 0 && NAV_TEMP_REVERSE_DEPARTURE_ENABLED != 1
#error Invalid NAV_TEMP_REVERSE_DEPARTURE_ENABLED
#endif
/* Softer route acceleration; integrated distance and peak speed preserved. */
extern const int NAV_ROUTE_RAMP_MS;
/* Endpoint braking only; corner transitions share the acceleration ramp. */
extern const int NAV_ROUTE_BRAKE_MS;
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
extern const float NAV_HEADING_KP;
extern const float NAV_HEADING_KD;
extern const float NAV_HEADING_D_FILTER_ALPHA;
extern const float NAV_HEADING_MAX_OUTPUT;
/* Rotation parameters are independent of translation heading PID. */
/* 1: original-engine rotation parameters and unfiltered discrete PID.
 * 0: saved optimized profile. Translation uses its independent controller. */
#if NAV_TURN_LEGACY_PROFILE != 0 && NAV_TURN_LEGACY_PROFILE != 1
#error Invalid NAV_TURN_LEGACY_PROFILE
#endif
extern const float NAV_TURN_TOLERANCE_DEG;
extern const float NAV_TURN_D_FILTER_ALPHA;
extern const float NAV_TURN_BRAKE_ZONE_DEG;
extern const float NAV_TURN_APPROACH_MIN_OUTPUT;
extern const float NAV_TURN_APPROACH_SLOW_RATE;
extern const float NAV_TURN_D_BRAKE_FRACTION;
#if NAV_TURN_LEGACY_PROFILE
/* Original Hardware/pid.c: normal post-move output limit is 230.
 * Initial PIDInit limit was 180; use explicit limits instead of inheritance. */
extern const int NAV_TURN_ACCELERATION;
extern const float NAV_TURN_KP;
extern const float NAV_TURN_KD;
extern const float NAV_TURN_MAX_OUTPUT;
extern const float NAV_HALF_TURN_KP;
extern const float NAV_HALF_TURN_KD;
extern const float NAV_HALF_TURN_MAX_OUTPUT;
extern const float NAV_TURN_FINAL_KP;
extern const float NAV_HALF_TURN_FINAL_KP;
extern const float NAV_TURN_FINAL_KI;
extern const float NAV_TURN_FINAL_KD;
extern const float NAV_TURN_FINAL_MAX_OUTPUT;
extern const float NAV_HALF_TURN_FINAL_MAX_OUTPUT;
#else
extern const int NAV_TURN_ACCELERATION;
extern const float NAV_TURN_KP;
extern const float NAV_TURN_KD;
/* Turn-only approach: brake near the target, without creeping outside it. */
extern const float NAV_TURN_FINAL_KD;
extern const float NAV_TURN_FINAL_KI;
extern const float NAV_TURN_FINAL_MAX_OUTPUT;
extern const float NAV_HALF_TURN_FINAL_MAX_OUTPUT;
#define NAV_TURN_FINAL_KP NAV_TURN_KP
#define NAV_HALF_TURN_FINAL_KP NAV_HALF_TURN_KP
extern const float NAV_TURN_MAX_OUTPUT;
extern const float NAV_HALF_TURN_KP;
extern const float NAV_HALF_TURN_KD;
extern const float NAV_HALF_TURN_MAX_OUTPUT;
#endif
/* Apply the old axis coefficient relative to the 2.500 baseline.
 * Position target = baseline pulses/mm * distance_mm * axis scale / 2.500.
 * Each axis ratio is applied once; there is no separate multiplier. */
extern const float NAV_DISTANCE_SCALE_REFERENCE;
#if NAV_RATIO_TEST_MODE
#undef NAV_FORWARD_DISTANCE_SCALE
#undef NAV_LATERAL_DISTANCE_SCALE
/* Fixed reference keeps the timed RPM/mm unit conversion unchanged.
 * It is not an empirical multiplier: test pulse targets use CAR_X/Y directly. */
#define NAV_FORWARD_DISTANCE_SCALE NAV_DISTANCE_SCALE_REFERENCE
#define NAV_LATERAL_DISTANCE_SCALE NAV_DISTANCE_SCALE_REFERENCE
#define NAV_POSITION_FORWARD_PULSES_PER_MM CAR_Y_PULSES_PER_MM
#define NAV_POSITION_LATERAL_PULSES_PER_MM CAR_X_PULSES_PER_MM
#else
#ifndef NAV_FORWARD_DISTANCE_SCALE
extern const float NAV_FORWARD_DISTANCE_SCALE;
#endif
#ifndef NAV_LATERAL_DISTANCE_SCALE
extern const float NAV_LATERAL_DISTANCE_SCALE;
#endif
#define NAV_POSITION_FORWARD_PULSES_PER_MM \
    (CAR_Y_PULSES_PER_MM * NAV_FORWARD_DISTANCE_SCALE / NAV_DISTANCE_SCALE_REFERENCE)
#define NAV_POSITION_LATERAL_PULSES_PER_MM \
    (CAR_X_PULSES_PER_MM * NAV_LATERAL_DISTANCE_SCALE / NAV_DISTANCE_SCALE_REFERENCE)
#endif
extern const int NAV_QR_SPEED;
/* Along-route scan window: normal cruise before entering, no QR stop.
 * Ramps anticipate entry so the speed is already capped at the boundary. */
extern const float NAV_QR_SLOW_BEFORE_MM;
extern const float NAV_QR_SLOW_AFTER_MM;
/* Special vertex for a separate route departing from the QR point. */
#define NAV_QR_AT_START_VERTEX 255U
/* No ground rings in 3 fresh frames: retreat along the station view's
 * longitudinal axis. One 25 mm step per alignment attempt; 2 attempts total.
 * Generic failure, unstable rings and serial errors do not trigger retreat. */
extern const float NAV_STATION_NO_RING_RETREAT_MM;
#if NAV_STATION_NO_RING_RETREAT_ENABLED != 0 && NAV_STATION_NO_RING_RETREAT_ENABLED != 1
#error Invalid NAV_STATION_NO_RING_RETREAT_ENABLED
#endif
extern const int NAV_COARSE_ALIGN_SPEED;
extern const int NAV_FINE_ALIGN_SPEED;
/* 100 mm radius keeps the curve centre within 30 mm of either road centreline
 * at a 90-degree junction. The nominal 400 mm lane and 300 mm vehicle leave
 * 50 mm centre allowance; this reserves over 20 mm for tracking error. */
extern const float NAV_CURVE_RADIUS_MM;
/* Mid-arc offset normal to the planned path, in mm. Positive moves toward
 * the inside of each turn; negative moves outside. Offset fades smoothly
 * to zero at both arc joins, preserving straight lines and endpoints. */
extern const float NAV_CURVE_TRACK_OFFSET_MM;
/* Slow only the rounded road bends; straights retain full route speed. */
extern const int NAV_CURVE_SPEED;
/* N5 shares the 100 RPM cap; softer transitions without stopping. */
#define NAV_CENTER_CURVE_SPEED NAV_CURVE_SPEED
extern const int NAV_CENTER_CURVE_BRAKE_MS;
extern const int NAV_CENTER_CURVE_RAMP_MS;
/* Shorten the incoming road edge only when turning 90 degrees at N5. */
extern const float NAV_CENTER_TURN_APPROACH_SHORTEN_MM;
extern const int NAV_TRIM_SPEED;
/* Road departure needs tighter yaw than the station's 2-degree acceptance.
 * One degree corresponds to about 16 mm lateral error over a 925 mm leg. */
extern const float NAV_ROAD_HEADING_TOLERANCE_DEG;
extern const float NAV_STATION_HEADING_TOLERANCE_DEG;
/* Three-ring alignment only: small I in degree correction per degree-second. */
extern const float NAV_STATION_LINE_KI;
extern const float NAV_STATION_LINE_I_MAX_DEG;
extern const float NAV_STATION_LINE_I_ACTIVE_DEG;
/* Trial correction for the observed ~100 mm short arrival at the raw station.
 * Extend only its last incoming segment; do not change other station routes.
 * Set to 0 to disable, or adjust after measuring the remaining arrival error. */
/* A/B test: 1 applies raw-station X/Y offsets; 0 disables only these offsets.
 * Road inset, corner shortening, parking offsets and distance scales stay active. */
#if NAV_RAW_ROUTE_COMP_ENABLED != 0 && NAV_RAW_ROUTE_COMP_ENABLED != 1
#error Invalid NAV_RAW_ROUTE_COMP_ENABLED
#endif
/* Independent raw-arrival left/right switch, also effective in ratio mode.
 * 0 removes start1/start2/return lateral corrections only.
 * Road inset, parking, corner and forward/backward settings stay unchanged. */
#if NAV_RAW_LATERAL_COMP_ENABLED != 0 && NAV_RAW_LATERAL_COMP_ENABLED != 1
#error Invalid NAV_RAW_LATERAL_COMP_ENABLED
#endif
extern const float NAV_RAW_APPROACH_EXTRA_MM;
/* First raw visit: +30 toward raw. Prefer N5 -> N2; detours use
 * their final longitudinal edge. Direction is fixed by the map, never X. */
extern const float NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM;
/* Start zone 2, first raw visit only: left, integrated into the road path. */
/* Start1 first raw arrival: left60 when viewed from start2 toward raw. */
extern const float NAV_START1_FIRST_RAW_LATERAL_EXTRA_MM;
extern const float NAV_FIRST_RAW_LATERAL_EXTRA_MM;
/* Return from temp to raw: positive shortens, negative extends the last
 * longitudinal segment. Lateral travel and
 * the initial raw visit stay unchanged. 0 disables this correction. */
extern const float NAV_TEMP_TO_RAW_SHORTEN_MM;
/* Temp -> raw only: right in the start-zone-2-to-raw view, integrated in road X. */
extern const float NAV_TEMP_TO_RAW_LATERAL_EXTRA_MM;
/* Raw -> rough only: shorten its final longitudinal approach by 30 mm. */
extern const float NAV_RAW_TO_ROUGH_SHORTEN_MM;
#endif
