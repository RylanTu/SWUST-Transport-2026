#ifndef ARM_HOME_CONFIG_H
#define ARM_HOME_CONFIG_H
/* Low-speed sensorless homing. Initial current thresholds must be verified
 * on the real loaded mechanism; premature stall is NOT a proven hard stop.
 * Parameters are written to RAM only, never saved to driver flash. */
#define ARM_HOME_SPEED_RPM 30
#define ARM_HOME_STALL_SPEED_RPM 5
#define ARM_HOME_STALL_CURRENT_MA 1500
#define ARM_HOME_STALL_TIME_MS 200
#define ARM_HOME_TIMEOUT_MS 12000U
#define ARM_HOME_LIFT_DIRECTION 1
#define ARM_HOME_PUSH_DIRECTION 1
#endif
