#ifndef MOTION_STATUS_H
#define MOTION_STATUS_H
enum {
    MOTION_OK=0,
    MOTION_IMU_STALE=1,
    MOTION_POSITION_TIMEOUT=2,
    MOTION_POSITION_FEEDBACK=3
};
unsigned PID_motion_error(void);
unsigned PID_motion_feedback_degraded(void);
void PID_motion_diagnostics(void);
#endif
