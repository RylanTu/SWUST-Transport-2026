#ifndef RAW_GRAB_CONFIG_H
#define RAW_GRAB_CONFIG_H
#include "robot_build_config.h"

/* 0: task-order pickup (legacy j..o); 1: first visible pending colour.
 * Colours retain their task-order tray slots; ground placement is unchanged.
 * Mode 1 requires matching vision with the &HH newline request protocol. */
#if RAW_COLOR_FIRST_ENABLED != 0 && RAW_COLOR_FIRST_ENABLED != 1
#error Invalid RAW_COLOR_FIRST_ENABLED
#endif

/* CSI full sensor3264x2464 -> uniform fit640x480, 2px side padding.
 * Approximate conversion from old1920x1080 central sensor crop:
 * u_new=2+(912+2.25*u_old)*480/2464; v_new=(692+2.25*v_old)*480/2464.
 * Latest user target: U340, V140. Verify physical grasp alignment. */
extern const float RAW_IMAGE_CENTER_U;
extern const float RAW_IMAGE_CENTER_V;
extern const int RAW_DEBUG_READY_PUSH_MM;
extern const int RAW_DEBUG_GRAB_HEIGHT_MM;
extern const int RAW_DEBUG_LIFT_MAX_MM;
extern const int RAW_DEBUG_PUSH_LIMIT_MM;
extern const float RAW_DEBUG_YAW_COMMAND_DEG;
extern const float RAW_DEBUG_PUSH_PULSES_PER_MM;

/* PID argument vector = matrix * (circle pixel - image target).
 * Default scale follows the existing 70mm-high material conversion.
 * Off-diagonal terms allow camera roll / coupled axes to be calibrated. */
extern const float RAW_ALIGN_XX_MM_PER_PX;
extern const float RAW_ALIGN_XY_MM_PER_PX;
extern const float RAW_ALIGN_YX_MM_PER_PX;
extern const float RAW_ALIGN_YY_MM_PER_PX;
extern const float RAW_ALIGN_TOLERANCE_PX;
extern const int RAW_ALIGN_CONFIRMATIONS;
extern const int RAW_ALIGN_MAX_ROUNDS;
extern const float RAW_ALIGN_MAX_STEP_MM;
extern const float RAW_ALIGN_MAX_TOTAL_MM;
extern const int RAW_ALIGN_SPEED;
extern const int RAW_ALIGN_SETTLE_MS;
extern const int RAW_ALIGN_VISION_TIMEOUT_MS;
extern const int RAW_ALIGN_PAUSE_TIMEOUT_MS;

#endif
