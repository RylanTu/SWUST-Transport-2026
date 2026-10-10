#ifndef RAW_GRAB_CONFIG_H
#define RAW_GRAB_CONFIG_H

/* 0: task-order pickup (legacy j..o); 1: first visible pending colour.
 * Colours retain their task-order tray slots; ground placement is unchanged.
 * Mode 1 requires matching vision with the &HH newline request protocol. */
#ifndef RAW_COLOR_FIRST_ENABLED
#define RAW_COLOR_FIRST_ENABLED 1
#endif
#if RAW_COLOR_FIRST_ENABLED != 0 && RAW_COLOR_FIRST_ENABLED != 1
#error Invalid RAW_COLOR_FIRST_ENABLED
#endif

/* CSI full sensor3264x2464 -> uniform fit640x480, 2px side padding.
 * Approximate conversion from old1920x1080 central sensor crop:
 * u_new=2+(912+2.25*u_old)*480/2464; v_new=(692+2.25*v_old)*480/2464.
 * Latest user target: U340, V140. Verify physical grasp alignment. */
#define RAW_IMAGE_CENTER_U 340.0f
#define RAW_IMAGE_CENTER_V 140.0f
#define RAW_DEBUG_READY_PUSH_MM 40
#define RAW_DEBUG_GRAB_HEIGHT_MM 45
#define RAW_DEBUG_LIFT_MAX_MM 135
#define RAW_DEBUG_PUSH_LIMIT_MM 190 /* Relative to ready push40, not wheel edge. */
#define RAW_DEBUG_YAW_COMMAND_DEG 180.0f /* Actual output180. */
#define RAW_DEBUG_PUSH_PULSES_PER_MM 25.465f

/* PID argument vector = matrix * (circle pixel - image target).
 * Default scale follows the existing 70mm-high material conversion.
 * Off-diagonal terms allow camera roll / coupled axes to be calibrated. */
#define RAW_ALIGN_XX_MM_PER_PX 1.5326f
#define RAW_ALIGN_XY_MM_PER_PX 0.0f
#define RAW_ALIGN_YX_MM_PER_PX 0.0f
#define RAW_ALIGN_YY_MM_PER_PX 1.5326f
#define RAW_ALIGN_TOLERANCE_PX 2.0f
#define RAW_ALIGN_CONFIRMATIONS 2
#define RAW_ALIGN_MAX_ROUNDS 20
#define RAW_ALIGN_MAX_STEP_MM 10.0f
#define RAW_ALIGN_MAX_TOTAL_MM 0.0f /* 0 disables cumulative alignment distance limit. */
#define RAW_ALIGN_SPEED 25
#define RAW_ALIGN_SETTLE_MS 500
#define RAW_ALIGN_VISION_TIMEOUT_MS 5000U
#define RAW_ALIGN_PAUSE_TIMEOUT_MS 3000U

#endif
