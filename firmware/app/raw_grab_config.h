#ifndef RAW_GRAB_CONFIG_H
#define RAW_GRAB_CONFIG_H
#include "robot_build_config.h"

/* 0按任务顺序取料；1先取可见待取颜色。车上槽位仍按任务码分配，1需视觉支持&HH协议。 */
#if RAW_COLOR_FIRST_ENABLED != 0 && RAW_COLOR_FIRST_ENABLED != 1
#error Invalid RAW_COLOR_FIRST_ENABLED
#endif

/* 原始3264×2464画面等比例缩为640×480，两侧留2像素；目标坐标以当前标定为准。 */
extern const float RAW_IMAGE_CENTER_U;
extern const float RAW_IMAGE_CENTER_V;
extern const int RAW_DEBUG_READY_PUSH_MM;
extern const int RAW_DEBUG_GRAB_HEIGHT_MM;
extern const int RAW_DEBUG_LIFT_MAX_MM;
extern const int RAW_DEBUG_PUSH_LIMIT_MM;
extern const float RAW_DEBUG_YAW_COMMAND_DEG;
extern const float RAW_DEBUG_PUSH_PULSES_PER_MM;

/* 旧像素微调矩阵：毫米位移=矩阵×圆心与目标的像素差；非对角项用于相机倾斜造成的轴耦合。 */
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
