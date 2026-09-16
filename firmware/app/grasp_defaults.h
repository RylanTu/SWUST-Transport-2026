#ifndef GRASP_DEFAULTS_H
#define GRASP_DEFAULTS_H

/* These exact names and raw values are shown on the screen.
 * Angles and push distances use x10; heights, rpm and ms use x1. */
#define GP_D_HOME 549
#define GP_D_RAW 1749
#define GP_D_OFFSET2 170
#define GP_D_OFFSET3 -170
#define GP_D_GRAB1 50
#define GP_D_GRAB2 48
#define GP_D_GRAB3 48
#define GP_D_APPROACH1 0
#define GP_D_APPROACH2 18
#define GP_D_APPROACH3 18
#define GP_D_LIFT 10
#define GP_D_PLATFORM 33
#define GP_D_PUSH1 -1000
#define GP_D_PUSH2 630
#define GP_D_PUSH3 630
#define GP_D_RETRACT -480
#define GP_D_OPEN 440
#define GP_D_CLOSE 0
#define GP_D_SETTLE 500
#define GP_D_LIFT_SPEED 2000
#define GP_D_PUSH_SPEED 1000
#define GP_D_SERVO_MS 300
#define GP_D_MID_HEIGHT 25
#define GP_D_MID_RETRACT 200
#define GP_D_TURN_RETRACT -200
#define GP_D_APPROACH_PUSH 400

#define GP_DEFAULT_VALUES { \
    GP_D_HOME, GP_D_RAW, GP_D_OFFSET2, GP_D_OFFSET3, GP_D_GRAB1, GP_D_GRAB2, GP_D_GRAB3, \
    GP_D_APPROACH1, GP_D_APPROACH2, GP_D_APPROACH3, GP_D_LIFT, GP_D_PLATFORM, \
    GP_D_PUSH1, GP_D_PUSH2, GP_D_PUSH3, GP_D_RETRACT, GP_D_OPEN, GP_D_CLOSE, GP_D_SETTLE, \
    GP_D_LIFT_SPEED, GP_D_PUSH_SPEED, GP_D_SERVO_MS, GP_D_MID_HEIGHT, GP_D_MID_RETRACT, \
    GP_D_TURN_RETRACT, GP_D_APPROACH_PUSH }

#endif
