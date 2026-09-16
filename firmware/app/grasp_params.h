#ifndef GRASP_PARAMS_H
#define GRASP_PARAMS_H
#include <stdint.h>
#include "grasp_defaults.h"

#ifndef GRASP_TUNING_ENABLED
#define GRASP_TUNING_ENABLED 1
#endif
enum { GP_HOME, GP_RAW, GP_OFFSET2, GP_OFFSET3, GP_GRAB1, GP_GRAB2, GP_GRAB3,
 GP_APPROACH1, GP_APPROACH2, GP_APPROACH3, GP_LIFT, GP_PLATFORM, GP_PUSH1, GP_PUSH2,
 GP_PUSH3, GP_RETRACT, GP_OPEN, GP_CLOSE, GP_SETTLE, GP_LIFT_SPEED, GP_PUSH_SPEED,
 GP_SERVO_MS, GP_MID_HEIGHT, GP_MID_RETRACT, GP_TURN_RETRACT, GP_APPROACH_PUSH, GP_COUNT };
typedef struct { int32_t value[GP_COUNT]; } GraspValues;
typedef struct { uint32_t magic,version,sequence; GraspValues values; uint32_t crc,commit; } GraspRecord;
typedef struct {
 GraspValues saved,draft;
 uint16_t sequence,token,ticks;
 uint8_t active,busy,reference_valid,param,position,state,phase,action,dirty;
 uint8_t last_zone; uint32_t last_mask;
 float target_push,target_height;
} GraspState;
extern GraspState grasp;
extern const char * const gp_names[GP_COUNT];
extern const char * const gp_keys[GP_COUNT];
extern const int32_t gp_min[GP_COUNT],gp_max[GP_COUNT],gp_scale[GP_COUNT],gp_step[GP_COUNT];
void gp_defaults(GraspValues *v);
int gp_valid(const GraspValues *v);
int gp_adjust(GraspValues *v,unsigned param,int32_t delta);
uint32_t gp_crc(const GraspRecord *r);
int gp_record_valid(const GraspRecord *r);
int gp_record_newer(uint32_t a,uint32_t b);
void gp_format_value(unsigned param,const GraspValues *values,char *output,unsigned size);
int32_t grasp_value(unsigned param);
float grasp_raw_angle(unsigned position);
void grasp_init(void);
void grasp_request(uint16_t sequence,uint16_t action,uint8_t position,uint32_t step);
int grasp_tick(void);
void grasp_open(void);
void grasp_close(void);
void grasp_axes_read(float *push,float *height);
void grasp_axes_commit(float push,float height);
void grasp_axes_zero(void);
#endif
