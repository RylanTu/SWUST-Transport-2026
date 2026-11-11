#ifndef __PID_H
#define __PID_H
#include "stdio.h"	
#include "stm32f4xx_conf.h"
#include "sys.h"
#include "LED.h"
#include "Emm_V5.h"
#include "route_path_profile.h"
#include "motion_status.h"

typedef struct
{
   	float kp, ki, kd; //三个系数
    float error, lastError; //误差、上次误差
    float integral, maxIntegral; //积分、积分限幅
    float output, maxOutput; //输出、输出限幅
}PID;

extern volatile int flag;
extern PID mypid;
extern volatile uint8_t dianji_move_flag;
extern volatile uint8_t PID_control_flag;
extern float fAcc[3], fGyro[3], fAngle[3];
void PID_DIL(float v_x,float v_y,int w,uint32_t time,float target);

void PIDInit(void);
uint8_t PID_move(float v_x,float v_y,int w,uint32_t time,float target,int pid_choose);
//单位是mm
void car_move_distance(float x,float y,int a_in,int speed_in);
void PID_car_move_distance(float x,float y,float angel,float speed);
void PID_car_move_distance_profile(float x,float y,float angle,float speed,
                                  void (*work)(void),uint32_t ramp_ms,uint32_t brake_ms);
int PID_arrival_straight_ready(void);
int PID_arrival_push_ready(void);
void PID_car_move_distance_with_work(float x,float y,float angel,float speed,
                                     void (*work)(void));
uint8_t PID_car_move_curve(float first_x, float first_y,
                           float second_x, float second_y,
                           float radius_mm, float angle, float speed);
uint8_t PID_car_move_curve_with_work(float first_x, float first_y,
                                     float second_x, float second_y,
                                     float radius_mm, float angle, float speed,
                                     void (*work)(void));

/* slow_corner指定减速顶点，0关闭；相邻直线提前减速、过弯后连续提速。 */
uint8_t PID_car_move_path_with_corner(const RoutePathPoint *points,unsigned count,
                                   float radius,float angle,float speed,unsigned slow_corner,
                                   void (*work)(void),void (*arrival)(void));
void PID_set_scan_vertex(unsigned vertex);
void PID_set_finish_zero_only(unsigned enabled);
/* One-shot physical calibration direction, independent of motor travel sign. */
void PID_set_path_calibration_direction(int direction);
void PID_set_path_cancel_forward_right_exit(unsigned cancel);
void PID_set_path_distance_adjustment(float entry_mm,float exit_mm);

void PID_set_overlap_work(void (*work)(void));
void PID_set_departure_parallel(void);
void PID_set_prepare_poll(int (*poll)(void));
void PID_set_arrival_work(void (*work)(void),uint32_t lead_ms);
uint8_t PID_car_move_path_with_work(const RoutePathPoint *points,unsigned count,
                                   float radius,float angle,float speed,
                                   void (*work)(void),void (*arrival)(void));

#endif
void PID_flow_test_status(float *x,float *y,unsigned *degraded);

void PID_stop_trace_dump(void);

void PID_test_log(const char *format,...);
