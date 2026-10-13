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
void PID_DIL(int v_x,int v_y,int w,uint32_t time,float target);

void PIDInit(void);
uint8_t PID_move(int v_x,int v_y,int w,uint32_t time,float target,int pid_choose);
//单位是mm
void car_move_distance(float x,float y,int a_in,int speed_in);
void PID_car_move_distance(float x,float y,float angel,float speed);
void PID_car_move_distance_with_work(float x,float y,float angel,float speed,
                                     void (*work)(void));
uint8_t PID_car_move_curve(float first_x, float first_y,
                           float second_x, float second_y,
                           float radius_mm, float angle, float speed);
uint8_t PID_car_move_curve_with_work(float first_x, float first_y,
                                     float second_x, float second_y,
                                     float radius_mm, float angle, float speed,
                                     void (*work)(void));

/* slow_corner is a reduced-speed vertex; zero disables the corner override.
 * Adjacent lines decelerate/accelerate continuously around that corner. */
uint8_t PID_car_move_path_with_corner(const RoutePathPoint *points,unsigned count,
                                   float radius,float angle,float speed,unsigned slow_corner,
                                   void (*work)(void),void (*arrival)(void));
void PID_set_scan_vertex(unsigned vertex);
void PID_set_overlap_work(void (*work)(void));
void PID_set_arrival_work(void (*work)(void),uint32_t lead_ms);
uint8_t PID_car_move_path_with_work(const RoutePathPoint *points,unsigned count,
                                   float radius,float angle,float speed,
                                   void (*work)(void),void (*arrival)(void));

#endif