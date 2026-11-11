#ifndef __PWM_H
#define __PWM_H

// 定义伺服机构参数结构体
typedef struct {
    float start_angle;    	//从什么角度开始
    float target_angle;	  	//目标是旋转多少角度
    float current_angle;  	//当前的角度是多少
    int moving_flag;    // 插值更新标志，1: 正在运动；0: 空闲
    int t;            // 时间变量，用于插值计算
	int time;		  //整个插值运动所需的时间
    void (*SetServoAngle)(float angle);  // 设置当前角度的函数指针
} Servo_t;

void PWM_Init(void);
void PWM_SetCompare2(uint16_t Compare);
void PWM_SetCompare3(uint16_t Compare);
void PWM_SetCompare4(uint16_t Compare);


void set_zhuashou_he(void);
void set_zhuashou_kai(void);
/* 所有舵机接口角度都为实际输出角，不加偏置。 */
void set_yuantai_Angle(float target, float time);
void set_yuantai_rate(float target, float rate);
void arm_place_yaw(float target);
void set_yuantai_calibration_angle(float target);
/* PWM插值角，单位为度；不是舵机实际角度回读。必须显式声明浮点返回类型。 */
float arm_yaw_estimated_deg(void);
int yuantai_motion_done(void);
int arm_yaw_outside_tray(void);
uint32_t pwm_millis(void);
uint32_t pwm_sample_millis(void);
int wukuaipingtai_motion_done(void);
void set_zhuashou_Angle(float target_abs, float speed);
void zhuashou_start_angle(float target, unsigned duration_ms);
int zhuashou_motion_done(void);
void zhuashou_hold_current(void);
void set_wukuaipingtai_Angle(float target_abs, float speed);
void set_wukuaipingtai_weizhi(int pos);
void set_wukuaipingtai_after_arm_yaw(int pos,float physical_angle);

int arm_axes_motion_done(void);
uint32_t arm_yaw_last_motion_ms(void);
void arm_yaw_path_sample(float angle);
void arm_tray_transition(float push,float yaw,float target_yaw,float edge,uint16_t push_speed,int departing);
void arm_wait_push(void);
void arm_wait_lift(void);

int move_all(float target_pos, uint16_t speed, uint8_t accel,float target_pos1, uint16_t speed1, uint8_t accel1,float target, float speed_of_yuntai);
int move_all1(float target_pos, uint16_t speed, uint8_t accel,float target_pos1, uint16_t speed1, uint8_t accel1,float target, float speed_of_yuntai);
#endif
