#include "stm32f4xx.h"                  // 设备寄存器头文件。
#include "Emm_V5.h"

#include "../SYSTEM/delay/delay.h"
#include "OLED.h"
#include "math.h"
#include "car_xy_steps.h"
#include "robot_config.h"
#include "PWM.h"
#include "Serial.h"

/* 距离标定和四轮向量映射共用于同步双轴位置移动。 */

int  car_move_speed = 50;
int  a1 = 70;
int  a  = 230;
static float pingtui_distance = 0.0f;
static float current_pos = 0.0f;
static float current_pos1 = 0.0f;  //升降的位置
/* 松爪诊断目标使用编码器累计坐标，不能将软件计时完成当成到位。
 * 建立基准后累计实际下发的脉冲，避免每段用滞后反馈重置目标。 */
uint32_t arm_position_timed_snapshot(uint8_t addr,int32_t *position,uint32_t *received_ms);
static double lift_encoder_target;
static unsigned lift_reference_state; /* 0待建立，1有效，2缺失；重新建立机械基准才复位。 */

static int lift_fresh_sample(int32_t *position,uint32_t *received,uint32_t *sequence)
{
    uint32_t old=arm_position_timed_snapshot(5,position,received);
    Emm_V5_Read_Sys_Params(5,S_CPOS);
    delay_ms1(10);
    *sequence=arm_position_timed_snapshot(5,position,received);
    return *sequence && *sequence!=old &&
           (uint32_t)(pwm_sample_millis()-*received)<100U;
}
static void lift_reference_prepare(void)
{
    int32_t position;uint32_t received,sequence;
    if(lift_reference_state) return;
    lift_reference_state=2;
    if(lift_fresh_sample(&position,&received,&sequence)) {
        lift_encoder_target=position;
        lift_reference_state=1;
    }
}
/* 放料高度仅诊断，不拦截开爪、不延长到位等待、更不改变底盘流程。
 * 查询一次后预留10ms收包；丢包、过期或高度误差都只写前台日志。
 * 接收时间不等同驱动采样时间，未得到新样本不能称为已到位。 */
int arm_lift_release_ready(void)
{
    uint32_t seq,received,old;int32_t position;
    float error=0;int valid,ready;
    old=arm_position_timed_snapshot(5,&position,&received);
    Emm_V5_Read_Sys_Params(5,S_CPOS);
    delay_ms1(10);
    seq=arm_position_timed_snapshot(5,&position,&received);
    valid=lift_reference_state==1 && seq && seq!=old &&
          (uint32_t)(pwm_sample_millis()-received)<100U;
    if(lift_reference_state==1)
        error=(float)((position-lift_encoder_target)*DYNAMIC_GRASP_ENCODER_PULSES_PER_REV/(65536.0*80.0));
    ready=valid && fabsf(error)<=0.5f;
    Serial_Printf("~RELEASE:L%.2f:ERR%.2f:VALID%d:READY%d:AGE%lu\n",current_pos1,error,valid,ready,
                  (unsigned long)(pwm_sample_millis()-received));
    return ready;
}

/* 连续模式退出后用实际反馈对齐旧位置接口，禁止用尚未到达的目标续算相对步数。 */
void arm_adopt_feedback_position(float push,float lift)
{
    current_pos=push;
    current_pos1=lift;
    lift_reference_state=0;
}
/* 人工确认升降基准时，只登记升降；绝不猜测或改写前推坐标。 */
void arm_adopt_lift_position(float lift)
{
    current_pos1=lift;
    lift_reference_state=0;
}

/* 人工实测前推基准，不移动机构，也不修改升降累计坐标。 */
void arm_adopt_push_position(float push)
{
    current_pos=push;
}
double car_move_delay(float distance,uint16_t a_of_car,uint16_t speed_of_car,uint8_t direct);
double shengjiang_move_delay(float quanshu,uint16_t a,uint16_t speed);
void change_A(int a_in);
void change_SNA1(int a,int speed);

void car_move(int v_x,int v_y,int w)
{
    static const uint8_t address[4]={2,1,3,4};
    static const uint8_t positive_direction[4]={0,1,0,1};
    int wheel_speed[4]={v_x+v_y-w,-v_x+v_y+w,-v_x+v_y-w,v_x+v_y+w};
    unsigned i;
    for(i=0;i<4;i++) {
        int value=wheel_speed[i];
        uint8_t direction=value<0 ? 1-positive_direction[i]:positive_direction[i];
        Emm_V5_Vel_Control(address[i],direction,value<0 ? -value:value,a,true);
        /* CAN scheduler enforces command spacing without blocking TIM4. */
    }
    Emm_V5_Synchronous_motion(0);
}

//输入为x轴需要移动的距离,单位是mm
void car_move_distance_x(float x)
{
	int speed[5];
	int dt=5;
	int v_x;
	int quanshu = (int)(ABS(x) * CAR_X_PULSES_PER_MM); //横移距离换算为位置脉冲
	if (ABS(x) < 0.01f)
	{
		return;
	}
    v_x = car_move_speed*x/ABS(x);
	speed[1] = +v_x ;
	speed[2] = -v_x ;
	speed[3] = -v_x ;
	speed[4] = +v_x ;
	if(speed[1]>=0){
		Emm_V5_Pos_Control(2, 0, speed[1], a1, quanshu,false,true);//正向
	}
	else{
	    Emm_V5_Pos_Control(2, 1, -speed[1], a1, quanshu,false,true);
	}
	delay_ms(dt);
	if(speed[2]>=0){
		Emm_V5_Pos_Control(1, 1, speed[2], a1,quanshu,false, true);//正向
	}
	else{
	    Emm_V5_Pos_Control(1, 0, -speed[2], a1,quanshu,false,true);
	}
	delay_ms(dt);
	if(speed[3]>=0){
		Emm_V5_Pos_Control(3, 0, speed[3], a1, quanshu,false,true);//正向
	}
	else{
	    Emm_V5_Pos_Control(3, 1, -speed[3], a1, quanshu,false,true);
	}
	delay_ms(dt);
	if(speed[4]>=0){
		Emm_V5_Pos_Control(4, 1, speed[4], a1, quanshu,false,true);//正向
	}
	else{
	    Emm_V5_Pos_Control(4, 0, -speed[4], a1, quanshu,false,true);
	}
	delay_ms(dt);
	Emm_V5_Synchronous_motion(0x00);
}

//输入为y轴需要移动的距离,单位是mm
void car_move_distance_y(float y)
{
	int speed[5];
	int dt=5;
	int v_y;
	int quanshu = (int)(ABS(y) * CAR_Y_PULSES_PER_MM); //前后距离换算为位置脉冲
	if (ABS(y) < 0.01f)
	{
		return;
	}
    v_y = car_move_speed*y/ABS(y);
	speed[1] = v_y;
	speed[2] = v_y;
	speed[3] = v_y;
	speed[4] = v_y;
	if(speed[1]>=0){
		Emm_V5_Pos_Control(2, 0, speed[1], a1, quanshu,false,true);//正向
	}
	else{
	    Emm_V5_Pos_Control(2, 1, -speed[1], a1, quanshu,false,true);
	}
	delay_ms(dt);
	if(speed[2]>=0){
		Emm_V5_Pos_Control(1, 1, speed[2], a1,quanshu,false, true);//正向
	}
	else{
	    Emm_V5_Pos_Control(1, 0, -speed[2], a1,quanshu,false, true);
	}
	delay_ms(dt);
	if(speed[3]>=0){
		Emm_V5_Pos_Control(3, 0, speed[3], a1, quanshu,false,true);//正向
	}
	else{
	    Emm_V5_Pos_Control(3, 1, -speed[3], a1, quanshu,false, true);
	}
	delay_ms(dt);
	if(speed[4]>=0){
		Emm_V5_Pos_Control(4, 1, speed[4], a1, quanshu,false,true);//正向
	}
	else{
	    Emm_V5_Pos_Control(4, 0, -speed[4], a1, quanshu,false,true);
	}
	delay_ms(dt);
	Emm_V5_Synchronous_motion(0x00);
}

/* 底盘两轴使用驱动器相对位置模式，不按速度指令执行时长推算距离。 */
void car_move_xy_position(float forward_mm,float lateral_mm,uint16_t accel,uint16_t speed)
{
	static const uint8_t address[4] = {2,1,3,4};
	static const uint8_t positive_direction[4] = {0,1,0,1};
	CarXYSteps steps;
	uint8_t i;
	if (forward_mm != forward_mm || lateral_mm != lateral_mm ||
	    fabsf(forward_mm) > 1000.0f || fabsf(lateral_mm) > 1000.0f ||
	    !accel || !speed) return;
	steps = car_xy_steps(forward_mm,lateral_mm);
	if (!steps.longest) return;
    for(i=0;i<4;i++) {
        int32_t value=steps.wheel[i];
        uint8_t direction=value<0 ? 1-positive_direction[i]:positive_direction[i];
        uint32_t pulses=value<0 ? (uint32_t)(-value):(uint32_t)value;
        /* 按各轮行程匹配到达时间，零行程轮也发送指令清掉旧暂存目标。 */
        uint16_t wheel_speed=(uint16_t)fmaxf(1,roundf((float)speed*pulses/steps.longest));
        Emm_V5_Pos_Control(address[i],direction,wheel_speed,accel,pulses,false,true);
        delay_ms(5);
    }
	Emm_V5_Synchronous_motion(0x00);
	/* 等待最长车轮的梯形运动时间；下一次视觉读数验证底盘实际位置。 */
	car_move_delay((float)steps.longest/CAR_Y_PULSES_PER_MM,accel,speed,1);
	/* 新鲜视觉回复确认画面稳定。 */
}










/* 软件指令位置，不是实测编码器位置。 */
float arm_push_command_position(void) { return current_pos; }
float arm_lift_command_position(void) { return current_pos1; }

double shengjiang_control(int target_pos, uint16_t speed, uint8_t accel)
{
	if(target_pos >=135.0f){
		target_pos =135.0f;
	}
	if (target_pos <0.0f){
        OLED_ShowString(1, 1, "error:OUT");
        while(1){}
    }
	if (target_pos == current_pos1) return 0.0;
	delay_ms1(10);//放置堵塞can通信
	   // 计算需要移动的距离和方向
	float move_distance = target_pos - current_pos1;
    uint8_t dir = (move_distance > 0) ? 0 : 1;

    // 计算需要的脉冲数（取绝对值）
    uint32_t pulses = (uint32_t)(ABS(move_distance) * 80);

    // 执行运动控制
	if(target_pos != current_pos1){
		lift_reference_prepare();
        Emm_V5_Pos_Control(5, dir, speed, accel, pulses, false, false);
        if(lift_reference_state==1) {
            lift_encoder_target+=(dir ? -1.0:1.0)*pulses*65536.0/DYNAMIC_GRASP_ENCODER_PULSES_PER_REV;
        }
	}
    /* 这里只返回预计时长；放料另以编码器验收。 */

    // 更新当前位置
    current_pos1 = target_pos;
	return shengjiang_move_delay(1.0f*pulses, accel, speed);
}


/*
	dir = 0时，向前运动；标定后的绝对软件坐标允许到250mm
	dir = 1时，向后运动，但绝对目标不能小于0mm
	25.465脉冲大概对应1mm
	以最高处为基准
	滑道最长
*/
/* 共用脉冲发送，由调用入口分别验证正式行程或限位探索步长。 */
static double push_position_execute(float target_pos, uint16_t speed, uint8_t accel)
{
	if (fabsf(target_pos - current_pos) < 0.01f) return 0.0;
	delay_ms1(10);//放置堵塞can通信
	   // 计算需要移动的距离和方向
    float move_distance = target_pos - current_pos;
    uint8_t dir = (move_distance > 0) ? 0 : 1; // 0=向前(上升), 1=向后(下降)

    // 计算需要的脉冲数（取绝对值）
    uint32_t pulses = (uint32_t)(fabs(move_distance) * 25.465f);

    // 执行运动控制
	if(target_pos != current_pos){
		Emm_V5_Pos_Control(6, dir, speed, accel, pulses, false, false);
	}
    /* 这里只返回预计时长；放料另以编码器验收。 */

    // 更新当前位置
    current_pos = target_pos;
	return shengjiang_move_delay(1.0f*pulses, accel, speed);
}

double pingtui_control(float target_pos, uint16_t speed, uint8_t accel)
{
    if (target_pos != target_pos || target_pos > 200.0f || target_pos < 0.0f){
        OLED_ShowString(1, 1, "error:OUT");
        while(1){}
    }
    return push_position_execute(target_pos,speed,accel);
}

/* 限位探索：999.9是Pxxxx报文上限，不是机械范围；不自动触边。 */
double arm_push_limit_step(float target_pos)
{
    if (!isfinite(target_pos) || !isfinite(current_pos) || target_pos<0.0f || target_pos>999.9f ||
        fabsf(target_pos-current_pos)>20.001f) return -1.0;
    return push_position_execute(target_pos,100,100);
}



/*
	//0代表x轴
	//1代表y轴
	根据输入的速度和加速度和路程
	delay一定的时间，用来空过两个连续的位置坐标指令
	放置前后指令的覆盖
*/
double car_move_delay(float distance,uint16_t a_of_car,uint16_t speed_of_car,uint8_t direct)
{
	if(a_of_car == 0){a_of_car = 256;}
	double quanshu = 0;
	if(direct == 0){
		quanshu = ABS(distance) * CAR_X_PULSES_PER_MM;
	}else{
		quanshu = ABS(distance) * CAR_Y_PULSES_PER_MM;
	}
	double quanshu_fenjie = 320 * pow(speed_of_car,2)/(a_of_car * 6);
	double time_fenjie = 2000*speed_of_car/a_of_car;
	double time = 0;
	if(quanshu_fenjie >= quanshu){
		time = time_fenjie*pow((quanshu/quanshu_fenjie),0.5);
	}else{
		time = 1000 * (quanshu-quanshu_fenjie)/(320*speed_of_car/6) + time_fenjie;
	}
	if(ABS(distance) <= 2){time = 200;}
	delay_ms1((int)time);
	return time;
}


/*
	根据输入的速度和加速度和路程
	delay一定的时间，用来空过两个连续的位置坐标指令
	放置前后指令的覆盖
*/
double shengjiang_move_delay(float quanshu,uint16_t a,uint16_t speed)
{
	if(a == 0){a = 256;}
	double quanshu_fenjie = 320.0f * pow(speed,2)/(a * 6.0f);
	double time_fenjie = 2000.0f*speed/a;
	double time = 0;
	if(quanshu_fenjie >= quanshu){
		time = time_fenjie*pow((quanshu/quanshu_fenjie),0.5);
	}else{
		time = 1000 * (quanshu-quanshu_fenjie)/(320*speed/6) + time_fenjie;
	}
	time = time * 0.5f;
	if(ABS(time) <= 200){time = 200;}//最少也要等待200ms

	return time;
}


/***************************
	改变PID_move的速度大小
	输入为加速度的大小
****************************/
void change_A(int a_in)
{
	a = a_in;
}


/******************************
	改变car_move的加速度和速度大小
	前面输入加速度，后面输入速度
*******************************/
void change_SNA1(int a,int speed)
{
	a1 = a;
	car_move_speed = speed;
}
