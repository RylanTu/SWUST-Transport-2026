#include "stm32f4xx.h"                  // 设备寄存器头文件。
#include "yyb_move.h"
#include "math.h"
#include "servo.h"
#include "delay.h"
#include "axis_motion_timing.h"
#include "tray_yaw_gate.h"
#include "robot_config.h"
#include "servo_motion_profile.h"
#include "station_arc_profile.h"
static TrayYawGate tray_yaw_gate={0};

typedef struct {
    float start_angle;    	//从什么角度开始
    float target_angle;	  	//目标是旋转多少角度
    float current_angle;  	//当前的角度是多少
    int moving_flag;    // 插值更新标志，1: 正在运动；0: 空闲
    float t;            // 时间变量，用于插值计算
	float time;		  //整个插值运动所需的时间
    void (*SetServoAngle)(float angle);  // 设置当前角度的函数指针
} Servo_t;

static volatile uint32_t pwm_elapsed_ms = 0;
static volatile uint32_t yaw_last_motion_ms = 0;

static volatile uint8_t dynamic_yaw_active;
static float yaw_profile_ramp=ARM_RETURN_RAMP_FRACTION;
static uint8_t yaw_place_smooth=0;
static volatile float dynamic_yaw_target;
static float dynamic_yaw_speed;
Servo_t yuantai = {0, 0, 0, 0, 0, 0, Servo_SetAngle4_yuntai};
Servo_t zhuashou = {GRIP_BOOT_ANGLE_DEG, GRIP_BOOT_ANGLE_DEG, GRIP_BOOT_ANGLE_DEG, 0, 0, 0, Servo_SetAngle2_zhuashou};
/* 软件记录与上电PWM姿态一致。 */
Servo_t wukuaipingtai = {0, 0, 0, 0, 0, 0,Servo_SetAngle3_wukuaipingtai};

void PWM_Init(void)
{
    yuantai.start_angle = yuantai.target_angle = yuantai.current_angle = ARM_BOOT_PWM_YAW_DEG;
    wukuaipingtai.start_angle = wukuaipingtai.target_angle = wukuaipingtai.current_angle = TRAY_BOOT_ANGLE_DEG;
	/* 开启时钟 */
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);			// 开启TIM2的时钟
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);			// 开启GPIOA的时钟
	
	/* GPIO初始化 */
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;					// 复用模式
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3; // 配置PA1, PA2, PA3
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;					// 推挽输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;				// 不使用上下拉电阻
	GPIO_Init(GPIOA, &GPIO_InitStructure);							// 初始化GPIOA
	
	// 配置GPIO复用功能为TIM2
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource1, GPIO_AF_TIM2);  // PA1对应TIM2通道2。
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource2, GPIO_AF_TIM2);  // PA2对应TIM2通道3。
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_TIM2);  // PA3对应TIM2通道4。

	/* 配置时钟源 */
	TIM_InternalClockConfig(TIM2);		// 选择TIM2为内部时钟
	
	/* 时基单元初始化 */
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;				
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;     // 时钟分频，选择不分频
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up; // 计数器模式，选择向上计数
	TIM_TimeBaseInitStructure.TIM_Period = 20000 - 1;				// 计数周期，即ARR的值，控制PWM周期
	TIM_TimeBaseInitStructure.TIM_Prescaler = 84 - 1;				// 预分频器，控制PWM频率
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;            // 重复计数器
	TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);             // 初始化TIM2时基单元
	
	/* 输出比较初始化 */ 
	TIM_OCInitTypeDef TIM_OCInitStructure;							
	TIM_OCStructInit(&TIM_OCInitStructure);                         
	
	// 配置通道
	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;               // 输出比较模式，选择PWM模式1
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;       // 输出极性，选择为高
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;   // 输出使能
	TIM_OCInitStructure.TIM_Pulse = 0;							    // 设置占空比
	TIM_OC2Init(TIM2, &TIM_OCInitStructure);                        // 初始化TIM2的输出比较通道2
	TIM_OC3Init(TIM2, &TIM_OCInitStructure);                        // 初始化TIM2的输出比较通道3
	TIM_OC4Init(TIM2, &TIM_OCInitStructure);                        // 初始化TIM2的输出比较通道4
    
	NVIC_InitTypeDef NVIC_InitStructure;
    // 配置NVIC
    NVIC_InitStructure.NVIC_IRQChannel = TIM2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
	
	/* TIM使能 */
	TIM_Cmd(TIM2, ENABLE);			// 使能TIM2，定时器开始运行
	TIM_SetCompare2(TIM2, (uint16_t)(GRIP_BOOT_ANGLE_DEG / 270.0f * 2000.0f + 500.0f));		// 抓手
	TIM_SetCompare3(TIM2, (uint16_t)(TRAY_BOOT_ANGLE_DEG / 270.0f * 2000.0f + 500.0f));		// 物块平台
	TIM_SetCompare4(TIM2, (uint16_t)(ARM_BOOT_PWM_YAW_DEG / 360.0f * 2000.0f + 500.0f));		// 云台
	TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);
}

void PWM_SetCompare2(uint16_t Compare)
{
	TIM_SetCompare2(TIM2, Compare);		// 设置CCR2的值
}

void PWM_SetCompare3(uint16_t Compare)
{
	TIM_SetCompare3(TIM2, Compare);		// 设置CCR3的值
}

void PWM_SetCompare4(uint16_t Compare)
{
	TIM_SetCompare4(TIM2, Compare);		// 设置CCR4的值
}

// 公共函数：设置目标角度（相对变化量）********
void set_servo_angle(Servo_t *servo, float target)
{
    servo->target_angle = target;
    servo->moving_flag = 1;
}

// 插值函数
float interpolate(float start, float target, float t) {
    if (t < 200) {
        return (25.0f / 8.0f) * target * pow(t / 1000.0f, 2) + start;
    } else if (t < 800) {
        return (5.0f / 4.0f) * target * (t / 1000.0f) - target / 8.0f + start;
    } else if (t < 1000) {
        return (-25.0f / 8.0f) * target * pow(t / 1000.0f, 2) + (25.0f / 4.0f) * target * (t / 1000.0f) - (17.0f / 8.0f) * target + start;
    } else {
        return start + target;
    }
}

// 插值更新函数
void servo_update(Servo_t *servo) {
	double tau,s;
    if (servo->moving_flag == 1) {
		servo->t +=20;
		tau = servo->time > 0 ? (double)servo->t / (double)servo->time : 1.0;
			if (tau <= 0.0) {
				servo->current_angle = servo->start_angle;
			} else if (tau >= 1.0) {
				servo->current_angle = servo->target_angle;
				servo->start_angle = servo->target_angle;
				servo->t = 0;
				servo->moving_flag = 0;
			} else {
                s = servo==&yuantai ? (yaw_place_smooth ? servo_place_position((float)tau,yaw_profile_ramp) : servo_profile_position_ramp((float)tau,yaw_profile_ramp)) : servo_profile_position((float)tau);
                servo->current_angle = servo->start_angle + (servo->target_angle - servo->start_angle) * s;
			}	
        servo->SetServoAngle(servo->current_angle);
    }
}


//278度为抓物块的位置
//???度为放置到物块平台的位置
//77.4度为初始位置
static void set_yuantai_profile(float target, float rate){
    float time;
    yaw_place_smooth=0;
    yaw_profile_ramp=ARM_RETURN_RAMP_FRACTION;
    dynamic_yaw_active=0;
    yuantai.start_angle=yuantai.current_angle;
    yuantai.t=0;
    time=servo_profile_duration_ramp(fabsf(target-yuantai.current_angle),rate,100.0f,yaw_profile_ramp);
    Servo_t *servo = &yuantai;
	if(target<0.0f){
		target = 0.0f;
	}
    servo->target_angle = target;
	servo->time = time;
    servo->moving_flag = 1;
	// 等待运动完成，注意这里改为等待moving_flag为0


}

void set_yuantai_Angle(float target, float time)
{
    (void)time;
    set_yuantai_profile(target,ARM_SERVO_RATE_DEG_S);
}

/* Shared carry path already contains its acceleration profile. Atomic PWM sample. */
void arm_yaw_path_sample(float angle)
{
    uint32_t mask;
    if(!isfinite(angle) || angle<0.0f || angle>360.0f) return;
    mask=__get_PRIMASK();
    __disable_irq();
    dynamic_yaw_active=0;
    dynamic_yaw_speed=0;
    yuantai.start_angle=yuantai.target_angle=yuantai.current_angle=angle;
    yuantai.moving_flag=0;
    yuantai.t=0;
    yuantai.SetServoAngle(angle);
    yaw_last_motion_ms=pwm_elapsed_ms;
    __set_PRIMASK(mask);
}

void arm_yaw_loaded_target(float target)
{
    set_yuantai_profile(target,RAW_LOADED_YAW_RATE_DEG_S);
}


//2.7度为初始位置
//10度为抓物块的位置
//60度张开夹爪
/* 仅重装标定点动：用1秒平滑插值，正式比赛速度不变。 */
/* 准备姿态独立选速；原有动作继续使用400度/秒，避免改变抓放时序。
 * 发布整个插值状态时屏蔽中断，TIM2不能读到一半更新的目标和时间。 */
void set_yuantai_rate(float target, float rate)
{
    uint32_t mask=__get_PRIMASK();
    if(!isfinite(target) || !isfinite(rate) || rate<=0.0f) return;
    if(rate>ARM_SERVO_RATE_DEG_S) rate=ARM_SERVO_RATE_DEG_S;
    if(target<0.0f) target=0.0f;
    if(target>360.0f) target=360.0f;
    __disable_irq();
    if(fabsf(target-yuantai.target_angle)<0.01f &&
       (yuantai.moving_flag || fabsf(target-yuantai.current_angle)<0.01f)) {
        __set_PRIMASK(mask);return;
    }
    set_yuantai_Angle(target,0);
    yuantai.time=(int)ceilf(servo_profile_duration_ramp(fabsf(target-yuantai.start_angle),rate,100.0f,yaw_profile_ramp));
    __set_PRIMASK(mask);
}

/* 放置专用曲线：原子设置时长与曲线，回收命令自动恢复通用曲线。 */
int yuantai_motion_done(void);
void arm_place_yaw(float target)
{
    uint32_t mask=__get_PRIMASK();
    if(!isfinite(target) || target<0.0f || target>360.0f) return;
    __disable_irq();
    set_yuantai_profile(target,ARM_PLACE_RATE_DEG_S);
    yaw_place_smooth=1;
    yaw_profile_ramp=ARM_PLACE_RAMP_FRACTION;
    yuantai.time=ceilf(servo_place_duration(fabsf(target-yuantai.start_angle)));
    __set_PRIMASK(mask);
    while(!yuantai_motion_done()) delay_ms1(2);
}

void set_yuantai_calibration_angle(float target)
{
    if (!(target>=0.0f && target<=360.0f)) return;
    dynamic_yaw_active=0;
    yuantai.start_angle=yuantai.current_angle;
    yuantai.target_angle=target;
    yuantai.t=0;
    yaw_place_smooth=0;
    yaw_profile_ramp=SERVO_RAMP_FRACTION;
    yuantai.time=1000.0f;
    yuantai.moving_flag=1;
}

uint32_t pwm_millis(void)
{
    return pwm_elapsed_ms;
}

/* 高精度接收时钟不改变原动作定时器周期。 */
uint32_t pwm_sample_millis(void)
{
    uint32_t mask=__get_PRIMASK(),ms,count;
    __disable_irq();
    ms=pwm_elapsed_ms;
    count=TIM_GetCounter(TIM2);
    if(TIM_GetFlagStatus(TIM2,TIM_FLAG_Update)!=RESET) {
        ms+=20U;
        count=TIM_GetCounter(TIM2);
    }
    __set_PRIMASK(mask);
    return ms+count/1000U;
}

int yuantai_motion_done(void)
{
    return yuantai.moving_flag == 0;
}

/* 当前PWM规划角，不是舵机实测反馈；只用于保持既有120度让位次序。 */
int arm_yaw_outside_tray(void)
{
    return yuantai.current_angle >= TRAY_INDEX_ARM_CLEAR_YAW_DEG &&
           yuantai.target_angle >= TRAY_INDEX_ARM_CLEAR_YAW_DEG;
}

int wukuaipingtai_motion_done(void)
{
    return tray_yaw_gate.slot == 0 && wukuaipingtai.moving_flag == 0;
}

/* 动态夹取专用非阻塞接口：短临界区提交完整插值参数，TIM2继续推进。 */
void zhuashou_start_angle(float target, unsigned duration_ms)
{
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    zhuashou.start_angle=zhuashou.current_angle;
    zhuashou.target_angle=target;
    zhuashou.t=0;
    zhuashou.time=(float)duration_ms;
    zhuashou.moving_flag=1;
    __set_PRIMASK(irq);
}
int zhuashou_motion_done(void)
{
    uint32_t irq=__get_PRIMASK();
    int done;
    __disable_irq();
    done=(zhuashou.moving_flag==0);
    __set_PRIMASK(irq);
    return done;
}
void zhuashou_hold_current(void)
{
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    zhuashou.target_angle=zhuashou.current_angle;
    zhuashou.moving_flag=0;
    __set_PRIMASK(irq);
}

void set_zhuashou_Angle(float target, float time){
    Servo_t *servo = &zhuashou;
    if((servo->moving_flag && fabsf(target-servo->target_angle)<0.1f) ||
       (!servo->moving_flag && fabsf(target-servo->current_angle)<0.1f)) {
        while(servo->moving_flag) {}
        return;
    }
    servo->start_angle=servo->current_angle;
    servo->t=0;
    servo->target_angle = target;
	servo->time = time;
    servo->moving_flag = 1;
    // 等待运动完成，注意这里改为等待moving_flag为0
    while(servo->moving_flag != 0){}
    /* 舵机插值已结束，不增加固定等待。 */
}

void set_zhuashou_he(void)
{
	set_zhuashou_Angle(GRIP_CLOSE_COMMAND_ANGLE_DEG,GRIP_CLOSE_TIME_MS);
}	

void set_zhuashou_kai(void)
{
	set_zhuashou_Angle(GRIP_OPEN_COMMAND_ANGLE_DEG,GRIP_OPEN_TIME_MS);
}	
	
//20.0f度放置物块一
//20.0f+113.0f度放置物块二
//20.0f+113.0f+117.0f度放置物块三
void set_wukuaipingtai_Angle(float target, float time){
    tray_yaw_gate.slot=0; /* 显式或手动转盘动作取消过期的延后定位请求。 */
    Servo_t *servo = &wukuaipingtai;
    /* 重复目标保持当前位置；新目标从当前PWM角度继续插值。 */
    if ((servo->moving_flag && fabsf(target-servo->target_angle)<0.1f) ||
        (!servo->moving_flag && fabsf(target-servo->current_angle)<0.1f)) return;
    servo->start_angle = servo->current_angle;
    servo->t = 0;
    servo->target_angle = target;
	servo->time = time;
    servo->moving_flag = 1;
    // 等待运动完成，注意这里改为等待moving_flag为0


}

void set_wukuaipingtai_weizhi(int pos)
{	
	if(pos == 0x01){
		set_wukuaipingtai_Angle(60.0f,servo_profile_duration(fabsf(60.0f-wukuaipingtai.current_angle),TRAY_SERVO_RATE_DEG_S,160.0f));
	}else if(pos == 0x02){
		set_wukuaipingtai_Angle(180.0f,servo_profile_duration(fabsf(180.0f-wukuaipingtai.current_angle),TRAY_SERVO_RATE_DEG_S,160.0f));
	}else if(pos == 0x03){
		set_wukuaipingtai_Angle(300.0f,servo_profile_duration(fabsf(300.0f-wukuaipingtai.current_angle),TRAY_SERVO_RATE_DEG_S,160.0f));
	}
}


// 统一调用三个伺服的更新函数
void set_wukuaipingtai_after_arm_yaw(int pos,float physical_angle)
{
    tray_yaw_gate_arm(&tray_yaw_gate,(unsigned)pos,physical_angle);
}

void TIM2_IRQHandler(void) {
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET) {
        // 分别更新三个伺服的插值
        uint32_t mask=__get_PRIMASK();
        /* 原子发布计数溢出并清标志，供IMU时钟使用。 */
        __disable_irq();
        pwm_elapsed_ms += 20U;
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
        __set_PRIMASK(mask);
        unsigned tray_slot;
        if(yuantai.moving_flag || dynamic_yaw_active) yaw_last_motion_ms=pwm_elapsed_ms;
        if(dynamic_yaw_active) {
            float delta=dynamic_yaw_target-yuantai.current_angle;
            float rate=fminf(ARM_SERVO_RATE_DEG_S,180.0f);
            yuantai.current_angle+=servo_tracking_step(delta,&dynamic_yaw_speed,rate,900.0f,0.020f);
            yuantai.target_angle=dynamic_yaw_target;
            yuantai.moving_flag=fabsf(yuantai.target_angle-yuantai.current_angle)>0.01f;
            yuantai.SetServoAngle(yuantai.current_angle);
        } else servo_update(&yuantai);
        tray_slot=tray_yaw_gate_take(&tray_yaw_gate,yuantai.current_angle,
                                    yuantai.target_angle);
        if(tray_slot) set_wukuaipingtai_weizhi((int)tray_slot);
        servo_update(&zhuashou);
        servo_update(&wukuaipingtai);

    }
}

/*前三个参数分别为
	平推的目标位置：65.0f 到 -122.0 之间
	平推的速度： 1000 rpm
	平推的加速度：200rpm
  中间三个参数分别为
	升降的目标位置：0.0f 到 130.0f
	升降的速度：1000 rpm
	升降的加速度：200 rpm
  最后两个参数分别为
	云台的目标位置：0 到 360
	云台的转速：13左右

*/
static double yuantai_move_time(float command_angle)
{
    float physical_angle = command_angle;
    float difference;
    double time;
    if (physical_angle < 0.0f) physical_angle = 0.0f;
    difference = fabsf(physical_angle - yuantai.current_angle);
    if (yuantai.moving_flag &&
        fabsf(physical_angle - yuantai.target_angle) < 0.1f)
        return yuantai.time > yuantai.t ? yuantai.time - yuantai.t : 0.0;
    if (difference < 0.1f) return 0.0;
    time=servo_profile_duration(difference,ARM_SERVO_RATE_DEG_S,100.0f);
    /* 新目标从当前PWM角度开始，无额外停顿。 */
    yuantai.start_angle = yuantai.current_angle;
    yuantai.t = 0;
    set_yuantai_Angle(command_angle, (float)time);
    return time;
}

static AxisMotionTiming push_motion={0}, lift_motion={0};

int arm_axes_motion_done(void)
{
    uint32_t now=pwm_millis();
    return !axis_motion_remaining(&push_motion,now) && !axis_motion_remaining(&lift_motion,now);
}
uint32_t arm_yaw_last_motion_ms(void) { return yaw_last_motion_ms; }

void arm_wait_push(void)
{
    while(axis_motion_remaining(&push_motion,pwm_millis())) delay_ms1(2);
}
void arm_wait_lift(void)
{
    while(axis_motion_remaining(&lift_motion,pwm_millis())) delay_ms1(2);
}

static int arm_begin_pose(float push,uint16_t ps,uint8_t pa,float lift,
                          uint16_t ls,uint8_t la,float yaw)
{
    double duration;
    uint32_t pr,lr,yr;
    /* 使用调用方的加速度，不能覆盖工位缓起停参数。 */
    if(ls<2000) ls=2000;
    if(ls>ARM_LIFT_SPEED_LIMIT_RPM) ls=ARM_LIFT_SPEED_LIMIT_RPM;
    if(ps>ARM_AXIS_SPEED_LIMIT_RPM) ps=ARM_AXIS_SPEED_LIMIT_RPM;
    /* 重复未完成目标保留剩余时间；改变目标不能覆盖未完成的相对步进指令。 */
    if(!axis_motion_same(&push_motion,push) ||
       fabsf(arm_push_command_position()-push)>0.01f) {
        arm_wait_push();
        duration=pingtui_control(push,ps,pa);
        axis_motion_record(&push_motion,push,pwm_millis(),(float)duration);
    }
    if(!axis_motion_same(&lift_motion,lift) ||
       fabsf(arm_lift_command_position()-lift)>0.01f) {
        arm_wait_lift();
        duration=shengjiang_control((int)lift,ls,la);
        axis_motion_record(&lift_motion,lift,pwm_millis(),(float)duration);
    }
    duration=yuantai_move_time(yaw);
    pr=axis_motion_remaining(&push_motion,pwm_millis());
    lr=axis_motion_remaining(&lift_motion,pwm_millis());
    yr=(uint32_t)ceil(duration);
    return (int)(pr>lr ? (pr>yr?pr:yr) : (lr>yr?lr:yr));
}

int move_all(float push,uint16_t ps,uint8_t pa,float lift,uint16_t ls,
             uint8_t la,float yaw,float yaw_speed)
{
    int duration;
    (void)yaw_speed;
    duration=arm_begin_pose(push,ps,pa,lift,ls,la,yaw);
    arm_wait_push(); arm_wait_lift();
    while(!yuantai_motion_done()) delay_ms1(2);
    return duration;
}

int move_all1(float push,uint16_t ps,uint8_t pa,float lift,uint16_t ls,
              uint8_t la,float yaw,float yaw_speed)
{
    (void)yaw_speed;
    return arm_begin_pose(push,ps,pa,lift,ls,la,yaw);
}

/* 仅为PWM插值角，回转机构没有实测角度编码器。 */
float arm_yaw_estimated_deg(void) { return yuantai.current_angle; }

/* 工位外圈连续回转。调用者已完成竖直抬离；径向只发一个完整目标，
 * 避免逐小段相对指令和过渡角反复启停。20度净空条件保持不变。 */
void arm_tray_transition(float push,float yaw,float target_yaw,
                         float edge,uint16_t push_speed,int departing)
{
    float span=fabsf(target_yaw-yaw),fraction,gate,duration,radial_ms;
    float start_push=arm_push_command_position();
    uint32_t start,now,last;
    int sent=0;
    arm_wait_push();
    if(span<0.1f || edge<=fminf(yaw,target_yaw) || edge>=fmaxf(yaw,target_yaw)) {
        /* 非标准短角度不外推过渡角。保留保守的先伸缩再回转。 */
        move_all(push,push_speed,STATION_TRANSFER_PUSH_ACCEL,0,ARM_LIFT_SPEED_RPM,200,yaw,13);
        set_yuantai_rate(target_yaw,STATION_TRANSFER_YAW_RATE_DEG_S);
        while(!yuantai_motion_done()) delay_ms1(2);
        return;
    }
    fraction=fabsf(edge-yaw)/span;
    gate=station_arc_gate_time(fraction);
    radial_ms=fabsf(push-start_push)<0.01f ? 0.0f :
        (float)shengjiang_move_delay(floorf(fabsf(push-start_push)*25.465f),
                                     STATION_TRANSFER_PUSH_ACCEL,push_speed);
    duration=station_arc_duration(span,STATION_TRANSFER_YAW_RATE_DEG_S,radial_ms,gate,departing);
    start=pwm_millis();last=start-20U;
    for(;;) {
        float t;
        now=pwm_millis();t=(float)(uint32_t)(now-start)/duration;
        if(!sent && (departing || (arm_yaw_estimated_deg()<=edge))) {
            double actual_duration=pingtui_control(push,push_speed,STATION_TRANSFER_PUSH_ACCEL);
            axis_motion_record(&push_motion,push,pwm_millis(),(float)actual_duration);
            sent=1;
        }
        /* CAN调用耗时后重新取时，不能用旧时间推进角度。 */
        now=pwm_millis();t=(float)(uint32_t)(now-start)/duration;
        if(now-last>=20U || t>=1.0f) {
            arm_yaw_path_sample(yaw+copysignf(station_arc_sample((float)(uint32_t)(now-start),
                span,STATION_TRANSFER_YAW_RATE_DEG_S,radial_ms,gate,departing),target_yaw-yaw));
            last=now;
        }
        if(t>=1.0f && sent) break;
        delay_ms1(2);
    }
    arm_wait_push(); /* 最后一步仍等待单次径向指令完成，禁止未落位就下降。 */
}


/* 连续目标按400度每秒限速推进，不反复重启普通S曲线。 */
void arm_yaw_track_target(float angle)
{
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    if(!dynamic_yaw_active) dynamic_yaw_speed=0.0f;
    dynamic_yaw_target=angle;
    dynamic_yaw_active=1;
    __set_PRIMASK(mask);
}
