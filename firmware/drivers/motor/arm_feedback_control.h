#ifndef ARM_FEEDBACK_CONTROL_H
#define ARM_FEEDBACK_CONTROL_H
#include "arm_home_config.h"
/* Included once by yyb_move.c. All positions are Emm encoder counts,
 * 65536/revolution, not the input pulse count. The installed 16 subdivisions
 * correspond to 3200 input pulses/revolution. Zero is captured once after
 * startup at the operator-established physical zero; this is NOT homing. */
typedef struct {
    int64_t origin, expected;
    MotorFeedback before;
    uint32_t started, next_poll;
    uint8_t initialized, pending;
} ArmFeedbackAxis;
static ArmFeedbackAxis feedback_axes[2];
extern uint32_t pwm_millis(void);
extern void arm_feedback_fault_report(uint8_t addr,const char *reason);
extern void arm_home_progress_report(uint8_t addr,const char *stage);
void car_move(int,int,int);

static double feedback_counts_per_mm(uint8_t addr)
{ return (addr==5 ? 80.0:25.465)*65536.0/3200.0; }

static void feedback_fault(uint8_t addr,const char *reason)
{
    Emm_V5_Stop_Now(5,false);Emm_V5_Stop_Now(6,false);
    car_move(0,0,0);
    OLED_ShowString(1,1,addr==5 ? "LIFT FEEDBACK":"PUSH FEEDBACK");
    OLED_ShowString(2,1,(char *)reason);
    arm_feedback_fault_report(addr,reason);
    /* Do not issue another grasp or relative move from an unknown position.
     * No motion command is retried automatically. Operator reset required. */
    while(1) {
        uint8_t tick;
        for(tick=0;tick<50;tick++)delay_ms1(20);
        arm_feedback_fault_report(addr,reason);
    }
}

static void feedback_poll(uint8_t addr)
{
    Emm_V5_Read_Sys_Params(addr,S_CPOS);
    Emm_V5_Read_Sys_Params(addr,S_TPOS);
    Emm_V5_Read_Sys_Params(addr,S_FLAG);
}

static int feedback_fresh(const MotorFeedback *f,const MotorFeedback *before)
{ return f->position_seq!=before->position_seq &&
         f->target_seq!=before->target_seq && f->flags_seq!=before->flags_seq; }

static void feedback_check(uint8_t addr,const MotorFeedback *f)
{
    if(f->flags_seq && (f->flags&0x0C)) feedback_fault(addr,"STALL");
    if(f->flags_seq && !(f->flags&1)) feedback_fault(addr,"DISABLED");
}

static void feedback_initialize(uint8_t addr)
{
    ArmFeedbackAxis *axis=&feedback_axes[addr-5];
    MotorFeedback before,f;
    uint32_t start=pwm_millis(),next=start;
    if(axis->initialized)return;
    can_MotorFeedback(addr,&before);
    while(1) {
        uint32_t now=pwm_millis();
        if((int32_t)(now-next)>=0) { feedback_poll(addr);next=now+20; }
        can_MotorFeedback(addr,&f);
        if(feedback_fresh(&f,&before)) {
            feedback_check(addr,&f);
            if(!(f.flags&2) || fabs((double)(f.position-f.target))>
                                       feedback_counts_per_mm(addr)*.3)
                feedback_fault(addr,"ZERO NOT IDLE");
            axis->origin=f.position;axis->expected=f.position;
            axis->initialized=1;return;
        }
        if(now-start>=500U) feedback_fault(addr,"NO CAN REPLY");
        delay_ms1(2);
    }
}

/* Capture both axes before route/calibration motion, without physical homing
 * or resetting the driver's encoder coordinates. */
void arm_capture_startup_zero(void)
{
    feedback_initialize(5);
    feedback_initialize(6);
    current_pos=0.0f;
    current_pos1=0.0f;
}

static void feedback_service(void)
{
    uint8_t addr;
    for(addr=5;addr<=6;addr++) {
        ArmFeedbackAxis *axis=&feedback_axes[addr-5];
        MotorFeedback f;
        uint32_t now=pwm_millis();
        if(!axis->pending)continue;
        if((int32_t)(now-axis->next_poll)>=0) {
            feedback_poll(addr);axis->next_poll=now+20;
        }
        can_MotorFeedback(addr,&f);
        if(f.reply_seq!=axis->before.reply_seq && f.command_error)
            feedback_fault(addr,"CMD REJECTED");
        if(f.flags_seq!=axis->before.flags_seq)feedback_check(addr,&f);
        if(feedback_fresh(&f,&axis->before)) {
            double tolerance=feedback_counts_per_mm(addr)*.3;
            if(fabs((double)(f.target-axis->expected))>tolerance) {
                /* Allow a short transport interval for the new target to
                 * arrive. A missed command must never look like completion. */
                if(now-axis->started>150U)feedback_fault(addr,"TARGET MISMATCH");
            } else if((f.flags&3)==3 &&
                      fabs((double)(f.position-axis->expected))<=tolerance)
                axis->pending=0;
        }
        if(axis->pending && now-axis->started>=8000U)
            feedback_fault(addr,feedback_fresh(&f,&axis->before) ?
                           "NOT REACHED":"NO CAN REPLY");
    }
}

void arm_motor_wait(uint8_t addr)
{
    while(feedback_axes[addr-5].pending) {
        feedback_service();
        if(feedback_axes[addr-5].pending)delay_ms1(2);
    }
}

void arm_motor_command_begin(uint8_t addr,uint8_t dir,uint32_t pulses,uint8_t absolute)
{
    ArmFeedbackAxis *axis;
    double counts;
    if(addr<5 || addr>6 || pulses==0)return;
    /* The arm uses relative pulse commands throughout. Absolute mode would
     * need the driver's absolute origin to be explicitly established. */
    if(absolute)feedback_fault(addr,"ABS ZERO UNSET");
    arm_motor_wait(addr);feedback_initialize(addr);
    axis=&feedback_axes[addr-5];
    counts=(double)pulses*65536.0/3200.0;
    axis->expected+=(dir ? -1:1)*(int64_t)(counts+.5);
    can_MotorFeedback(addr,&axis->before);
    axis->started=pwm_millis();axis->next_poll=axis->started+20;
    axis->pending=1;
}

/* Snapshot only: never service/poll recursively from a fault reporter.
 * Positions returned in tenths of a millimetre relative to startup zero. */
void arm_motor_feedback_details(uint8_t addr,long *actual,long *target,
                               long *expected,unsigned *flags)
{
    MotorFeedback f;
    ArmFeedbackAxis *axis=&feedback_axes[addr-5];
    double scale=10.0/feedback_counts_per_mm(addr);
    can_MotorFeedback(addr,&f);
    *actual=(long)((double)(f.position-axis->origin)*scale);
    *target=(long)((double)(f.target-axis->origin)*scale);
    *expected=(long)((double)(axis->expected-axis->origin)*scale);
    *flags=f.flags;
}

int arm_motor_measured_position(uint8_t addr,float *mm)
{
    MotorFeedback f;
    ArmFeedbackAxis *axis=&feedback_axes[addr-5];
    if(!axis->initialized)return 0;
    feedback_service();can_MotorFeedback(addr,&f);
    *mm=(float)((double)(f.position-axis->origin)/feedback_counts_per_mm(addr));
    return f.position_seq!=0;
}

void arm_motor_yaw_gate(void)
{
    uint32_t start=pwm_millis(),next=start;
    MotorFeedback before[2],f[2];
    uint8_t addr;
    feedback_initialize(5);feedback_initialize(6);
    for(addr=5;addr<=6;addr++)can_MotorFeedback(addr,&before[addr-5]);
    while(1) {
        uint32_t now=pwm_millis();float lift,push;
        if((int32_t)(now-next)>=0) {
            feedback_poll(5);feedback_poll(6);next=now+20;
        }
        feedback_service();
        for(addr=5;addr<=6;addr++)can_MotorFeedback(addr,&f[addr-5]);
        if(f[0].position_seq!=before[0].position_seq &&
           f[1].position_seq!=before[1].position_seq) {
            feedback_check(5,&f[0]);feedback_check(6,&f[1]);
            arm_motor_measured_position(5,&lift);arm_motor_measured_position(6,&push);
            /* Slide clearance is planned by arm_motion_boundary/async.
             * Raw arrival intentionally rotates while extending to 40 mm;
             * imposing a global 21 mm slide gate would deadlock that path. */
            if(lift<25.0f &&
               (!feedback_axes[0].pending ||
                (double)(feedback_axes[0].expected-feedback_axes[0].origin)/
                 feedback_counts_per_mm(5)<25.0))return;
        }
        if(now-start>=8000U)feedback_fault(5,"YAW NOT CLEAR");
        delay_ms1(2);
    }
}

/* Raw departure must be at the startup reference, not merely at a
 * previously commanded target. Require fresh encoder and status replies. */
void arm_lift_verify_startup_zero(void)
{
    MotorFeedback before,f;
    uint32_t start=pwm_millis(),next=start;
    double tolerance=feedback_counts_per_mm(5)*.3;
    arm_motor_wait(5);
    feedback_initialize(5);
    can_MotorFeedback(5,&before);
    while(1) {
        uint32_t now=pwm_millis();
        if((int32_t)(now-next)>=0) {feedback_poll(5);next=now+20;}
        can_MotorFeedback(5,&f);
        if(feedback_fresh(&f,&before)) {
            feedback_check(5,&f);
            if((f.flags&3)==3 &&
               fabs((double)(f.position-feedback_axes[0].origin))<=tolerance &&
               fabs((double)(f.target-feedback_axes[0].origin))<=tolerance &&
               fabs((double)(feedback_axes[0].expected-feedback_axes[0].origin))<=tolerance)
                return;
            feedback_fault(5,"ZERO NOT REACHED");
        }
        if(now-start>=500U)feedback_fault(5,"NO CAN REPLY");
        delay_ms1(2);
    }
}

static void feedback_home_one(uint8_t addr,uint8_t direction)
{
    MotorFeedback before,f;
    uint32_t start,next;
    uint8_t running=0,completed=0;
    OLED_ShowString(1,1,addr==5 ? "HOME LIFT UP":"HOME PUSH BACK");
    arm_home_progress_report(addr,"HOME CONFIG");
    Emm_V5_Reset_Clog_Pro(addr);
    delay_ms1(20);
    Emm_V5_En_Control(addr,true,false);
    delay_ms1(20);
    can_MotorFeedback(addr,&before);
    Emm_V5_Origin_Modify_Params(addr,false,2,direction,ARM_HOME_SPEED_RPM,
        ARM_HOME_TIMEOUT_MS,ARM_HOME_STALL_SPEED_RPM,
        ARM_HOME_STALL_CURRENT_MA,ARM_HOME_STALL_TIME_MS,false);
    start=pwm_millis();
    while(1) {
        can_MotorFeedback(addr,&f);
        if(f.home_config_seq!=before.home_config_seq) {
            if(f.home_config_reply!=2)feedback_fault(addr,"HOME CONFIG ERR");
            break;
        }
        if(pwm_millis()-start>=500U)feedback_fault(addr,"HOME CONFIG LOST");
        delay_ms1(2);
    }
    can_MotorFeedback(addr,&before);
    arm_home_progress_report(addr,"HOME RUN");
    Emm_V5_Origin_Trigger_Return(addr,2,false);
    start=pwm_millis();next=start+20;
    while(1) {
        uint32_t now=pwm_millis();
        if((int32_t)(now-next)>=0) {
            Emm_V5_Read_Sys_Params(addr,S_ORG);next=now+20;
        }
        can_MotorFeedback(addr,&f);
        if(f.home_done_seq!=before.home_done_seq) {
            if(f.home_reply==0xE2 || f.home_reply==0xEE)
                feedback_fault(addr,"HOME REJECTED");
            if(f.home_reply==0x9F)completed=1;
        }
        if(f.home_seq!=before.home_seq) {
            if(f.home_flags&0x08)feedback_fault(addr,"HOME FAILED");
            if(f.home_flags&0x04)running=1;
            if((running || completed) && !(f.home_flags&0x0C) &&
               (f.home_flags&3)==3)break;
        }
        if(now-start>=ARM_HOME_TIMEOUT_MS+500U)
            feedback_fault(addr,"HOME TIMEOUT");
        delay_ms1(2);
    }
    Emm_V5_Reset_Clog_Pro(addr);
    Emm_V5_Reset_CurPos_To_Zero(addr);
    /* Require a fresh zero position, zero target and enabled reached flag,
     * never just the default idle homing state left over from startup. */
    can_MotorFeedback(addr,&before);
    start=pwm_millis();next=start+20;
    while(1) {
        uint32_t now=pwm_millis();
        if((int32_t)(now-next)>=0) { feedback_poll(addr);next=now+20; }
        can_MotorFeedback(addr,&f);
        if(feedback_fresh(&f,&before) && (f.flags&3)==3 && !(f.flags&0x0C) &&
           fabs((double)f.position)<feedback_counts_per_mm(addr)*.1 &&
           fabs((double)f.target)<feedback_counts_per_mm(addr)*.1) {
            ArmFeedbackAxis *axis=&feedback_axes[addr-5];
            axis->origin=0;axis->expected=0;axis->pending=0;
            axis->initialized=1;
            arm_home_progress_report(addr,"HOME OK");return;
        }
        if(now-start>=1000U)feedback_fault(addr,"HOME ZERO INVALID");
        delay_ms1(2);
    }
}

void arm_home_axes(void)
{
    car_move(0,0,0);
    feedback_home_one(5,ARM_HOME_LIFT_DIRECTION);
    feedback_home_one(6,ARM_HOME_PUSH_DIRECTION);
    current_pos1=0;current_pos=0;
    OLED_ShowString(1,1,"ARM HOME OK");
}
#endif
