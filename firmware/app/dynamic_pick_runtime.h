#ifndef DYNAMIC_PICK_RUNTIME_H
#define DYNAMIC_PICK_RUNTIME_H
#include <stdlib.h>
/* 仅由main.c包含。底盘停稳后运行；不修改导航或三圆的车身航向。
 * D载荷：session/sequence(u16 LE),动作(u8),推/降/角(i16,0.1单位),
 * 图像年龄(u16 ms),闭合时间(u16 ms)。0保持，1追踪，2截获闭爪，3中止，4视觉完成。
 * 每次请求带新序号；旧会话、重复包、过期图像都不能重新启动机构。
 * 收包和遥测共用1ms采样时钟，不能用20ms PWM更新节拍替代真实接收时间。 */
uint32_t arm_position_snapshot(uint8_t addr,int32_t *position);
uint32_t arm_position_timed_snapshot(uint8_t addr,int32_t *position,uint32_t *received_ms);
uint32_t can_motion_failure_count(void);
float arm_yaw_estimated_deg(void);
/* 连续目标只更新终点，TIM2每20ms按不超过400°/s推进，不重启普通S曲线。 */
void arm_yaw_track_target(float angle);
void arm_adopt_feedback_position(float push,float lift);
void grip_close_start(unsigned close_ms);
int grip_close_done(void);
void grip_close_cancel(void);
void grip_open_start(void);
#ifndef RAW_INDEXED_STOP_PICK
#define RAW_INDEXED_STOP_PICK 1
#endif

static unsigned dyn_u16(const uint8_t *p) {return (unsigned)p[0]|((unsigned)p[1]<<8);}
static float dyn_q10(const uint8_t *p) {return (float)(int16_t)dyn_u16(p)*0.1f;}
static void dyn_stop(void)
{
    Emm_V5_Stop_Now(5,false);
    Emm_V5_Stop_Now(6,false);
    set_yuantai_Angle(arm_yaw_estimated_deg(),1);
}
static void dyn_absolute(uint8_t addr,float pulse,uint16_t speed)
{
    /* 绝对位置连续覆盖，不能累加相对位移；两轴暂存后统一触发。 */
    Emm_V5_Pos_Control(addr,pulse<0?1:0,speed,200,
                       (uint32_t)(fabsf(pulse)+0.5f),true,true);
}

static uint8_t dynamic_pick_one(uint8_t colour,float *out_push,float *out_lift,float *out_yaw)
{
    static uint16_t session=0;
    uint16_t seq=0,last_used=0;
    uint32_t sent_at[8]={0},start=pwm_sample_millis(),last_send=start-40,last_command=start;
    uint32_t last_push=start,last_lift=start,ps=0,ls=0,newseq,received_ms;
    int32_t ep=0,el=0,origin_p=0,origin_l=0;
    float push0=arm_push_command_position(),lift0=arm_lift_command_position();
    float push=push0,lift=lift0,yaw=arm_yaw_estimated_deg();
    float scale=DYNAMIC_GRASP_ENCODER_PULSES_PER_REV/65536.0f;
    uint8_t initialized=0,packet[15],success=0;
    unsigned close_ms=0;
    uint8_t closing=0,reopening=0;
    uint16_t close_sequence=0;
    uint32_t close_started=0;
    ++session;if(!session) ++session;
    ps=arm_position_snapshot(6,&ep);ls=arm_position_snapshot(5,&el);
    while(Serial_TakeDynamic(packet)) {}
    while((uint32_t)(pwm_sample_millis()-start)<DYNAMIC_GRASP_TIMEOUT_MS) {
        uint32_t now=pwm_sample_millis();
        newseq=arm_position_timed_snapshot(6,&ep,&received_ms);
        if(newseq && newseq!=ps) {ps=newseq;last_push=received_ms;initialized|=1;}
        newseq=arm_position_timed_snapshot(5,&el,&received_ms);
        if(newseq && newseq!=ls) {ls=newseq;last_lift=received_ms;initialized|=2;}
        if(initialized==3) {origin_p=ep;origin_l=el;initialized=7;}
        if(initialized==7) {
            push=push0+(float)((int64_t)ep-origin_p)*scale/25.465f;
            lift=lift0+(float)((int64_t)el-origin_l)*scale/80.0f;
            yaw=arm_yaw_estimated_deg();
        }
        if(now-last_push>DYNAMIC_GRASP_FEEDBACK_MS || now-last_lift>DYNAMIC_GRASP_FEEDBACK_MS) break;
        /* PWM插值结束与标定闭合时长共同验收；期间仍经过下面的收包/遥测循环。 */
        /* 闭合结束仍处理跟随，直到新图完成握手；由总任务时限和反馈时效兜底。
         * 不再因60ms闭爪计时到期而把尚未对中的目标判成功。 */
        if(now-last_send>=40) {
            Emm_V5_Read_Sys_Params(5,S_CPOS);
            Emm_V5_Read_Sys_Params(6,S_CPOS);
            now=pwm_sample_millis(); /* CAN前台查询可能耗时，使用发送遥测前的新时间。 */
            last_send=now;
            if(initialized==7 && now-last_push<=60 && now-last_lift<=60 &&
               abs((int32_t)(last_push-last_lift))<=20) {
                ++seq;if(!seq) ++seq;
                sent_at[seq%8]=now;
                Serial_Printf("#D,%u,%u,%u,%lu,%.2f,%.2f,%.2f,%lu,%lu,%u\n",session,seq,colour,
                              (unsigned long)now,push,lift,arm_yaw_estimated_deg(),
                              (unsigned long)(now-last_push),(unsigned long)(now-last_lift),RAW_INDEXED_STOP_PICK ? 5U:4U);
            }
        }
        if(Serial_TakeDynamic(packet) && initialized==7) {
            uint16_t echoed=(uint16_t)dyn_u16(packet+2);
            unsigned action=packet[4];
            uint32_t send_failures;
            float p=dyn_q10(packet+5),z=dyn_q10(packet+7),a=dyn_q10(packet+9);
            /* 丢ACK的原闭爪包只补发确认，不能重启闭合计时或重复执行。 */
            if(closing && dyn_u16(packet)==session && action==2 && echoed==close_sequence) {
                Serial_Printf("#A,%u,%u,ACCEPTED\n",session,echoed);
                continue;
            }
            if(dyn_u16(packet)!=session || (uint16_t)(seq-echoed)>=8 ||
               ((int16_t)(echoed-last_used)<=0 && action!=3) || now-sent_at[echoed%8]>120 ||
               dyn_u16(packet+11)>120 || now-sent_at[echoed%8]+dyn_u16(packet+11)>160) continue;
            last_used=echoed;last_command=now;
            if(action==3) break;
            /* 完成包只表示视觉新图对中；必须同时验收本地PWM闭合完成。
             * 不执行包内位置，避免完成消息造成额外位移。未闭合时不能提前锁存。 */
            if(action==4) {
                if(closing && (uint32_t)(now-close_started)>=close_ms && grip_close_done()) {
                    success=1;break;
                }
                continue;
            }
            if(action==0) {if(closing) break;dyn_stop();continue;}
            /* V5重启/丢图：先取消闭爪并开爪，只允许原地抬升，不能横扫。
             * 重复恢复包不重启开爪计时；旧序号仍由上面的公共校验拒绝。 */
            if(action==5 && RAW_INDEXED_STOP_PICK) {
                /* 包内水平姿态可能因传输延迟落后，完全不执行p/a；
                 * 以本地当前轴位置停止水平运动，只执行合法的上抬目标。 */
                if(z<0 || z>135 || lift-z>12) break;
                if(z>lift) z=lift; /* 旧包不能让正在上抬的机构重新下降。 */
                if(!reopening) {dyn_stop();grip_close_cancel();grip_open_start();reopening=1;}
                closing=0;
                send_failures=can_motion_failure_count();
                dyn_absolute(5,(float)origin_l*scale+(z-lift0)*80.0f,ARM_LIFT_SPEED_RPM);
                Emm_V5_Synchronous_motion(0);
                if(can_motion_failure_count()!=send_failures) break;
                continue;
            }
            if(reopening) {if(!grip_close_done()) continue;reopening=0;}
            /* 双重工作域：主控保留硬限位，视觉再检查标定的扫掠安全区。
             * 原料区低位必须离开车载盘，不接受跨越整车的目标跳变。 */
            /* 重装后沿用正前方两侧各50度的追踪范围。 */
            if(action>2 || p<(RAW_INDEXED_STOP_PICK ? 1:25) || p>190 || z<0 || z>135 ||
               a<ARM_FORWARD_YAW_DEG-50.0f || a>ARM_FORWARD_YAW_DEG+50.0f ||
               fabsf(p-push)>25 || fabsf(z-lift)>12 || fabsf(a-yaw)>12) break;
            /* 闭口期间只允许小幅水平跟随，不得抬升、继续下降或突然扫向别处。 */
            if(closing && (fabsf(z-lift)>1.5f || fabsf(p-push)>8 || fabsf(a-yaw)>3)) break;
            if(action==2 && (dyn_u16(packet+13)<40 || dyn_u16(packet+13)>400 ||
               fabsf(z-lift)>1.5f || fabsf(p-push)>8 || fabsf(a-yaw)>3)) break;
            send_failures=can_motion_failure_count();
            dyn_absolute(6,(float)origin_p*scale+(p-push0)*25.465f,ARM_PUSH_SPEED_RPM);
            dyn_absolute(5,(float)origin_l*scale+(z-lift0)*80.0f,ARM_LIFT_SPEED_RPM);
            Emm_V5_Synchronous_motion(0);
            /* 前台同步调用有界等待CAN队列完成；已知发送失败时不能继续闭爪或宣告成功。 */
            if(can_motion_failure_count()!=send_failures) break;
            arm_yaw_track_target(a);
            if(action==2 && !closing) {
                close_ms=dyn_u16(packet+13);
                /* 最终短程截获只允许近距离，闭爪按PWM到位验收，不能声称有夹持传感器。 */
                if(close_ms<40 || close_ms>400 || fabsf(z-lift)>1.5f ||
                   fabsf(p-push)>8 || fabsf(a-yaw)>3) break;
                /* ACCEPTED仅代表接受；闭合由TIM2执行，前台继续处理跟随目标。 */
                Serial_Printf("#A,%u,%u,ACCEPTED\n",session,echoed);
                close_sequence=echoed;close_started=pwm_sample_millis();closing=1;
                grip_close_start(close_ms);
            }
        }
        if(now-last_command>DYNAMIC_GRASP_COMMAND_MS) {
            if(closing) break;
            dyn_stop(); /* 丢帧先停轴，仍允许短暂重识别；任务总超时后失败返回。 */
            last_command=now;
        }
        now=pwm_sample_millis();
        /* PWM到位本身不退出；V4视觉完成包与新鲜反馈共同结束跟随。 */
        delay_ms1(2);
    }
    if(closing && !success) grip_close_cancel();
    dyn_stop();
    /* 必须重新读取停止后的编码器，不能将最后指令当实际位置交给旧抓放接口。 */
    {
        uint32_t stop_start=pwm_sample_millis(),oldp=ps,oldl=ls;
        int32_t previous_p=ep,previous_l=el;
        uint8_t stable=0;
        do {
            Emm_V5_Read_Sys_Params(5,S_CPOS);Emm_V5_Read_Sys_Params(6,S_CPOS);
            delay_ms1(20);
            ps=arm_position_snapshot(6,&ep);ls=arm_position_snapshot(5,&el);
            if(ps!=oldp && ls!=oldl) {
                if(fabsf((float)((int64_t)ep-previous_p)*scale/25.465f)<0.2f &&
                   fabsf((float)((int64_t)el-previous_l)*scale/80.0f)<0.2f) ++stable;
                else stable=0;
                previous_p=ep;previous_l=el;oldp=ps;oldl=ls;
            }
        } while(stable<3 && pwm_sample_millis()-stop_start<400);
        if(initialized!=7 || stable<3) success=0;
        else {
            push=push0+(float)((int64_t)ep-origin_p)*scale/25.465f;
            lift=lift0+(float)((int64_t)el-origin_l)*scale/80.0f;
            if(push<0 || push>190 || lift<0 || lift>135) success=0;
            else arm_adopt_feedback_position(push,lift);
        }
    }
    *out_push=push;*out_lift=lift;*out_yaw=arm_yaw_estimated_deg();
    Serial_Printf("#X,%u,%u\n",session,success);
    if(!success) hmi_show_vision_state("DYNAMIC ABORT");
    return success;
}

static uint8_t dynamic_collect_batch(uint8_t batch,const TaskPlan *plan,MatchStats *stats)
{
    uint8_t slot;float push,lift,yaw;
    if(!placement_tray.confirmed) {hmi_show_vision_state("TRAY POSE UNSET");return 0;}
    for(slot=0;slot<3;slot++) {
        /* 从原料观察位开始。下一槽位的料盘转动与视觉追踪并行。 */
        move_all(40,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,YAW_RAW_CENTER_ANGLE_DEG,13);
        set_zhuashou_kai();
        set_wukuaipingtai_weizhi(slot+1);
        if(!dynamic_pick_one(plan->color_order[batch][slot],&push,&lift,&yaw)) return 0;
        /* 抓取后先竖直离盘15mm，再进入原有回收/转盘存料路径。
         * 升降坐标向下为正；保持前推和回转，避免带着低位物块横拖。 */
        lift=fmaxf(0.0f,lift-15.0f);
        move_all(push,ARM_PUSH_SPEED_RPM,200,(int)floorf(lift),ARM_LIFT_SPEED_RPM,200,yaw,13);
        arm_retract_pose_to_yaw(push,(int)ceilf(lift),yaw,placement_tray.yaw_command_deg,
                                ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
        wait_tray_index();
        move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,220,placement_tray.yaw_command_deg,13);
        move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,TRAY_DROPOFF_LIFT_MM,ARM_LIFT_SPEED_RPM,220,placement_tray.yaw_command_deg,13);
        set_zhuashou_kai();stats->grasp_ok++;hmi_show_stats(stats,0);
        move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,220,placement_tray.yaw_command_deg,13);
    }
    move_all(ARM_RETRACT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,placement_tray.yaw_command_deg,13);
    set_wukuaipingtai_weizhi(1);
    return 1;
}
#endif
