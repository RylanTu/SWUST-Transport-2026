#ifndef DYNAMIC_PICK_RUNTIME_H
#define DYNAMIC_PICK_RUNTIME_H
#include <stdlib.h>
#include "raw_carry_profile.h"
#include "raw_return_planner.h"
/* 仅由main.c包含。底盘停稳后运行；不修改导航或三圆的车身航向。
 * D载荷：session/sequence(u16 LE),动作(u8),推/降/角(i16,0.1单位),
 * 图像年龄(u16 ms),闭合时间(u16 ms)。0保持，1追踪，2截获闭爪，3中止，4闭合完成请求，5抬升重搜，6一次下发直降目标。
 * 每次请求带新序号；旧会话、重复包、过期图像都不能重新启动机构。
 * 收包和遥测共用1ms采样时钟，不能用20ms PWM更新节拍替代真实接收时间。 */
uint32_t arm_position_snapshot(uint8_t addr,int32_t *position);
uint32_t arm_position_timed_snapshot(uint8_t addr,int32_t *position,uint32_t *received_ms);
uint32_t can_motion_failure_count(void);
void arm_can_diagnostic(uint8_t addr,uint32_t *queries,uint32_t *received,uint32_t *id,uint8_t *dlc,uint8_t *data);
static void dyn_report_can(void)
{
    uint8_t addr,dlc,data[8];uint32_t queries,received,id;
    /* 只在前台退出时打印，中断不打印、不等待。查询次数不是驱动接受证明。 */
    for(addr=5;addr<=6;addr++) {
        arm_can_diagnostic(addr,&queries,&received,&id,&dlc,data);
        Serial_Printf("~DYNCAN:A%u:Q%lu:RX%lu:ID%lx:D%u:%02x%02x%02x%02x%02x%02x%02x%02x\n",
            addr,(unsigned long)queries,(unsigned long)received,(unsigned long)id,dlc,
            data[0],data[1],data[2],data[3],data[4],data[5],data[6],data[7]);
    }
}
float arm_yaw_estimated_deg(void);
/* 连续目标只更新终点，TIM2每20ms按不超过400°/s推进，不重启普通S曲线。 */
void arm_yaw_track_target(float angle);
void arm_yaw_loaded_target(float target);
void arm_yaw_path_sample(float angle);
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
static void dyn_absolute(uint8_t addr,float pulse,uint16_t speed,uint8_t accel,bool sync)
{
    /* 绝对位置连续覆盖，不能累加相对位移；两轴暂存后统一触发。 */
    Emm_V5_Pos_Control(addr,pulse<0?1:0,speed,accel,
                       (uint32_t)(fabsf(pulse)+0.5f),true,sync);
}

/* 仅成功抓取时供回车规划使用，计时起点取发出闭爪指令的时刻。 */
static uint32_t raw_grasp_started_ms;
static uint8_t raw_pick_retryable;
static uint8_t raw_pick_skipped;
static uint8_t raw_pick_batch;
/* 一槽一次预算：视觉重连/同色重试不能刷新开始时刻。 */
static uint8_t raw_pick_slot_active,raw_pick_slot_budget_set;
static uint32_t raw_pick_slot_start,raw_pick_slot_budget;
static uint8_t dynamic_pick_one(uint8_t colour,float *out_push,float *out_lift,float *out_yaw)
{
    static uint16_t session=0;
    uint16_t seq=0,last_used=0;
    uint32_t sent_at[8]={0},start=pwm_sample_millis(),last_send=start-40,last_command=start;
    uint32_t task_start=raw_pick_slot_active && raw_pick_slot_budget_set ? raw_pick_slot_start:start;
    uint32_t task_budget=raw_pick_slot_active && raw_pick_slot_budget_set ? raw_pick_slot_budget:DYNAMIC_GRASP_TIMEOUT_MS;
    uint8_t timeout_skip=raw_pick_slot_active && raw_pick_slot_budget_set;
    uint32_t last_push=start,last_lift=start,ps=0,ls=0,newseq,received_ms;
    int32_t ep=0,el=0,origin_p=0,origin_l=0;
    float push0=arm_push_command_position(),lift0=arm_lift_command_position();
    float push=push0,lift=lift0,yaw=arm_yaw_estimated_deg();
    float scale=DYNAMIC_GRASP_ENCODER_PULSES_PER_REV/65536.0f;
    uint8_t initialized=0,packet[15],success=0;
    unsigned close_ms=0;
    uint8_t closing=0,reopening=0;
    unsigned direct_depth=0,direct_push=0;
    /* 协议以0.1mm编码，高位和下降/闭爪期间共用同一个目标去重阈值。 */
    const unsigned push_deadband_q10=(unsigned)(RAW_PICK_PUSH_COMMAND_EPS_MM*10.0f+0.5f);
    /* 本地单调计时：视觉提供保守剩余窗口，重复下降包不能延长。 */
    uint32_t cadence_start=0,cadence_window=0;
    uint8_t cadence_active=0;
    uint8_t travel_valid=0;
    float travel_push=0,travel_yaw=0;
    uint8_t high_push_valid=0;
    float high_push_goal=0;
    float recovery_lift=-1; /* 完整恢复目标去重，避免重复启动升降。 */
    uint16_t close_sequence=0;
    uint32_t close_started=0;
    const char *exit_reason="TASK_TIMEOUT";
    raw_pick_retryable=0;
    raw_pick_skipped=0;
    ++session;if(!session) ++session;
    ps=arm_position_snapshot(6,&ep);ls=arm_position_snapshot(5,&el);
    while(Serial_TakeDynamic(packet)) {}
    /* 到站动作可能留下旧缓存。立即请求新样本，初始化等待不驱动机构。 */
    Emm_V5_Read_Sys_Params(5,S_CPOS);
    Emm_V5_Read_Sys_Params(6,S_CPOS);
    while(1) {
        uint32_t now=pwm_sample_millis();
        newseq=arm_position_timed_snapshot(6,&ep,&received_ms);
        if(newseq && newseq!=ps) {ps=newseq;last_push=received_ms;initialized|=1;}
        newseq=arm_position_timed_snapshot(5,&el,&received_ms);
        if(newseq && newseq!=ls) {ls=newseq;last_lift=received_ms;initialized|=2;}
        /* CAN中断可能发生在本轮取now之后。两轴快照读取完再取当前时刻，
         * 否则新反馈比旧now晚1ms时，无符号相减会误判为超时约49天。 */
        now=pwm_sample_millis();
        if(initialized==3 && now-last_push<=60 && now-last_lift<=60 &&
           abs((int32_t)(last_push-last_lift))<=20) {
            origin_p=ep;origin_l=el;initialized=7;
        }
        if(initialized==7) {
            push=push0+(float)((int64_t)ep-origin_p)*scale/25.465f;
            lift=lift0+(float)((int64_t)el-origin_l)*scale/80.0f;
            yaw=arm_yaw_estimated_deg();
        }
        /* 建立基准与运行中断供分开：启动最多500ms取得两轴同期新反馈。
         * 不能把到站前缓存作为原点，也不能以已发命令替代编码器位置。 */
        if((initialized!=7 && now-start>500U) ||
           (initialized==7 && (now-last_push>DYNAMIC_GRASP_FEEDBACK_MS || now-last_lift>DYNAMIC_GRASP_FEEDBACK_MS))) {
            Serial_Printf("~DYNFB:INIT%u:PSEQ%lu:LSEQ%lu:PAGE%lu:LAGE%lu\n",
                          initialized,(unsigned long)ps,(unsigned long)ls,
                          (unsigned long)(now-last_push),(unsigned long)(now-last_lift));
            dyn_report_can();
            exit_reason=initialized==7 ? "FEEDBACK_STALE":"FEEDBACK_INIT_TIMEOUT";break;
        }
        if(initialized==7 && (uint32_t)(now-task_start)>=task_budget) break;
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
                Serial_Printf("#D,%u,%u,%u,%lu,%.2f,%.2f,%.2f,%lu,%lu,%u,%u\n",session,seq,colour,
                              (unsigned long)now,push,lift,arm_yaw_estimated_deg(),
                              (unsigned long)(now-last_push),(unsigned long)(now-last_lift),RAW_INDEXED_STOP_PICK ? 7U:4U,raw_pick_batch);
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
               ((int16_t)(echoed-last_used)<=0 && action!=3) ||
               now-sent_at[echoed%8]>DYNAMIC_GRASP_REPLY_RTT_MS ||
               dyn_u16(packet+11)>DYNAMIC_GRASP_IMAGE_AGE_MS) continue;
            last_used=echoed;last_command=now;
            if(action==10) {
                unsigned seconds=dyn_u16(packet+13);
                if(seconds>=1 && seconds<=300 && !timeout_skip) {
                    task_budget=(uint32_t)seconds*1000U;timeout_skip=1;
                    if(raw_pick_slot_active) {
                        task_start=raw_pick_slot_start;
                        raw_pick_slot_budget=task_budget;raw_pick_slot_budget_set=1;
                    }
                    Serial_Printf("~RAW_TIMEOUT_MS:%lu\n",(unsigned long)task_budget);
                }
                if(timeout_skip) Serial_Printf("#T,%u,%lu\n",session,(unsigned long)(task_budget/1000U));
                continue; /* 配置包不发运动，也不刷新本槽起点。 */
            }
            if(action==11) {
                if(timeout_skip && (uint32_t)(now-task_start)>=task_budget) {
                    raw_pick_skipped=1;success=1;exit_reason="SKIP_TIMEOUT";break;
                }
                continue;
            }
            if(action==9 && colour==5 && !closing && !close_started) {
                raw_pick_skipped=1;success=1;exit_reason="SKIP_BLACK";break;
            }
            if(action==3) {exit_reason="VISION_ABORT";break;}
            if(action==8) {
                if(!direct_depth) {
                    unsigned timing=dyn_u16(packet+13);
                    uint32_t remaining=(timing&255U)*100U;
                    uint32_t budget=(timing>>8)*100U;
                    uint32_t transit=now-sent_at[echoed%8];
                    if(!budget || remaining<=transit+budget) {
                        Serial_Printf("~CADENCE:WINDOW_SHORT\n");continue;
                    }
                    cadence_start=now;cadence_window=remaining-transit;cadence_active=1;
                    Serial_Printf("~CADENCE:LOCK:MS%lu\n",(unsigned long)cadence_window);
                }
                action=6;
            }
            if(cadence_active && !closing && action==2 &&
               (uint32_t)(now-cadence_start)>=cadence_window) {
                Serial_Printf("~CADENCE:CLOSE_EXPIRED\n");continue;
            }
            /* 完成包只表示视觉新图对中；必须同时验收本地PWM闭合完成。
             * 不执行包内位置，避免完成消息造成额外位移。未闭合时不能提前锁存。 */
            if(action==4) {
                if(closing && (uint32_t)(now-close_started)>=close_ms && grip_close_done()) {
                    success=1;exit_reason="COMPLETE";break;
                }
                continue;
            }
            if(action==0) {if(closing) {exit_reason="HOLD_WHILE_CLOSING";break;}dyn_stop();direct_depth=0;travel_valid=0;high_push_valid=0;continue;}
            /* V5重启/丢图：先取消闭爪并开爪，只允许原地抬升，不能横扫。
             * 重复恢复包不重启开爪计时；旧序号仍由上面的公共校验拒绝。 */
            if(action==5 && RAW_INDEXED_STOP_PICK) {
                travel_valid=0;
                high_push_valid=0;
                /* 包内水平姿态可能因传输延迟落后，完全不执行p/a；
                 * 以本地当前轴位置停止水平运动，只执行合法的上抬目标。 */
                if(z<0 || z>135) {exit_reason="RETREAT_RANGE";break;}
                if(z>lift) z=fmaxf(0.0f,lift); /* 旧包不反向，负反馈也不下发负目标。 */
                /* 已发送的相同上抬目标只作心跳，不重启电机斜坡。 */
                if(reopening && fabsf(z-recovery_lift)<.05f) continue;
                if(!reopening) {dyn_stop();grip_close_cancel();grip_open_start();reopening=1;}
                recovery_lift=z;
                closing=0;direct_depth=0;cadence_active=0;
                send_failures=can_motion_failure_count();
                /* 恢复只抬升，但同步批次仍需完整提交5/6两轴。
                 * 前推目标取本轮实际反馈，保持当前位置，不继续旧追踪目标。 */
                dyn_absolute(6,(float)origin_p*scale+(push-push0)*25.465f,ARM_PUSH_SPEED_RPM,200,true);
                dyn_absolute(5,(float)origin_l*scale+(z-lift0)*80.0f,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,true);
                Emm_V5_Synchronous_motion(0);
                if(can_motion_failure_count()!=send_failures) {exit_reason="RETREAT_CAN";break;}
                continue;
            }
            if(reopening) {if(!grip_close_done()) continue;reopening=0;}
            /* V7高位空载转场：完整目标只发一次，重复请求只保持通信心跳。
             * 不允许用该动作下降、闭爪或越过原料侧机械范围。 */
            if(action==7 && RAW_INDEXED_STOP_PICK) {
                if(closing || direct_depth || fabsf(lift)>.5f || fabsf(z)>.1f ||
                   p<1 || p>200 || a<ARM_FORWARD_YAW_DEG-50 || a>ARM_FORWARD_YAW_DEG+50) {
                    exit_reason="TRAVEL_RANGE";break;
                }
                if(!travel_valid || fabsf(p-travel_push)>.05f || fabsf(a-travel_yaw)>.05f) {
                    send_failures=can_motion_failure_count();
                    dyn_absolute(6,(float)origin_p*scale+(p-push0)*25.465f,RAW_TARGET_APPROACH_PUSH_RPM,230,false);
                    set_yuantai_rate(a,RAW_TARGET_APPROACH_YAW_RATE_DEG_S);
                    if(can_motion_failure_count()!=send_failures) {exit_reason="TARGET_CAN";break;}
                    travel_push=p;travel_yaw=a;travel_valid=1;
                    high_push_goal=p;high_push_valid=1;
                }
                continue;
            }
            travel_valid=0;
            /* 高位跟随包依据较早的反馈生成。绝对目标和当前反馈都在行程内时，
             * 按本轮实际位置限制前推步长，避免轴还在运动时因反馈差中止。 */
            if(RAW_INDEXED_STOP_PICK && action==1 && !closing && !direct_depth &&
               fabsf(lift)<=.5f && fabsf(z)<=.5f && p>=1 && p<=200 && push>=1 && push<=200 &&
               fabsf(p-push)>25.0f)
                p=push+copysignf(24.9f,p-push);
            /* 双重工作域：主控保留硬限位，视觉再检查标定的扫掠安全区。
             * 原料区低位必须离开车载盘，不接受跨越整车的目标跳变。 */
            /* 重装后沿用正前方两侧各50度的追踪范围。 */
            if((action>2 && !(action==6 && RAW_INDEXED_STOP_PICK)) ||
               p<(RAW_INDEXED_STOP_PICK ? 1:25) || p>200 || z<0 || z>135 ||
               a<ARM_FORWARD_YAW_DEG-50.0f || a>ARM_FORWARD_YAW_DEG+50.0f ||
               fabsf(p-push)>25 || (action!=6 && fabsf(z-lift)>12) || fabsf(a-yaw)>12) {
                /* 前台记录被拒绝的目标、同期反馈和差值，不改原有限位。 */
                Serial_Printf("~DYNRANGE:S%u:A%u:GOAL%.2f,%.2f,%.2f:POSE%.2f,%.2f,%.2f:DELTA%.2f,%.2f,%.2f\n",
                              echoed,action,p,z,a,push,lift,yaw,p-push,z-lift,a-yaw);
                exit_reason="TARGET_RANGE";break;
            }
            /* 高位交接只更新前推和回转。升降已在高位，不用等两轴同步广播。
             * 同一前推目标保持电机原有运动，避免视觉每帧重启加速曲线。 */
            if(RAW_INDEXED_STOP_PICK && action==1 && !closing && !direct_depth &&
               fabsf(lift)<=.5f && fabsf(z)<=.05f) {
                if(!high_push_valid || fabsf(p-high_push_goal)>=RAW_PICK_PUSH_COMMAND_EPS_MM) {
                    send_failures=can_motion_failure_count();
                    dyn_absolute(6,(float)origin_p*scale+(p-push0)*25.465f,RAW_PICK_PUSH_ALIGN_RPM,230,false);
                    if(can_motion_failure_count()!=send_failures) {exit_reason="TARGET_CAN";break;}
                    high_push_goal=p;high_push_valid=1;
                }
                arm_yaw_track_target(a);
                continue;
            }
            high_push_valid=0;
            if(action==6) {
                unsigned depth=dyn_u16(packet+7),push_target=dyn_u16(packet+5);
                /* 只接受本次锁定的抓取深度。水平跟踪直接更新前推，不刷新升降电机的减速曲线。 */
                if(closing || depth==0 || depth>450U || z<lift-.5f ||
                   (direct_depth && depth!=direct_depth)) {
                    Serial_Printf("~DYNDESCENT:DEPTH%u:LOCK%u:Z%.2f:L%.2f:CLOSE%u\n",
                                  depth,direct_depth,z,lift,closing);
                    exit_reason="DIRECT_DESCENT_RANGE";break;
                }
                send_failures=can_motion_failure_count();
                if(!direct_depth)
                    dyn_absolute(5,(float)origin_l*scale+(z-lift0)*80.0f,ARM_LIFT_SPEED_RPM,240,false);
                if(!direct_depth || (unsigned)abs((int)push_target-(int)direct_push)>=push_deadband_q10)
                    dyn_absolute(6,(float)origin_p*scale+(p-push0)*25.465f,RAW_PICK_PUSH_TRACK_RPM,230,false);
                if(can_motion_failure_count()!=send_failures) {exit_reason="TARGET_CAN";break;}
                if(!direct_depth || (unsigned)abs((int)push_target-(int)direct_push)>=push_deadband_q10) direct_push=push_target;
                direct_depth=depth;
                arm_yaw_track_target(a);
                continue;
            }
            /* 闭口期间只允许小幅水平跟随，不得抬升、继续下降或突然扫向别处。 */
            if(closing && (fabsf(z-lift)>1.5f || fabsf(p-push)>8 || fabsf(a-yaw)>3)) {exit_reason="CLOSING_STEP";break;}
            if(action==2 && (dyn_u16(packet+13)<40 || dyn_u16(packet+13)>400 ||
               fabsf(z-lift)>1.5f || fabsf(p-push)>8 || fabsf(a-yaw)>3)) {exit_reason="CLOSE_RANGE";break;}
            send_failures=can_motion_failure_count();
            if(RAW_INDEXED_STOP_PICK && direct_depth) {
                /* 直降已把完整高度交给驱动器。到高度闭爪/闭合跟随不能用
                 * 每帧略有噪声的反馈位置覆盖原升降目标，也不能重复同步起停。
                 * 只更新确实变化的前推；低位步幅和闭爪范围仍由上面验收。 */
                unsigned push_target=dyn_u16(packet+5);
                if((unsigned)abs((int)push_target-(int)direct_push)>=push_deadband_q10) {
                    dyn_absolute(6,(float)origin_p*scale+(p-push0)*25.465f,RAW_PICK_PUSH_TRACK_RPM,230,false);
                    direct_push=push_target;
                }
            } else {
                /* 高位搜索走长行程，低位跟随与闭爪使用原前推速度。 */
                uint16_t push_speed=(RAW_INDEXED_STOP_PICK && action==1 && !closing &&
                                     fabsf(lift)<=.5f && fabsf(z)<=.5f) ?
                                    RAW_PICK_PUSH_SCAN_RPM : ARM_PUSH_SPEED_RPM;
                send_failures=can_motion_failure_count();
                dyn_absolute(6,(float)origin_p*scale+(p-push0)*25.465f,push_speed,200,true);
                dyn_absolute(5,(float)origin_l*scale+(z-lift0)*80.0f,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,true);
                Emm_V5_Synchronous_motion(0);
            }
            /* 前台同步调用有界等待CAN队列完成；已知发送失败时不能继续闭爪或宣告成功。 */
            if(can_motion_failure_count()!=send_failures) {exit_reason="TARGET_CAN";break;}
            /* 跟踪包连续更新目标，沿用当前角速度，不能每帧重启搜索缓动。
             * action 7 的完整观察位转场仍单独使用慢速搜索曲线。 */
            arm_yaw_track_target(a);
            if(action==2 && !closing) {
                close_ms=dyn_u16(packet+13);
                /* 最终短程截获只允许近距离，闭爪按PWM到位验收，不能声称有夹持传感器。 */
                if(close_ms<40 || close_ms>400 || fabsf(z-lift)>1.5f ||
                   fabsf(p-push)>8 || fabsf(a-yaw)>3) {exit_reason="CLOSE_RANGE";break;}
                /* ACCEPTED仅代表接受；闭合由TIM2执行，前台继续处理跟随目标。 */
                Serial_Printf("#A,%u,%u,ACCEPTED\n",session,echoed);
                close_sequence=echoed;close_started=pwm_sample_millis();closing=1;
                grip_close_start(close_ms);
            }
        }
        if(now-last_command>DYNAMIC_GRASP_COMMAND_MS) {
            if(closing) {exit_reason="CLOSING_COMMAND_TIMEOUT";break;}
            dyn_stop(); /* 命令失联时停轴；恢复后允许重新下发同一个有限目标。 */
            direct_depth=0;
            last_command=now;
        }
        now=pwm_sample_millis();
        /* PWM到位本身不退出；V4视觉完成包与新鲜反馈共同结束跟随。 */
        delay_ms1(2);
    }
    if(timeout_skip && !success && !strcmp(exit_reason,"TASK_TIMEOUT") && initialized==7) {
        raw_pick_skipped=1;success=1;exit_reason="SKIP_TIMEOUT";
    }
    if(closing && (!success || raw_pick_skipped)) grip_close_cancel();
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
        if(initialized!=7 || stable<3) {if(success) exit_reason="FINAL_FEEDBACK";success=0;}
        else {
            push=push0+(float)((int64_t)ep-origin_p)*scale/25.465f;
            lift=lift0+(float)((int64_t)el-origin_l)*scale/80.0f;
            if(push<0 || push>200 || lift<0 || lift>135)
                Serial_Printf("~DYNFEEDBACK:RANGE:P%.2f:L%.2f\n",push,lift);
            /* 用实测位置续算旧接口的相对步数，交给后续流程的绝对目标则保持合法。 */
            arm_adopt_feedback_position(push,lift);
            /* 仅空爪视觉目标异常可撤回；反馈/CAN故障及已闭爪状态不自动运动。 */
            raw_pick_retryable=!success && !closing && !close_started &&
                push>=0 && push<=200 && lift>=-.5f && lift<=135 &&
                (!strcmp(exit_reason,"DIRECT_DESCENT_RANGE") ||
                 !strcmp(exit_reason,"TARGET_RANGE") ||
                 !strcmp(exit_reason,"TRAVEL_RANGE") ||
                 !strcmp(exit_reason,"VISION_ABORT") ||
                 !strcmp(exit_reason,"TASK_TIMEOUT"));
        }
    }
    if(success && !raw_pick_skipped) raw_grasp_started_ms=close_started;
    *out_push=fminf(200.0f,fmaxf(0.0f,push));
    *out_lift=fminf(135.0f,fmaxf(0.0f,lift));
    *out_yaw=arm_yaw_estimated_deg();
    Serial_Printf("~DYNEND:%s:SEQ%u:P%.2f:L%.2f:Y%.2f\n",exit_reason,seq,push,lift,*out_yaw);
    Serial_Printf("#X,%u,%u\n",session,success);
    if(!success) hmi_show_vision_state("DYNAMIC ABORT");
    return success;
}

/* 抬升与规划计算并行，抬起后执行整段连续回车；不请求额外视觉。
 * 20ms共用进度生成绝对前推目标和PWM角度，避免相对步数叠加。
 * 起点绑定新反馈；结束重新绑定实测位置，不能把计划终点冒充反馈。 */
static uint8_t raw_carry_to_tray(float push,float yaw,uint32_t grasp_ms,uint8_t remaining)
{
    int32_t origin=0,position=0;
    uint32_t received=0,seq,old_seq,start,now,last_send,failures,plan_started;
    unsigned return_slot;
    float duration,goal_push,goal_yaw,actual=push,previous=push;
    uint32_t stable=0,previous_ms=0;
    float pulse_scale=DYNAMIC_GRASP_ENCODER_PULSES_PER_REV/65536.0f;
    RawReturnPlan path={0};
    RawReturnGeometry geometry={RAW_RETURN_DISK_CENTER_X_MM,RAW_RETURN_DISK_CENTER_Y_MM,
        RH_REACH_OFFSET_MM,RH_REACH_PER_PUSH,ARM_FORWARD_YAW_DEG,-RH_YAW_SIGN,
        RH_PUSH_MIN_MM,RH_PUSH_MAX_MM,RH_YAW_MIN_DEG,RH_YAW_MAX_DEG,
        100.f,RAW_RETURN_CLEARANCE_MM,RAW_RETURN_PHASE_ERROR_DEG,RAW_RETURN_DISK_SPEED_BOUND_DEG_S,
        RAW_RETURN_PUSH_RATE_MM_S,RAW_RETURN_YAW_RATE_DEG_S,
        TRAY_INDEX_ARM_CLEAR_YAW_DEG,placement_tray.push_mm+RAW_TRAY_BYPASS_EXTRA_MM};
    (void)grasp_ms; /* 固定停位不随抓取时间改变。 */
    /* 闭爪已完成：先发完整高位目标，让反馈查询和路径计算与抬升重叠。
     * 回车横向轨迹仍在下面arm_wait_lift()之后才能启动。 */
    move_all1(push,RAW_PICK_PUSH_TRAVEL_RPM,200,0,ARM_LIFT_SPEED_RPM,RAW_PICK_LIFT_UP_ACCEL,yaw,13);
    old_seq=arm_position_timed_snapshot(6,&origin,&received);
    start=pwm_sample_millis();
    do {
        Emm_V5_Read_Sys_Params(6,S_CPOS);
        delay_ms1(10);
        seq=arm_position_timed_snapshot(6,&origin,&received);
        if(seq && seq!=old_seq && (uint32_t)(pwm_sample_millis()-received)<120U) break;
    } while((uint32_t)(pwm_sample_millis()-start)<300U);
    if(!seq || seq==old_seq || (uint32_t)(pwm_sample_millis()-received)>=120U) {
        hmi_show_vision_state("CARRY START FEEDBACK");return 0;
    }
    plan_started=pwm_sample_millis();
    /* 抬升已在入口启动；当前仍沿用用户指定的静盘回车模型。 */
    if(!raw_return_fixed_slot(push,yaw,placement_tray.push_mm,placement_tray.yaw_command_deg,
                              &geometry,&path,&return_slot)) {
        Serial_Printf("~CARRY:FIXED_RANGE:P%.2f:Y%.2f\n",push,yaw);
        arm_wait_lift();
        hmi_show_vision_state("CARRY FIXED RANGE");
        return 0;
    }
    duration=path.seconds*1000.f;
    Serial_Printf("~CARRY:FIXED:SLOT%u:MS%.0f:P1=%.1f:Y1=%.1f:LEFT%u:SETUP%lu:SHORT%u\n",
                 return_slot,duration,path.q[1][0],path.q[1][1],remaining,
                 (unsigned long)(pwm_sample_millis()-plan_started),(unsigned)isfinite(path.gap));
    arm_wait_lift();
    /* 起动时等待查询回包，避免计算/日志耗时使起动前样本过期。 */
    old_seq=arm_position_timed_snapshot(6,&position,&received);
    start=pwm_sample_millis();
    do {
        Emm_V5_Read_Sys_Params(6,S_CPOS);
        delay_ms1(10);
        seq=arm_position_timed_snapshot(6,&position,&received);
        if(seq && seq!=old_seq && (uint32_t)(pwm_sample_millis()-received)<120U) break;
    } while((uint32_t)(pwm_sample_millis()-start)<300U);
    if(!seq || seq==old_seq || (uint32_t)(pwm_sample_millis()-received)>=120U) {
        Serial_Printf("~CARRY:START_FEEDBACK_TIMEOUT\n");
        return 0;
    }
    start=pwm_sample_millis();
    last_send=start-20U;
    old_seq=seq;failures=can_motion_failure_count();
    for(;;) {
        float t;
        seq=arm_position_timed_snapshot(6,&position,&received);
        /* 快照期间CAN中断可能更新接收时间，必须随后再取now。 */
        now=pwm_sample_millis();
        t=(float)(uint32_t)(now-start)/duration;
        if(seq && seq!=old_seq) {
            uint32_t dt=received-previous_ms;
            old_seq=seq;
            actual=push+(float)((double)position-origin)*pulse_scale/25.465f;
            if(t>=1 && previous_ms && dt>=20U && dt<=120U &&
               fabsf(actual-placement_tray.push_mm)<=1.0f &&
               fabsf(actual-previous)*1000.0f/dt<=5.0f) stable+=dt;
            else stable=0;
            previous=actual;previous_ms=received;
        }
        if((uint32_t)(now-received)>300U || can_motion_failure_count()!=failures ||
           (float)(uint32_t)(now-start)>duration+1500.0f) {
            Serial_Printf("~CARRY:EXEC_FAIL:AGE%lu:CAN%lu:ELAPSED%lu\n",
                (unsigned long)(now-received),
                (unsigned long)(can_motion_failure_count()-failures),
                (unsigned long)(now-start));
            /* 失败不能进入下降放料；保留最后有效位置，供下一次明确恢复。 */
            dyn_stop();arm_adopt_feedback_position(actual,0);
            hmi_show_vision_state("CARRY TRACK TIMEOUT");return 0;
        }
        if(t>=1 && stable>=60U) break;
        if((uint32_t)(now-last_send)>=20U) {
            raw_return_sample(&path,t,&goal_push,&goal_yaw);
            /* 终点发一次后等待反馈，不重复重启驱动器终点制动。 */
            if((float)(uint32_t)(last_send-start)<duration || last_send==start-20U) {
                dyn_absolute(6,(float)origin*pulse_scale+(goal_push-push)*25.465f,
                             RAW_PICK_PUSH_TRAVEL_RPM,230,false);
                arm_yaw_path_sample(goal_yaw);
            }
            Emm_V5_Read_Sys_Params(6,S_CPOS);
            last_send=now;
        }
        delay_ms1(2);
    }
    arm_adopt_feedback_position(actual,0);
    return 1;
}

static uint8_t dynamic_collect_batch(uint8_t batch,const TaskPlan *plan,MatchStats *stats)
{
    uint8_t slot,skipped=0;float push,lift,yaw;uint32_t grasp_ms;
    raw_pick_batch=batch;
    if(!placement_tray.confirmed) {hmi_show_vision_state("TRAY POSE UNSET");return 0;}
    for(slot=0;slot<3;slot++) {
        /* 从原料观察位开始。下一槽位的料盘转动与视觉追踪并行。 */
        set_wukuaipingtai_after_arm_yaw(slot+1,TRAY_INDEX_ARM_CLEAR_YAW_DEG);
        /* 回观察位是空载转场；到位后的视觉遍历使用独立慢速参数。 */
        set_yuantai_rate(RAW_PICK_OBSERVE_YAW_DEG,RAW_OBSERVE_TRANSFER_YAW_RATE_DEG_S);
        move_all(RAW_PICK_OBSERVE_PUSH_MM,RAW_OBSERVE_TRANSFER_PUSH_RPM,200,0,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,RAW_PICK_OBSERVE_YAW_DEG,13);
        set_zhuashou_kai();
        raw_pick_slot_active=1;raw_pick_slot_budget_set=0;
        raw_pick_slot_start=pwm_sample_millis();
        while(!dynamic_pick_one(plan->color_order[batch][slot],&push,&lift,&yaw)) {
            uint32_t failures;
            if(!raw_pick_retryable) return 0;
            failures=can_motion_failure_count();
            Serial_Printf("~DYNRECOVER:B%u:SLOT%u:COLOR%u\n",batch,slot,plan->color_order[batch][slot]);
            /* 先保持水平位置竖直脱离，再高位回观察位；同色新会话，不增加抓取计数。 */
            move_all(push,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
            if(can_motion_failure_count()!=failures) return 0;
            move_all(RAW_PICK_OBSERVE_PUSH_MM,RAW_OBSERVE_TRANSFER_PUSH_RPM,200,0,
                     ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,RAW_PICK_OBSERVE_YAW_DEG,13);
            if(can_motion_failure_count()!=failures) return 0;
            set_zhuashou_kai();
        }
        raw_pick_slot_active=0;
        if(raw_pick_skipped) {
            uint32_t failures=can_motion_failure_count();
            ++skipped;
            Serial_Printf("~RAW_SKIP:B%u:SLOT%u:COLOR%u\n",batch,slot,plan->color_order[batch][slot]);
            /* 超时可能发生在下降或闭爪中：原位松爪，再竖直离开，最后才转场。 */
            set_zhuashou_kai();
            move_all(push,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,yaw,13);
            if(can_motion_failure_count()!=failures) return 0;
            if(slot==2) {
                /* 空爪回高位车盘角，再交给原离站收回；不闭爪、不增加抓取计数。 */
                arm_retract_pose_to_yaw(push,0,yaw,placement_tray.yaw_command_deg,ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
                if(can_motion_failure_count()!=failures) return 0;
            }
            continue;
        }
        grasp_ms=raw_grasp_started_ms;
        /* 第三块抓完后盘上才为空；第二块不能凭颜色顺序猜哪侧已取走。
         * 抬升在回车入口启动，与路径计算并行，避免再串行等待计算。 */
        if(!raw_carry_to_tray(push,yaw,grasp_ms,(uint8_t)(2-slot+skipped))) return 0;
        wait_tray_index();
        move_all(placement_tray.push_mm,RAW_PICK_PUSH_TRAVEL_RPM,220,TRAY_DROPOFF_LIFT_MM,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,placement_tray.yaw_command_deg,13);
        (void)arm_lift_release_ready();
        set_zhuashou_kai();stats->grasp_ok++;hmi_show_stats(stats,0);
        if(slot<2)
            move_all(placement_tray.push_mm,RAW_PICK_PUSH_TRAVEL_RPM,200,0,ARM_LIFT_SPEED_RPM,ARM_LIFT_TRANSFER_ACCEL,placement_tray.yaw_command_deg,13);
    }
    /* 三件均已松爪入盘；最后一次上抬和收回留给道路启动后的回调；
     * 不能提前换盘，回调先收回再索引，并保留中心横移的0度收纳。 */
    tray_clearance_pending=1;
    return 1;
}
#endif

