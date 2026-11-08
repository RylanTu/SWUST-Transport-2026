#ifndef MOTION_CALIBRATION_RUNTIME_H
#define MOTION_CALIBRATION_RUNTIME_H

#include "motion_calibration_plan.h"
#include "../drivers/motor/can_position_trace.h"

/* 运行部分仅由main.c的独立校准入口调用。共用正式驱动/到位检查；
 * 每段发车仍经过屏幕nonce握手，不接受上段残留发车包自动继续。 */
static void motion_calibration_run(void)
{
    static const uint8_t address[4]={2,1,3,4};
    static const int sign[4]={1,-1,1,-1};
    unsigned index,i,count=motion_calibration_count();
    char stage[64],line[96],last_result[96]="",yaw_text[80]="MEASURE CENTER; PRESS START";
    PID_test_log("~MCALACTION:SELECT%u\n",MOTION_CALIBRATION_ACTION);
    PID_test_log("~MCALCFG:MODE%u:ITEM%u:COUNT%u:REPEATS%u:F%.8f:L%.8f:PPREV%.0f:SPEED%.1f:TICK%u\n",
        MOTION_CALIBRATION_MODE,MOTION_CALIBRATION_ITEM,count,MOTION_CALIBRATION_REPEATS,
        (double)CAR_Y_PULSES_PER_MM,(double)CAR_X_PULSES_PER_MM,
        (double)NAV_POSITION_PULSES_PER_REV,(double)MOTION_CALIBRATION_SPEED,NAV_HEADING_CONTROL_PERIOD_MS);
    PID_test_log("~MCALCFG:R%.1f:LINE%.1f:COMP%d:FLOW%d:MEASURED_SCALE1:MANUAL1:FRAME_BODY_FORWARD_RIGHT\n",
        (double)NAV_CURVE_RADIUS_MM,(double)MOTION_CALIBRATION_CURVE_STRAIGHT_MM,
        NAV_CURVE_DISTANCE_COMP_ENABLED,NAV_OPTICAL_FLOW_MODE);
    for(index=0;index<count;index++) {
        MotionCalibrationStep step;
        RoutePathPoint points[3];
        int32_t before[4],after[4];
        uint32_t before_seq[4],before_rx[4],started;
        float yaw,end_yaw,target_f,target_l,nominal_f,nominal_l;
        double wheel[4],encoder_f=0,encoder_l=0;
        unsigned result=1,reason,end_valid;
        if(!motion_calibration_step(index,&step)) {
            safe_stop(&match_stats,"CAL CONFIG ERROR");return;
        }
        if(step.curve) {
            snprintf(stage,sizeof(stage),"CAL %u/%u #%u %s RESET",step.id,count,step.case_id,step.name);
            snprintf(line,sizeof(line),"G%u R%.0f IN%.1f OUT%.1f S%.0f",step.group+1,
                     (double)NAV_CURVE_RADIUS_MM,(double)step.entry_mm,(double)step.exit_mm,(double)step.speed);
        } else {
            snprintf(stage,sizeof(stage),"CAL %u/%u #%u %s %.0fmm",step.id,count,step.case_id,step.name,
                     (double)(fabsf(step.forward_mm)+fabsf(step.lateral_mm)));
            snprintf(line,sizeof(line),"CMD F%.0f L%.0f S%.0f",(double)step.forward_mm,
                      (double)step.lateral_mm,(double)step.speed);
        }
        /* 等待下一段时仍保留上段结果，不能被页面重载立即覆盖。 */
        distance_test_screen_start(stage,MOTION_CALIBRATION_MODE==5?line:yaw_text,last_result[0] ? last_result:line);
        if(!distance_test_yaw(&yaw)) { safe_stop(&match_stats,"CAL IMU MISSING");return; }
        if(!distance_test_wheels(before)) { safe_stop(&match_stats,"CAL ENC MISSING");return; }
        for(i=0;i<4;i++)
            before_seq[i]=chassis_position_timed_snapshot(address[i],&before[i],&before_rx[i]);
        target_f=step.forward_mm;target_l=step.lateral_mm;
        nominal_f=target_f;nominal_l=target_l;
        if(step.curve && !motion_calibration_curve(&step,yaw,points,&target_f,&target_l)) {
            safe_stop(&match_stats,"CAL PATH INVALID");return;
        }
        if(step.curve) {
            float extent=route_smooth_extent(NAV_CURVE_RADIUS_MM);
            nominal_f=step.drive*(step.entry_mm+extent);
            nominal_l=step.drive*step.turn*(step.exit_mm+extent);
        }
        /* 禁止继承上一任务的单次回调、扫码减速或工位专用弯道调整。 */
        PID_set_overlap_work(0);PID_set_arrival_work(0,0);PID_set_scan_vertex(0);
        PID_set_path_calibration_direction(step.drive);
        PID_set_path_cancel_forward_right_exit(0);
        PID_set_path_distance_adjustment(0,0);
        started=pwm_sample_millis();
        PID_test_log("~MCALSIZE:ID%u:GROUP%u:IN%.3f:OUT%.3f:SPEED%.1f\n",step.id,step.group+1,
            (double)step.entry_mm,(double)step.exit_mm,(double)step.speed);
        PID_test_log("~MCALBEGIN:ID%u:CASE%u:KIND%u:DIR%u:REP%u:MS%lu:NOM_F%.3f:NOM_L%.3f:PLAN_F%.3f:PLAN_L%.3f:YAW%.3f:DRIVE%d:TURN%d\n",
            step.id,step.case_id,step.curve,step.direction,step.repeat,(unsigned long)started,
            (double)nominal_f,(double)nominal_l,(double)target_f,(double)target_l,
            (double)yaw,step.drive,step.curve?step.turn:0);
        hmi_set_text("t1",stage);hmi_set_text("t3","RUNNING - WAIT FOR RESULT");
        if(step.curve)
            result=PID_car_move_path_facing_with_corner(points,3,NAV_CURVE_RADIUS_MM,
                yaw,step.speed,0,step.drive,0,0);
        else PID_car_move_distance(step.forward_mm,step.lateral_mm,yaw,step.speed);
        reason=PID_motion_error();
        /* 结束位置是停车后的新鲜反馈。弯道的轮轴积分不是地面X/Y终点。 */
        end_valid=distance_test_yaw(&end_yaw);
        if(!end_valid) { end_yaw=NAN;if(!reason) reason=MOTION_IMU_STALE; }
        end_valid=distance_test_wheels(after);
        if(!end_valid && !reason) reason=MOTION_POSITION_FEEDBACK;
        for(i=0;i<4;i++) {
            uint32_t rx,sequence;
            sequence=chassis_position_timed_snapshot(address[i],&after[i],&rx);
            wheel[i]=((double)after[i]-before[i])*sign[i]*NAV_POSITION_PULSES_PER_REV/65536.0;
            PID_test_log("~MCALW:ID%u:W%u:CPOS0%ld:CPOS1%ld:RX0%lu:RX1%lu:SEQ0%lu:SEQ1%lu:PULSE%.3f:VALID%u\n",
                step.id,address[i],(long)before[i],(long)after[i],(unsigned long)before_rx[i],
                (unsigned long)rx,(unsigned long)before_seq[i],(unsigned long)sequence,wheel[i],end_valid);
        }
        if(end_valid) {
            encoder_f=(wheel[0]+wheel[1]+wheel[2]+wheel[3])/(4*CAR_Y_PULSES_PER_MM);
            encoder_l=(wheel[0]-wheel[1]-wheel[2]+wheel[3])/(4*CAR_X_PULSES_PER_MM);
        }
        PID_test_log("~MCALEND:ID%u:MS%lu:API_MS%lu:OK%u:ERR%u:DEG%u:ENC_VALID%u:BODY_F%.3f:BODY_L%.3f:YAW0%.3f:YAW1%.3f\n",
            step.id,(unsigned long)pwm_sample_millis(),(unsigned long)(pwm_sample_millis()-started),
            result && !reason,reason,PID_motion_feedback_degraded(),end_valid,
            encoder_f,encoder_l,(double)yaw,(double)end_yaw);
        PID_motion_diagnostics();
        if(step.curve) snprintf(last_result,sizeof(last_result),"LAST %u ARC: MEASURE CENTER",step.id);
        else snprintf(last_result,sizeof(last_result),"LAST %u ENC F%.1f L%.1f",step.id,encoder_f,encoder_l);
        hmi_set_text("t2",last_result);
        snprintf(yaw_text,sizeof(yaw_text),"LAST %u Y%.2f > %.2f",step.id,(double)yaw,(double)end_yaw);
        hmi_set_text("t3",yaw_text);
        if(!result || reason) { safe_stop(&match_stats,"CAL MOVE FAILED");return; }
        /* 下一次握手只展示下一段，不移动；测量/摆车由操作者完成。 */
    }
    PID_test_log("~MCALDONE:COUNT%u:HOLD_FINAL_POSITION\n",count);
    hmi_set_text("t1","CAL DONE - MEASURE RESULT");
}

#endif
