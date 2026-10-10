#ifndef RAW_HEIGHT_GRASP_H
#define RAW_HEIGHT_GRASP_H
#include <math.h>
#include <float.h>
#include "raw_height_config.h"
#include "arm_motion_boundary.h"
#ifndef RAW_HEIGHT_FIRST_POSITION_READY
#define RAW_HEIGHT_FIRST_POSITION_READY(batch) 0
#endif
#ifndef RAW_HEIGHT_LAST_GRASP_DEFER
#define RAW_HEIGHT_LAST_GRASP_DEFER(batch,slot,stats,push,lift,yaw) 0
#endif
static uint8_t raw_height_finite(float x) { return x==x && x<=FLT_MAX && x>=-FLT_MAX; }

static uint8_t raw_height_solve(float u,float v,float *push,float *yaw,float *lift)
{
#if RAW_HEIGHT_CALIBRATED
    float denominator,ground_x,ground_y,x,y;
#if !defined(RAW_FULL_FRAME_FIT)
    float cross,previous=0;
    int i,j;
#endif
    if (!raw_height_finite(u)||!raw_height_finite(v)) return 0;
#if defined(RAW_FULL_FRAME_FIT)
    /* The measured homography is extrapolated over the camera frame. */
    if (u<0.0f||u>639.0f||v<0.0f||v>479.0f) return 0;
#else
    for(i=0;i<
#if defined(RAW_SAMPLED_HULL_POINTS)
        RAW_SAMPLED_HULL_POINTS
#else
        4
#endif
        ;i++) {
#if defined(RAW_SAMPLED_HULL_POINTS)
        j=(i+1)%RAW_SAMPLED_HULL_POINTS;
        cross=(raw_sampled_hull_uv[j*2]-raw_sampled_hull_uv[i*2])*(v-raw_sampled_hull_uv[i*2+1])-
              (raw_sampled_hull_uv[j*2+1]-raw_sampled_hull_uv[i*2+1])*(u-raw_sampled_hull_uv[i*2]);
#else
        j=(i+1)%4;
        cross=(raw_corner_uv[j*2]-raw_corner_uv[i*2])*(v-raw_corner_uv[i*2+1])-
              (raw_corner_uv[j*2+1]-raw_corner_uv[i*2+1])*(u-raw_corner_uv[i*2]);
#endif
        if(cross!=0) { if(previous*cross<0) return 0; previous=cross; }
    }
#endif
    denominator=raw_ground_h[6]*u+raw_ground_h[7]*v+raw_ground_h[8];
    if(fabsf(denominator)<1e-9f) return 0;
    ground_x=(raw_ground_h[0]*u+raw_ground_h[1]*v+raw_ground_h[2])/denominator;
    ground_y=(raw_ground_h[3]*u+raw_ground_h[4]*v+raw_ground_h[5])/denominator;
    x=RH_CAMERA_X_MM+(ground_x-RH_CAMERA_X_MM)*(RH_CAMERA_HEIGHT_MM-RH_TARGET_HEIGHT_MM)/RH_CAMERA_HEIGHT_MM-RH_PIVOT_X_MM;
    y=RH_CAMERA_Y_MM+(ground_y-RH_CAMERA_Y_MM)*(RH_CAMERA_HEIGHT_MM-RH_TARGET_HEIGHT_MM)/RH_CAMERA_HEIGHT_MM-RH_PIVOT_Y_MM;
    if(y<=0) return 0;
    *push=(sqrtf(x*x+y*y)-RH_REACH_OFFSET_MM)/RH_REACH_PER_PUSH;
    *yaw=fmodf(RH_YAW_CENTER_DEG+RH_YAW_SIGN*atan2f(x,y)*57.295779513f,360.0f);
    if(*yaw<0) *yaw+=360.0f;
#ifdef RH_GRASP_LIFT_MM
    *lift=RH_GRASP_LIFT_MM;
#else
    *lift=(RH_LIFT_ZERO_HEIGHT_MM-RH_TARGET_HEIGHT_MM)*RH_LIFT_PER_MM;
#endif
    return raw_height_finite(*push)&&raw_height_finite(*yaw)&&raw_height_finite(*lift)&&
        *push>=RH_PUSH_MIN_MM&&*push<=RH_PUSH_MAX_MM&&
        *yaw>=RH_YAW_MIN_DEG&&*yaw<=RH_YAW_MAX_DEG&&*lift>=0&&*lift<=135;
#else
    (void)u;(void)v;(void)push;(void)yaw;(void)lift; return 0;
#endif
}

/* The next position can arrive while the arm returns; leave the UART packet
 * untouched until the arm is ready for another grasp. */
static uint8_t raw_height_wait_prefetched(void)
{
    while(1) {
        if(Serial_GetRxMessage(SERIAL_MSG_POSITION)) return 1;
        if(Serial_RxFlag && Serial_RxType==SERIAL_MSG_ERROR) {
            Serial_GetRxFlag();
            hmi_show_vision_state("VIS ERROR");
            return 0;
        }
        delay_ms1(10);
    }
}

#include "raw_grab_config.h"
/* This older branch defers legacy transfers. Colour-first completes release
 * locally before committing inventory or allowing navigation to continue. */
#ifndef RAW_HEIGHT_LAST_GRASP_COMPLETE
#define RAW_HEIGHT_LAST_GRASP_COMPLETE(batch,slot,stats,push,lift,yaw) 0
#endif
#if RAW_COLOR_FIRST_ENABLED
#include "raw_color_first.h"
#ifndef RAW_HEIGHT_WAIT_TRAY
#define RAW_HEIGHT_WAIT_TRAY() ((void)0)
#endif
static RawTrayInventory raw_tray_inventory;

static uint8_t raw_height_collect_any(uint8_t batch,const TaskPlan *plan,MatchStats *stats)
{
    uint8_t picked,i,colour,destination; float u,v,push,yaw,lift;
    raw_tray_begin(&raw_tray_inventory,plan->color_order[batch]);
    if(!RAW_HEIGHT_FIRST_POSITION_READY(batch)) {
        move_all(40,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,YAW_RAW_CENTER_ANGLE_DEG,13);
        Serial_ClearRxPacket();raw_pending_request(raw_tray_inventory.remaining);
    }
    set_zhuashou_kai();
    for(picked=0;picked<3;++picked) {
        /* Reject duplicates, wrong colours and unreachable replies before
         * changing the tray or commanding the arm. Reacquire the same mask. */
        while(1) {
            if(!raw_height_wait_prefetched()) return 0;
            colour=Serial_RxPacket[8]-'0';
            destination=raw_tray_destination(&raw_tray_inventory,colour);
            for(i=0;i<8;++i) if(Serial_RxPacket[i]<'0'||Serial_RxPacket[i]>'9') break;
            if(destination && i==8 && Serial_RxPacket[9]=='F' && !raw_position_failed()) {
                u=(Serial_RxPacket[0]-'0')*1000+(Serial_RxPacket[1]-'0')*100+(Serial_RxPacket[2]-'0')*10+Serial_RxPacket[3]-'0';
                v=(Serial_RxPacket[4]-'0')*1000+(Serial_RxPacket[5]-'0')*100+(Serial_RxPacket[6]-'0')*10+Serial_RxPacket[7]-'0';
                if(raw_height_solve(u,v,&push,&yaw,&lift)) break;
            }
            hmi_show_vision_state("RAW RETRY");
            Serial_ClearRxPacket();raw_pending_request(raw_tray_inventory.remaining);
        }
        /* Camera/arm is already outside the tray. Index concurrently with
         * the outgoing grasp and return, then wait before descending to tray. */
        set_wukuaipingtai_weizhi(destination);
        move_all(40,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,yaw,13);
        arm_approach_pose(40.0f,push,(int)lift,yaw,ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
        grip_close_and_wait();
        if(RAW_HEIGHT_LAST_GRASP_COMPLETE(batch,picked,stats,push,lift,yaw)) {
            raw_tray_commit(&raw_tray_inventory,colour);
            return 1;
        }
        arm_retract_pose_to_yaw(push,(int)lift,yaw,placement_tray.yaw_command_deg,
                                ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
        RAW_HEIGHT_WAIT_TRAY();
        move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,220,
                 placement_tray.yaw_command_deg,13);
        move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,TRAY_DROPOFF_LIFT_MM,ARM_LIFT_SPEED_RPM,220,
                 placement_tray.yaw_command_deg,13);
        set_zhuashou_kai();raw_tray_commit(&raw_tray_inventory,colour);
        stats->grasp_ok++;hmi_show_stats(stats,0);
        if(picked<2) {
            move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,
                     placement_tray.yaw_command_deg,13);
            move_all(40,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,YAW_RAW_CENTER_ANGLE_DEG,13);
            Serial_ClearRxPacket();raw_pending_request(raw_tray_inventory.remaining);
        }
    }
    move_all(ARM_RETRACT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,
             placement_tray.yaw_command_deg,13);
    set_wukuaipingtai_weizhi(1);
    return 1;
}
#endif

static uint8_t raw_height_collect(uint8_t batch, const TaskPlan *plan, MatchStats *stats)
{
    uint8_t slot,i,expected; float u,v,push,yaw,lift;
    if(!RAW_HEIGHT_CALIBRATED) { hmi_show_vision_state("RAW NEED CAL");return 0; }
    if (!placement_tray.confirmed || placement_tray.push_mm < 1.0f ||
        placement_tray.push_mm > 190.0f ||
        TRAY_DROPOFF_LIFT_MM < 0 || TRAY_DROPOFF_LIFT_MM > 135)
    { hmi_show_vision_state("TRAY POSE UNSET"); return 0; }
#if RAW_COLOR_FIRST_ENABLED
    return raw_height_collect_any(batch,plan,stats);
#endif
    /* Reuse navigation prefetch, already gated on completed camera yaw.
     * Without prefetch, reach the raw view before requesting coordinates. */
    if (!RAW_HEIGHT_FIRST_POSITION_READY(batch)) {
        Serial_ClearRxPacket();
        Serial_SendByte((uint8_t)('j'+batch*3));
        move_all(40,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,YAW_RAW_CENTER_ANGLE_DEG,13);
    }
    set_zhuashou_kai();
    for(slot=0;slot<3;slot++) {
        /* j/k/l first task triplet; m/n/o second task triplet. */
        set_wukuaipingtai_weizhi(slot+1);
        if(!raw_height_wait_prefetched()) return 0;
        if(raw_position_failed()) return 0;
        for(i=0;i<8;i++) if(Serial_RxPacket[i]<'0'||Serial_RxPacket[i]>'9') return 0;
        expected=plan->color_order[batch][slot];
        if(Serial_RxPacket[8]!=(uint8_t)('0'+expected)) return 0;
        u=(Serial_RxPacket[0]-'0')*1000+(Serial_RxPacket[1]-'0')*100+(Serial_RxPacket[2]-'0')*10+Serial_RxPacket[3]-'0';
        v=(Serial_RxPacket[4]-'0')*1000+(Serial_RxPacket[5]-'0')*100+(Serial_RxPacket[6]-'0')*10+Serial_RxPacket[7]-'0';
        if(!raw_height_solve(u,v,&push,&yaw,&lift)) { hmi_show_vision_state("RAW UNREACHABLE");return 0; }
        /* Keep yaw at the safe ready position before moving two axes. */
        move_all(40,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,yaw,13);
        arm_approach_pose(40.0f,push,(int)lift,yaw,ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
        grip_close_and_wait();
        if (RAW_HEIGHT_LAST_GRASP_DEFER(batch,slot,stats,push,lift,yaw)) return 1;
        arm_retract_pose_to_yaw(push,(int)lift,yaw,
                                placement_tray.yaw_command_deg,ARM_PUSH_SPEED_RPM,ARM_LIFT_SPEED_RPM);
        move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,220,
                 placement_tray.yaw_command_deg,13);
        move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,TRAY_DROPOFF_LIFT_MM,ARM_LIFT_SPEED_RPM,220,
                 placement_tray.yaw_command_deg,13);
        set_zhuashou_kai();stats->grasp_ok++;hmi_show_stats(stats,0);
        if(slot<2) {
            /* Start the next colour search after release, before the return
             * motion. No grasp starts until this motion has completed. */
            Serial_ClearRxPacket();
            Serial_SendByte((uint8_t)('j'+batch*3+slot+1));
        }
        if(slot<2) {
            move_all(placement_tray.push_mm,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,
                     placement_tray.yaw_command_deg,13);
            move_all(40,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,YAW_RAW_CENTER_ANGLE_DEG,13);
        }
    }
    /* Raw-to-rough travel pose. Keep the slide at 10 mm after the driver
     * reported protection during the old -120 mm / 1 mm sequence. The last
     * release is already at the tray yaw; do not turn back to raw again. */
    move_all(ARM_RETRACT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,
             placement_tray.yaw_command_deg,13);
    set_wukuaipingtai_weizhi(1);
    return 1;
}
#endif

