#ifndef RAW_HEIGHT_GRASP_H
#define RAW_HEIGHT_GRASP_H
#include <math.h>
#include <float.h>
#include "raw_height_config.h"
static uint8_t raw_height_finite(float x) { return x==x && x<=FLT_MAX && x>=-FLT_MAX; }

static uint8_t raw_height_solve(float u,float v,float *push,float *yaw,float *lift)
{
#if RAW_HEIGHT_CALIBRATED
    float denominator,ground_x,ground_y,x,y,cross,previous=0;
    int i,j;
    if (!raw_height_finite(u)||!raw_height_finite(v)) return 0;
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
static uint8_t raw_height_wait_prefetched(uint32_t timeout_ms)
{
    uint32_t waited=0;
    while(waited<timeout_ms) {
        if(Serial_GetRxMessage(SERIAL_MSG_POSITION)) return 1;
        if(Serial_RxFlag && Serial_RxType==SERIAL_MSG_ERROR) {
            Serial_GetRxFlag();
            hmi_show_vision_state("VIS ERROR");
            return 0;
        }
        delay_ms1(10);
        waited+=10;
    }
    hmi_show_vision_state("VIS TIMEOUT");
    return 0;
}

static uint8_t raw_height_collect(uint8_t batch, const TaskPlan *plan, MatchStats *stats)
{
    uint8_t slot,i,expected; float u,v,push,yaw,lift;
    if(!RAW_HEIGHT_CALIBRATED) { hmi_show_vision_state("RAW NEED CAL");return 0; }
    set_zhuashou_kai();
    move_all(40,1000,200,0,2000,200,YAW_RAW_CENTER_ANGLE_DEG,13);
    for(slot=0;slot<3;slot++) {
        /* j/k/l first task triplet; m/n/o second task triplet. */
        set_wukuaipingtai_weizhi(slot+1);
        if(slot==0) {
            if(!wait_serial_message((uint8_t)('j'+batch*3),SERIAL_MSG_POSITION,VISION_TIMEOUT_MS)) return 0;
        } else if(!raw_height_wait_prefetched(VISION_TIMEOUT_MS)) return 0;
        if(raw_position_failed()) return 0;
        for(i=0;i<8;i++) if(Serial_RxPacket[i]<'0'||Serial_RxPacket[i]>'9') return 0;
        expected=plan->color_order[batch][slot];
        if(Serial_RxPacket[8]!=(uint8_t)('0'+expected)) return 0;
        u=(Serial_RxPacket[0]-'0')*1000+(Serial_RxPacket[1]-'0')*100+(Serial_RxPacket[2]-'0')*10+Serial_RxPacket[3]-'0';
        v=(Serial_RxPacket[4]-'0')*1000+(Serial_RxPacket[5]-'0')*100+(Serial_RxPacket[6]-'0')*10+Serial_RxPacket[7]-'0';
        if(!raw_height_solve(u,v,&push,&yaw,&lift)) { hmi_show_vision_state("RAW UNREACHABLE");return 0; }
        set_zhuashou_kai();
        /* Move horizontally above the object, then lower; never clamp a target. */
        move_all(push,1000,200,0,2000,200,yaw,13);
        move_all(push,1000,200,(int)lift,2000,200,yaw,13);
        grip_close_and_wait();
        move_all(push,1000,200,0,2000,200,yaw,13);
        move_all(-48,1000,200,10,2000,220,YAW_HOME_ANGLE_DEG,13);
        move_all(-48,1000,200,33,2000,220,YAW_HOME_ANGLE_DEG,13);
        set_zhuashou_kai();stats->grasp_ok++;hmi_show_stats(stats,0);
        if(slot<2) {
            /* Start the next colour search after release, before the return
             * motion. No grasp starts until this motion has completed. */
            Serial_ClearRxPacket();
            Serial_SendByte((uint8_t)('j'+batch*3+slot+1));
        }
        move_all(40,1000,200,0,2000,200,YAW_RAW_CENTER_ANGLE_DEG,13);
    }
    set_wukuaipingtai_weizhi(1);
    move_all(-120,1000,200,0,1000,200,YAW_RAW_CENTER_ANGLE_DEG,13);
    return 1;
}
#endif

