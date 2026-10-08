#ifndef NAV_DISTANCE_TEST_H
#define NAV_DISTANCE_TEST_H
#include "../drivers/motor/car_xy_scale.h"
#include "../drivers/motor/can.h"

typedef struct {
    float requested_forward_mm, requested_lateral_mm;
    float yaw_start_deg, yaw_end_deg;
    float encoder_forward_mm, encoder_lateral_mm;
    unsigned motion_error;
    uint8_t encoder_valid, completed;
} NavDistanceTestRecord;
static volatile NavDistanceTestRecord nav_distance_test_records[4];

/* Use the existing screen start handshake; route choices do not move the test.
 * Each segment gets a new token, so an old frozen-start packet cannot launch it. */
static void distance_test_reply(const HMI_RoutePacket *p,uint16_t nonce,unsigned state)
{
    hmi_number("ackseq",p->sequence);
    hmi_number("ackzone",p->start_zone);
    hmi_number("ackmask",p->obstacle_mask);
    hmi_number("acknonce",nonce);
    hmi_number("ackpath",0);
    hmi_number("ackstate",state);
    hmi_command("click b25,1");
}

static void distance_test_screen_start(const char *stage,const char *yaw_text,const char *encoder_text)
{
    static uint16_t nonce;
    HMI_RoutePacket current={0},packet;
    unsigned confirmed=0,waiting=0,elapsed=0,i;
    char command[24];
    if(!++nonce) ++nonce;
    HMI_UnlockRouteConfig();
    hmi_command("page 0");
    hmi_number("runlock",0);
    hmi_number("cfgok",0);
    hmi_number("cfgprobe",0);
    for(i=0;i<25;i++) {
        snprintf(command,sizeof(command),"tsw b%u,1",i);
        hmi_command(command);
    }
    hmi_command("tsw b29,1");
    /* Request the screen's current selection, without competition route planning. */
    hmi_command("click b0,1");
    for(;;) {
        if(HMI_TakeRoutePacket(&packet)) {
            if(packet.kind<=1 && packet.token==0 &&
               (packet.start_zone==1 || packet.start_zone==2)) {
                current=packet; confirmed=packet.kind==1;waiting=elapsed=0;
                distance_test_reply(&current,nonce,confirmed?1:0);
                hmi_set_text("t1",stage);
                hmi_set_text("t2",encoder_text);
                hmi_set_text("t3",yaw_text);
            } else if(confirmed && packet.sequence==current.sequence &&
                      packet.start_zone==current.start_zone &&
                      packet.obstacle_mask==current.obstacle_mask && packet.token==nonce) {
                if(packet.kind==3) {
                    if(!waiting) elapsed=0;
                    waiting=1;
                    distance_test_reply(&current,nonce,3);
                } else if(packet.kind==2 && waiting) {
                    distance_test_reply(&current,nonce,4);
                    HMI_LockRouteConfig();
                    return;
                }
            }
        }
        delay_ms1(20);
        if(waiting) {
            elapsed+=20;
            if(elapsed>=3000) {
                distance_test_reply(&current,nonce,5);
                confirmed=waiting=elapsed=0;
                if(!++nonce) ++nonce;
                hmi_command("click b0,1");
            } else if(elapsed%500==0) distance_test_reply(&current,nonce,3);
        }
    }
}

static int distance_test_yaw(float *yaw)
{
    uint32_t before=imu_angle_sequence();
    unsigned wait;
    for(wait=0;wait<1000;wait+=20) {
        delay_ms1(20);
        imu_scan(fAcc,fGyro,fAngle);
        if(imu_angle_sequence()!=before && isfinite(fAngle[2]) && fabsf(fAngle[2])<=180.1f) {
            *yaw=fAngle[2]; return 1;
        }
    }
    return 0;
}

static int distance_test_wheels(int32_t positions[4])
{
    static const uint8_t address[4]={2,1,3,4};
    uint32_t before[4];
    unsigned i,wait;
    for(i=0;i<4;i++) {
        before[i]=chassis_position_snapshot(address[i],&positions[i]);
        Emm_V5_Read_Sys_Params(address[i],S_CPOS);
        delay_ms1(2);
    }
    for(wait=0;wait<200;wait+=10) {
        unsigned fresh=0;
        delay_ms1(10);
        for(i=0;i<4;i++)
            if(chassis_position_snapshot(address[i],&positions[i])!=before[i]) ++fresh;
        if(fresh==4) return 1;
    }
    return 0;
}

static void nav_distance_test_run(void)
{
    static const char *names[4]={"TEST FORWARD","TEST BACKWARD","TEST LEFT","TEST RIGHT"};
    static const int forward[4]={1,-1,0,0},lateral[4]={0,0,-1,1};
    static const int sign[4]={1,-1,1,-1};
    unsigned index,i;
    char yaw_text[80]="SCREEN START",encoder_text[80]="";
    car_move(0,0,0);
    hmi_command("page 0");
    for(index=0;index<4;index++) {
        int32_t before[4],after[4];
        double wheel[4];
        char text[80];
        float yaw,end_yaw;
        NavDistanceTestRecord record={0};
        if(NAV_DISTANCE_TEST_DIRECTION && index+1!=NAV_DISTANCE_TEST_DIRECTION) continue;
        hmi_show_stats(&match_stats,names[index]);
        snprintf(text,sizeof(text),"%.0fmm @ %.0fRPM",(double)NAV_DISTANCE_TEST_DISTANCE_MM,
                 (double)NAV_DISTANCE_TEST_SPEED);
        if(!nav_distance_test_records[0].completed) hmi_set_text("t3",text);
        distance_test_screen_start(names[index],yaw_text,encoder_text);
        if(!distance_test_yaw(&yaw)) safe_stop(&match_stats,"TEST IMU MISSING");
        record.requested_forward_mm=forward[index]*NAV_DISTANCE_TEST_DISTANCE_MM;
        record.requested_lateral_mm=lateral[index]*NAV_DISTANCE_TEST_DISTANCE_MM;
        record.yaw_start_deg=yaw;
        record.encoder_valid=distance_test_wheels(before);
        /* Use the competition control mode, ramps and distance gains unchanged. */
        PID_car_move_distance(record.requested_forward_mm,record.requested_lateral_mm,
                              yaw,NAV_DISTANCE_TEST_SPEED);
        record.motion_error=PID_motion_error();
        delay_ms1(200);
        if(!distance_test_yaw(&end_yaw)) {
            end_yaw=NAN;
            if(!record.motion_error) record.motion_error=MOTION_IMU_STALE;
        }
        record.yaw_end_deg=end_yaw;
        if(!distance_test_wheels(after)) record.encoder_valid=0;
        if(record.encoder_valid) {
            for(i=0;i<4;i++)
                wheel[i]=((double)after[i]-before[i])*sign[i]*NAV_POSITION_PULSES_PER_REV/65536.0;
            record.encoder_forward_mm=(wheel[0]+wheel[1]+wheel[2]+wheel[3])/(4*CAR_Y_PULSES_PER_MM);
            record.encoder_lateral_mm=(wheel[0]-wheel[1]-wheel[2]+wheel[3])/(4*CAR_X_PULSES_PER_MM);
        }
        record.completed=1;
        nav_distance_test_records[index]=record;
        snprintf(text,sizeof(text),"YAW %.1f > %.1f",(double)yaw,(double)end_yaw);
        snprintf(yaw_text,sizeof(yaw_text),"%s",text);
        hmi_set_text("t3",yaw_text);
        if(record.encoder_valid) {
            snprintf(text,sizeof(text),"ENC F%.0f L%.0f",(double)record.encoder_forward_mm,
                     (double)record.encoder_lateral_mm);
            snprintf(encoder_text,sizeof(encoder_text),"%s",text);
        } else snprintf(encoder_text,sizeof(encoder_text),"ENC NO FEEDBACK");
        hmi_set_text("t2",encoder_text);
        if(record.motion_error)
            safe_stop(&match_stats,record.motion_error==MOTION_IMU_STALE ? "TEST IMU STALE":"TEST POS TIMEOUT");
        /* Keep the result visible until the next screen start. */
    }
    safe_stop(&match_stats,"DISTANCE TEST DONE");
}
#endif
