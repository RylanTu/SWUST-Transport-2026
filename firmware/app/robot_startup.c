#include "robot_internal.h"
#include "start_heading_prepare.h"
void start_projection_prepare(void);
void start_projection_restore(void);

typedef struct
{
    HMI_RoutePacket current;
    uint8_t valid,confirmed,waiting,started,button_up,low_ticks,reply;
    uint16_t nonce,elapsed;
} PrestartState;
typedef struct {
    HMI_RoutePacket request;
    uint16_t ticks;
    uint8_t active,pending,state,error,quality,coverage,result;
} CalibrationBridge;
static char tjcstr[100];
static uint8_t start_projection_pending;

static uint8_t prestart_receive(PrestartState *s,const HMI_RoutePacket *p);
static uint8_t prestart_tick(PrestartState *s,uint8_t pressed);
static void hmi_prestart_reply(const PrestartState *s);
static uint8_t cal_request(CalibrationBridge *s,const HMI_RoutePacket *p);
static int cal_hex(uint8_t c);
static uint8_t cal_receive(CalibrationBridge *s,const uint8_t *p);
static uint8_t cal_tick(CalibrationBridge *s);
static void hmi_calibration_reply(const CalibrationBridge *s);

static uint8_t prestart_receive(PrestartState *s,const HMI_RoutePacket *p)
{
    if(s->started) return 255;
    if(p->kind==4) return 255; /* handled only by the parked calibration bridge */
    if(p->kind<=1)
    {
        if(p->token!=0) return 255;
        s->current=*p; s->waiting=0; s->elapsed=0;
        nav_mission.valid=0;
        s->valid=(p->start_zone==1 || p->start_zone==2) && !(p->obstacle_mask & ~NAV_MASK_ALL);
        if(p->kind==1 && s->valid)
            s->valid=nav_prepare_mission(p->start_zone,p->obstacle_mask,p->sequence);
        s->confirmed=(p->kind==1 && s->valid);
        s->reply=!s->valid?2:(s->confirmed?1:0);
        return s->reply;
    }
    /* Screen start request: validate the confirmed snapshot first, then ask the
     * HMI to freeze and resend it as kind 2. Repeated requests are harmless. */
    if(p->kind==3 && s->confirmed && s->valid && nav_mission.valid &&
       nav_mission.sequence==p->sequence && nav_mission.zone==p->start_zone &&
       nav_mission.mask==p->obstacle_mask &&
       p->sequence==s->current.sequence && p->start_zone==s->current.start_zone &&
       p->obstacle_mask==s->current.obstacle_mask && p->token==s->nonce)
    {
        s->waiting=1;s->reply=3;return 3;
    }
    if(p->kind==2 && s->waiting && s->confirmed && s->valid && nav_mission.valid &&
       nav_mission.sequence==p->sequence && nav_mission.zone==p->start_zone &&
       nav_mission.mask==p->obstacle_mask &&
       p->sequence==s->current.sequence && p->start_zone==s->current.start_zone &&
       p->obstacle_mask==s->current.obstacle_mask && p->token==s->nonce)
    {
        s->started=1;s->waiting=0;s->reply=4;return 4;
    }
    return 255;
}
static uint8_t prestart_tick(PrestartState *s,uint8_t pressed)
{
    if(s->started) return 255;
    if(s->waiting && ++s->elapsed>=150)
    {
        s->waiting=0;s->confirmed=0;nav_mission.valid=0;s->reply=5;return 5;
    }
    if(!pressed) {s->button_up=1;s->low_ticks=0;return 255;}
    if(s->low_ticks<3) ++s->low_ticks;
    if(s->low_ticks!=3 || !s->button_up) return 255;
    s->button_up=0;
    if(s->waiting) return 255;
    if(!s->confirmed || !s->valid) {s->reply=s->valid?6:2;return s->reply;}
    /* The PC9 button issues the same request as the screen Start button.
     * Use the confirmed route and the same snapshot/nonce validation. */
    {
        HMI_RoutePacket request=s->current;
        request.kind=3;
        request.token=s->nonce;
        return prestart_receive(s,&request);
    }
}
/* PRESTART_TEST_END */

void hmi_command(const char *command)
{
    HMISends((char *)command);HMISendb(0xff);
}
void hmi_number(const char *name,uint32_t value)
{
    char command[48];snprintf(command,sizeof(command),"%s=%u",name,(unsigned)value);
    hmi_command(command);
}
static uint8_t hmi_route_reply_valid;
static uint32_t hmi_route_reply_snapshot[6];
static void hmi_prestart_reply(const PrestartState *s)
{
    uint32_t snapshot[6];
    uint8_t i, changed=!hmi_route_reply_valid;
    snapshot[0]=s->current.sequence;
    snapshot[1]=s->current.start_zone;
    snapshot[2]=s->current.obstacle_mask;
    snapshot[3]=s->nonce;
    snapshot[4]=nav_mission.valid?nav_mission.preview:0;
    snapshot[5]=s->reply;
    for(i=0;i<6;i++) if(snapshot[i]!=hmi_route_reply_snapshot[i]) changed=1;
    /* State 3 must repeat the start handshake if its response was lost. */
    if(!changed && s->reply!=3) return;
    for(i=0;i<6;i++) hmi_route_reply_snapshot[i]=snapshot[i];
    hmi_route_reply_valid=1;
    /* Reply on the current page: forcing page 0 reloads and flashes the map. */
    /* Callback compares sequence AND full selection; stale replies do not overwrite edits. */
    hmi_number("ackseq",s->current.sequence);
    hmi_number("ackzone",s->current.start_zone);
    hmi_number("ackmask",s->current.obstacle_mask);
    hmi_number("acknonce",s->nonce);
    hmi_number("ackpath",nav_mission.valid?nav_mission.preview:0);
    hmi_number("ackstate",s->reply);
    hmi_command("click b25,1");
}
/* CAL_BRIDGE_TEST_BEGIN: no camera, screen, serial or motor I/O. */

static uint8_t cal_request(CalibrationBridge *s,const HMI_RoutePacket *p)
{
    if(p->kind!=4 || p->token<1 || p->token>9 || p->start_zone<1 ||
       p->start_zone>2 || p->obstacle_mask>6 || s->pending) return 0;
    if(s->request.kind==4 && s->state && p->sequence==s->request.sequence &&
       p->token==s->request.token && p->start_zone==s->request.start_zone &&
       p->obstacle_mask==s->request.obstacle_mask) return 3; /* replay completed reply */
    s->request=*p;s->ticks=0;s->error=s->quality=s->coverage=s->result=0;
    if(!s->active && p->token!=1 && p->token!=5)
    {s->state=10;s->error=3;return 2;}
    s->active=1;s->pending=1;return 1;
}
static int cal_hex(uint8_t c)
{
    if(c>='0' && c<='9') return c-'0';
    if(c>='A' && c<='F') return c-'A'+10;
    return -1;
}
static uint8_t cal_receive(CalibrationBridge *s,const uint8_t *p)
{
    const char events[]=" APTWXD789";
    uint16_t sequence=0,quality,coverage;
    uint8_t i,event;
    int digit;
    if(!s->pending || p[14]!=0) return 0;
    for(i=0;i<4;++i) {digit=cal_hex(p[i]);if(digit<0) return 0;sequence=(sequence<<4)|(uint16_t)digit;}
    if(sequence!=s->request.sequence || p[5]!='0'+s->request.start_zone ||
       p[6]!='0'+s->request.obstacle_mask) return 0;
    for(i=7;i<14;++i) if(p[i]<'0' || p[i]>'9') return 0;
    quality=(p[7]-'0')*100+(p[8]-'0')*10+p[9]-'0';
    coverage=(p[10]-'0')*100+(p[11]-'0')*10+p[12]-'0';
    if(quality>100 || coverage>100) return 0;
    event=p[4];
    if(event!='E' && event!=events[s->request.token] && !(s->request.token==1 && event=='L')) return 0;
    if(event!='E' && p[13]>'6') return 0;
    s->pending=0;s->quality=(uint8_t)quality;s->coverage=(uint8_t)coverage;s->result=p[13]-'0';
    s->state=event=='E'?10:(event=='L'?11:(uint8_t)s->request.token);
    s->error=event=='E'?s->result:0;
    if(event=='W' || event=='X') s->active=0;
    return 1;
}
static uint8_t cal_tick(CalibrationBridge *s)
{
    if(s->pending && ++s->ticks>=400)
    {s->pending=0;s->state=10;s->error=10;return 1;}
    return 0;
}
/* CAL_BRIDGE_TEST_END */

static void hmi_calibration_reply(const CalibrationBridge *s)
{
    hmi_number("calack",s->request.sequence);
    hmi_number("calstate",s->state);
    hmi_number("calerror",s->error);
    hmi_number("calquality",s->quality);
    hmi_number("calcover",s->coverage);
    hmi_number("calresult",s->result);
    snprintf(tjcstr,sizeof(tjcstr),"Q%u%% C%u%% COLOR%u",
        (unsigned)s->quality,(unsigned)s->coverage,(unsigned)(s->state==10?0:s->result));
    hmi_set_text("t16",tjcstr);
    hmi_command("click b47,1");
}

/* SCREEN_IMU_IMPL_BEGIN */
static uint8_t screen_imu_hold;
static uint16_t screen_imu_sequence;
static uint8_t screen_imu_seen;

uint8_t screen_imu_handle(const HMI_RoutePacket *packet)
{
    if (packet->kind != 6) return 0;
    if (packet->token == 2) {
        screen_imu_hold = 0;
        hmi_set_text("t1", "IMU EXIT");
        return 1;
    }
    if (packet->token == 3) {
        screen_imu_hold = 1;
        car_move(0, 0, 0);
        hmi_set_text("t1", "IMU READY / CONFIRM");
        return 1;
    }
    if (packet->token != 1) return 1;
    if (screen_imu_seen && packet->sequence == screen_imu_sequence) return 1;
    screen_imu_seen = 1;
    screen_imu_sequence = packet->sequence;
    screen_imu_hold = 1;
    car_move(0, 0, 0);
    hmi_set_text("t1", "IMU KEEP STILL 3S");
    Serial_SendString("~D0 IMU KEEP STILL\n");
    delay_ms1(3000);
    if (WitStartAccCali() != WIT_HAL_OK) {
        hmi_set_text("t1", "IMU START ERR");
        Serial_SendString("~D0 IMU START ERR\n");
        return 1;
    }
    hmi_set_text("t1", "IMU CAL 8S");
    delay_ms1(8000);
    if (WitStopAccCali() != WIT_HAL_OK) {
        hmi_set_text("t1", "IMU SAVE ERR");
        Serial_SendString("~D0 IMU SAVE ERR\n");
        return 1;
    }
    delay_ms1(1000);
    hmi_set_text("t1", "IMU SAVED / EXIT");
    Serial_SendString("~D0 IMU SAVED\n");
    return 1;
}

/* SCREEN_IMU_IMPL_END */

uint8_t wait_route_config(RouteConfig *config, uint8_t allow_physical_start)
{
    PrestartState state;
    HMI_RoutePacket packet;
    uint8_t reply;
    uint16_t heartbeat=0;
    CalibrationBridge calibration;
    uint8_t payload[SERIAL_PAYLOAD_SIZE];
    char calibration_command[16];
    uint16_t reboot_sequence=0;
    uint8_t reboot_requested=0;
#if !BASIC_MOTION_ONLY
	uint16_t vision_heartbeat=0;
#endif
    memset(&state,0,sizeof(state));
    memset(&calibration,0,sizeof(calibration));
    state.current.start_zone=1;state.valid=1;
#if !BASIC_MOTION_ONLY
	Serial_ClearRxPacket();
	Serial_SendByte('h');
#endif
    while(!state.started)
    {
        if(Serial_GetRxMessage(SERIAL_MSG_CALIBRATION))
        {
            uint8_t i;
            for(i=0;i<SERIAL_PAYLOAD_SIZE;++i) payload[i]=Serial_RxPacket[i];
            if(cal_receive(&calibration,payload)) hmi_calibration_reply(&calibration);
        }
        if(cal_tick(&calibration)) hmi_calibration_reply(&calibration);
#if !BASIC_MOTION_ONLY
		if (Serial_GetRxMessage(SERIAL_MSG_STATUS))
		{
            if(Serial_RxPacket[0]=='r' && Serial_RxPacket[1]=='e' &&
               Serial_RxPacket[2]=='a' && Serial_RxPacket[3]=='d' && Serial_RxPacket[4]=='y')
            {
                vision_online = 1;
                if(!calibration.active) hmi_set_text("t2", "CAM READY");
                hmi_command("tsw b38,1");
                hmi_command("b38.txt=\"重启\"");
                vision_heartbeat = 0;
            }
		}
		else if ((Serial_RxFlag != 0) && (Serial_RxType == SERIAL_MSG_ERROR))
		{
			Serial_GetRxFlag();
			vision_online = 0;
			hmi_set_text("t2", "CAM ERROR");
		}
#endif
        if(HMI_TakeRoutePacket(&packet))
        {
            /* A fresh request may come from a restarted screen: always acknowledge it. */
            hmi_route_reply_valid=0;
            if (screen_imu_handle(&packet)) continue;

            if(packet.kind==5 && packet.token==1 && !calibration.pending)
            {
                if(!reboot_requested || reboot_sequence!=packet.sequence)
                {
                    reboot_requested=1;reboot_sequence=packet.sequence;
                    memset(&calibration,0,sizeof(calibration));
                    state.confirmed=state.waiting=0;state.low_ticks=state.button_up=0;
                    nav_mission.valid=0;vision_online=0;
                    hmi_command("click b50,1");
                    hmi_set_text("t2", "JETSON REBOOT");
                    hmi_set_text("t3", "RECONFIRM ROUTE");
                    Serial_ClearRxPacket();Serial_SendByte('!');
                }
            }
            else if(packet.kind==4)
            {
                reply=cal_request(&calibration,&packet);
                if(reply==1)
                {
                    state.confirmed=state.waiting=0;state.low_ticks=state.button_up=0;
                    nav_mission.valid=0;
                    snprintf(calibration_command,sizeof(calibration_command),"~%04X%u%u%u\n",
                        (unsigned)packet.sequence,(unsigned)packet.token,
                        (unsigned)packet.start_zone,(unsigned)packet.obstacle_mask);
                    Serial_ClearRxPacket();Serial_SendString(calibration_command);
                }
                else if(reply==2 || reply==3) hmi_calibration_reply(&calibration);
            }
            else if(!calibration.active && !screen_imu_hold)
            {
                calibration.request.kind=0; /* route edit acknowledges leaving calibration */
                if((packet.kind==2 || packet.kind==3) && !BASIC_MOTION_ONLY && !vision_online) {
                    hmi_set_text("t2","CAM WAIT");
                    continue;
                }
                reply=prestart_receive(&state,&packet);
                if(reply!=255) {
                    /* Calculate route first, then settle/zero before publishing READY. */
                    uint8_t imu_failed=0;
                    if(packet.kind==1 && state.confirmed && !start_heading_prepare()) {
                        state.confirmed=state.valid=nav_mission.valid=0;
                        state.reply=2;
                        imu_failed=1;
                    }
                    hmi_prestart_reply(&state);
                    if(imu_failed) hmi_set_text("t1",start_heading_failure);
                }
            }
            heartbeat=0;
        }
        if(state.started) break;
        reply=(calibration.active || screen_imu_hold)?255:prestart_tick(&state,allow_physical_start && (BASIC_MOTION_ONLY || vision_online) && !screen_imu_hold && swith_out()==0);
        if(reply!=255) {hmi_prestart_reply(&state);heartbeat=0;}
        if(++heartbeat>=50)
        {
            if(calibration.request.kind==4 && !calibration.pending) hmi_calibration_reply(&calibration);
            else if(!calibration.active && !screen_imu_hold) hmi_prestart_reply(&state);
            heartbeat=0;
        }
#if !BASIC_MOTION_ONLY
        if (!calibration.active && ++vision_heartbeat >= 250)
		{
			Serial_ClearRxPacket();
			Serial_SendByte('h');
			vision_heartbeat = 0;
		}
#endif
        LED_Toggle2();delay_ms1(20);
    }
    HMI_LockRouteConfig();
    config->start_zone=state.current.start_zone;
    config->obstacle_mask=state.current.obstacle_mask;
    config->locked=1;
    hmi_show_route_config(config);
    hmi_show_stats(&match_stats,"STARTING");
    return 1;
}

#if AUTO_START_ZONE2_WHEN_VISION_READY
uint8_t wait_vision_and_start_zone2(RouteConfig *config)
{
    car_move(0,0,0);
    hmi_show_stats(&match_stats,"WAIT VISION");
    /* Keep the chassis parked until the running vision service answers h.
     * A missing or late Jetson must never turn into an automatic launch. */
    while (1) {
        HMI_RoutePacket packet;
        if (HMI_TakeRoutePacket(&packet)) screen_imu_handle(&packet);
        if (!screen_imu_hold) {
            uint8_t ready = vision_query(3000U);
            /* A screen request may arrive during the vision query. Drain it
             * before deciding to launch, so calibration wins over ready. */
            while (HMI_TakeRoutePacket(&packet)) screen_imu_handle(&packet);
            if (ready && !screen_imu_hold) break;
        }
        delay_ms1(200);
    }
    if (!nav_prepare_mission(2,0,0)) return 0;
    if(!start_heading_prepare()) {
        hmi_show_stats(&match_stats,start_heading_failure);
        return 0;
    }
    config->start_zone=2;
    config->obstacle_mask=0;
    config->locked=1;
    HMI_LockRouteConfig();
    hmi_show_route_config(config);
    hmi_show_stats(&match_stats,"STARTING");
    return 1;
}
#endif


void start_projection_prepare(void)
{
#if START_PROJECTION_ACTIVE
    hmi_show_stats(&match_stats, "START POSE");
    delay_ms1(START_PROJECTION_PUSH_DELAY_MS);
    move_all(START_PROJECTION_PUSH_MM, ARM_PUSH_SPEED_RPM, 200,
             0, ARM_LIFT_SPEED_RPM, 200, START_PROJECTION_YAW_DEG, 13);
    start_projection_pending = 1;
#endif
}

void start_projection_restore(void)
{
    if (!start_projection_pending) return;
    /* Retract at the folded angle before swinging back to the legacy home.
     * Lift stays at zero throughout; do not redefine either axis zero. */
    move_all(0, ARM_PUSH_SPEED_RPM, 200, 0, ARM_LIFT_SPEED_RPM, 200,
             START_PROJECTION_YAW_DEG, 13);
    /* Slide is retracted: restore the tray alongside the arm rotation. */
    set_wukuaipingtai_Angle(TRAY_LEGACY_BOOT_ANGLE_DEG, 300);
    move_all(0, ARM_PUSH_SPEED_RPM, 200, 0, ARM_LIFT_SPEED_RPM, 200,
             ARM_LEGACY_BOOT_YAW_DEG, 13);
    while (!wukuaipingtai_motion_done()) delay_ms1(2);
    start_projection_pending = 0;
}
