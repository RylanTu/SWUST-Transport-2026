#ifndef RAW_DEBUG_ALIGNMENT_H
#define RAW_DEBUG_ALIGNMENT_H
#include <float.h>
static const char *raw_debug_alignment_error="ALIGN OK";

static float raw_align_abs(float value) { return value<0?-value:value; }

static uint8_t raw_debug_read_circle(float *u, float *v)
{
    uint32_t waited=0;
    uint8_t i;
    Serial_ClearRxPacket();
    Serial_SendByte('2');
    while (waited<RAW_ALIGN_VISION_TIMEOUT_MS)
    {
        if (Serial_GetRxMessage(SERIAL_MSG_POSITION))
        {
            if (raw_position_failed()) return 0;
            for (i=0;i<8;i++)
                if (Serial_RxPacket[i]<'0'||Serial_RxPacket[i]>'9') return 0;
            if (Serial_RxPacket[8]<'1'||Serial_RxPacket[8]>'6') return 0;
            *u=(float)((Serial_RxPacket[0]-'0')*1000+(Serial_RxPacket[1]-'0')*100+
                       (Serial_RxPacket[2]-'0')*10+Serial_RxPacket[3]-'0');
            *v=(float)((Serial_RxPacket[4]-'0')*1000+(Serial_RxPacket[5]-'0')*100+
                       (Serial_RxPacket[6]-'0')*10+Serial_RxPacket[7]-'0');
            return *u<640 && *v<480;
        }
        if (Serial_GetRxMessage(SERIAL_MSG_ERROR)) return 0;
        delay_ms1(10); waited+=10;
    }
    return 0;
}

static uint8_t raw_debug_pause_vision(void)
{
    uint32_t waited=0;
    uint8_t i;
    const char paused[]="RAW PAUSED";
    Serial_ClearRxPacket();
    Serial_SendByte('g');
    while (waited<RAW_ALIGN_PAUSE_TIMEOUT_MS)
    {
        if (Serial_GetRxMessage(SERIAL_MSG_STATUS))
        {
            for (i=0;i<15;i++)
                if (Serial_RxPacket[i]!=(uint8_t)(i<10?paused[i]:0)) return 0;
            return 1;
        }
        if (Serial_GetRxMessage(SERIAL_MSG_ERROR)) return 0;
        delay_ms1(10); waited+=10;
    }
    return 0;
}

static uint8_t raw_debug_align_and_pause(void)
{
    int round, confirmed=0;
    float u,v,du,dv,x,y,total=0;
    raw_debug_alignment_error="ALIGN OK";
    hmi_show_vision_state("RAW AUTO ALIGN");
    for (round=0;round<RAW_ALIGN_MAX_ROUNDS;round++)
    {
        if (!raw_debug_read_circle(&u,&v))
        { raw_debug_alignment_error="ALIGN VIS"; car_move(0,0,0); hmi_show_vision_state("RAW ALIGN VIS"); return 0; }
        du=u-RAW_IMAGE_CENTER_U; dv=v-RAW_IMAGE_CENTER_V;
        if (raw_align_abs(du)<=RAW_ALIGN_TOLERANCE_PX &&
            raw_align_abs(dv)<=RAW_ALIGN_TOLERANCE_PX)
        {
            if (++confirmed>=RAW_ALIGN_CONFIRMATIONS)
            {
                car_move(0,0,0);
                if (!raw_debug_pause_vision())
                { raw_debug_alignment_error="PAUSE ERROR"; hmi_show_vision_state("RAW PAUSE ERR"); return 0; }
                return 1;
            }
        }
        else
        {
            confirmed=0;
            x=RAW_ALIGN_XX_MM_PER_PX*du+RAW_ALIGN_XY_MM_PER_PX*dv;
            y=RAW_ALIGN_YX_MM_PER_PX*du+RAW_ALIGN_YY_MM_PER_PX*dv;
            if (x!=x || y!=y || x>FLT_MAX || x<-FLT_MAX || y>FLT_MAX || y<-FLT_MAX)
            { raw_debug_alignment_error="ALIGN PARAM"; car_move(0,0,0); hmi_show_vision_state("RAW ALIGN PARAM"); return 0; }
            if (RAW_ALIGN_MAX_STEP_MM>0)
            {
                if (x>RAW_ALIGN_MAX_STEP_MM) x=RAW_ALIGN_MAX_STEP_MM;
                if (x<-RAW_ALIGN_MAX_STEP_MM) x=-RAW_ALIGN_MAX_STEP_MM;
                if (y>RAW_ALIGN_MAX_STEP_MM) y=RAW_ALIGN_MAX_STEP_MM;
                if (y<-RAW_ALIGN_MAX_STEP_MM) y=-RAW_ALIGN_MAX_STEP_MM;
            }
            if (RAW_ALIGN_MAX_TOTAL_MM>0 &&
                total+raw_align_abs(x)+raw_align_abs(y)>RAW_ALIGN_MAX_TOTAL_MM)
            { raw_debug_alignment_error="ALIGN RANGE"; car_move(0,0,0); hmi_show_vision_state("RAW ALIGN RANGE"); return 0; }
            nav_camera_adjust(x,y,RAW_ALIGN_SPEED);
            car_move(0,0,0);
            total+=raw_align_abs(x)+raw_align_abs(y);
        }
        delay_ms1(RAW_ALIGN_SETTLE_MS);
    }
    raw_debug_alignment_error="ALIGN LIMIT";
    car_move(0,0,0); hmi_show_vision_state("RAW ALIGN LIMIT"); return 0;
}

#endif
