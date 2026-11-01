#ifndef OPTICAL_FLOW_H
#define OPTICAL_FLOW_H
#include <stdint.h>
#include <string.h>
#include <math.h>

/* 纯算法部分可在电脑测试；UART5仅在完整校验后发布新样本。 */
typedef struct {
    float height_mm, xx, xy, yx, yy, offset_x_mm, offset_y_mm, yaw_sign;
    uint8_t min_quality;
} FlowConfig;
typedef struct {
    uint32_t sequence, stamp_ms, valid_stamp_ms, packets, crc_errors, invalid_packets;
    uint32_t uart_overruns, uart_errors, quality_rejects, timing_rejects, yaw_rejects;
    /* Quality histogram includes every CRC-valid packet, before filtering. */
    uint32_t quality_bins[5]; /* 0, 1..39, 40..79, 80..159, 160..255 */
    uint32_t quality_rejected_us, reseed_packets;
    uint32_t integrated_us;
    int32_t integrated_raw_x, integrated_raw_y;
    uint16_t dt_us, reserved;
    int16_t raw_x, raw_y;
    uint8_t status, version, valid;
    float world_x_mm, world_y_mm, vx_mm_s, vy_mm_s, yaw_deg;
} FlowSample;
typedef struct {
    uint8_t window[14], count, previous_valid;
    float previous_yaw;
    FlowSample sample;
} FlowDecoder;

static float flow_wrap(float value)
{
    while(value>180) value-=360;
    while(value< -180) value+=360;
    return value;
}

/* yaw为同期航向；镜头光流的正负方向由安装矩阵决定，不能靠协议名称猜。 */
static int flow_decode_byte(FlowDecoder *d,const FlowConfig *c,uint8_t byte,
                            uint32_t now,float yaw,uint8_t yaw_valid)
{
    unsigned i; uint8_t checksum=0; uint16_t ux,uy,dt;
    float dx,dy,bx,by,theta,delta=0,co,si,vx,vy,alpha;
    if(d->count<14) d->window[d->count++]=byte;
    else { memmove(d->window,d->window+1,13); d->window[13]=byte; }
    if(d->count!=14 || d->window[0]!=0xfe || d->window[1]!=0x0a) return 0;
    if(d->window[13]!=0x55) return 0;
    for(i=2;i<12;i++) checksum^=d->window[i];
    if(checksum!=d->window[12]) { ++d->sample.crc_errors; return 0; }
    d->count=0; ++d->sample.packets;
    ux=(uint16_t)d->window[2]|((uint16_t)d->window[3]<<8);
    uy=(uint16_t)d->window[4]|((uint16_t)d->window[5]<<8);
    dt=(uint16_t)d->window[6]|((uint16_t)d->window[7]<<8);
    d->sample.raw_x=(int16_t)ux; d->sample.raw_y=(int16_t)uy;
    d->sample.dt_us=dt; d->sample.status=d->window[10]; d->sample.version=d->window[11];
    d->sample.reserved=(uint16_t)d->window[8]|((uint16_t)d->window[9]<<8);
    d->sample.valid=0;
    ++d->sample.quality_bins[d->sample.status==0 ? 0 :
        d->sample.status<40 ? 1 : d->sample.status<80 ? 2 :
        d->sample.status<160 ? 3 : 4];
    if(d->sample.status==0 || d->sample.status<c->min_quality) {
        ++d->sample.quality_rejects;
        if(dt>=100 && dt<=60000) d->sample.quality_rejected_us+=dt;
        ++d->sample.invalid_packets; d->previous_valid=0; return 0;
    }
    if(dt<100 || dt>60000) {
        ++d->sample.timing_rejects;
        ++d->sample.invalid_packets; d->previous_valid=0; return 0;
    }
    if(!yaw_valid || !isfinite(yaw) || !(c->height_mm>0) || !isfinite(c->height_mm)) {
        ++d->sample.yaw_rejects;
        ++d->sample.invalid_packets; d->previous_valid=0; return 0;
    }
    yaw=flow_wrap(yaw*c->yaw_sign);
    if(d->previous_valid && now-d->sample.stamp_ms<100)
        delta=flow_wrap(yaw-d->previous_yaw)*0.01745329252f;
    else {
        /* 无同期前一姿态时不积分这一帧，避免漏掉未知的旋转位移。 */
        ++d->sample.reseed_packets;
        d->previous_valid=1; d->previous_yaw=yaw; d->sample.stamp_ms=now;
        d->sample.yaw_deg=yaw; return 0;
    }
    d->sample.integrated_us+=dt;
    d->sample.integrated_raw_x+=d->sample.raw_x;
    d->sample.integrated_raw_y+=d->sample.raw_y;
    dx=d->sample.raw_x*c->height_mm/10000.0f;
    dy=d->sample.raw_y*c->height_mm/10000.0f;
    bx=c->xx*dx+c->xy*dy+delta*c->offset_y_mm;
    by=c->yx*dx+c->yy*dy-delta*c->offset_x_mm;
    theta=(yaw-delta*28.64788976f)*0.01745329252f;
    co=cosf(theta); si=sinf(theta);
    dx=bx*co-by*si; dy=bx*si+by*co;
    d->sample.world_x_mm+=dx; d->sample.world_y_mm+=dy;
    vx=dx*1000000.0f/dt; vy=dy*1000000.0f/dt;
    alpha=1-expf(-dt*.000001f*20.0f);
    d->sample.vx_mm_s+=alpha*(vx-d->sample.vx_mm_s);
    d->sample.vy_mm_s+=alpha*(vy-d->sample.vy_mm_s);
    d->sample.stamp_ms=now; d->sample.valid_stamp_ms=now;
    d->sample.yaw_deg=yaw; d->sample.valid=1;
    d->previous_yaw=yaw; ++d->sample.sequence;
    return 1;
}

static int flow_sample_fresh(const FlowSample *s,uint32_t now,uint32_t age)
{ return s->sequence && now-s->valid_stamp_ms<=age; }
/* -1 sustained loss, 0 hold correction, 1 new valid integrated feedback. */
static int flow_feedback_state(const FlowSample *s,uint32_t now,uint32_t age,uint32_t used)
{
    if(!flow_sample_fresh(s,now,age)) return -1;
    return s->valid && s->sequence!=used ? 1:0;
}

/* 位置外环产生有加速度限制的修正速度，再积分为轮位置目标修正。 */
typedef struct { float vx,vy; } FlowCorrection;
static void flow_correction_step(FlowCorrection *state,float ex,float ey,float dt,
                                 float kp,float speed_limit,float accel_limit,float deadband,
                                 float *dx,float *dy)
{
    float x,y,length,change=accel_limit*dt;
    x=fabsf(ex)<=deadband?0:kp*ex; y=fabsf(ey)<=deadband?0:kp*ey;
    length=sqrtf(x*x+y*y);
    if(length>speed_limit && length>0) { x*=speed_limit/length; y*=speed_limit/length; }
    x-=state->vx; y-=state->vy; length=sqrtf(x*x+y*y);
    if(length>change && length>0) { x*=change/length; y*=change/length; }
    state->vx+=x; state->vy+=y; *dx=state->vx*dt; *dy=state->vy*dt;
}

/* 快照只短暂屏蔽中断，不在接收中断里打印或控制电机。 */
void optical_flow_snapshot(FlowSample *sample);
void optical_flow_diagnostics(void);
void optical_flow_raw_poll(void);
#endif
