#include "motion_raw_log.h"
#if MOTION_RAW_LOG_ACTIVE
#include "stm32f4xx.h"
#include "Serial.h"
#include <string.h>

extern uint32_t pwm_sample_millis(void);
#if MOTOR_READONLY_DIAGNOSTICS
extern void can_driver_readonly_poll(void);
#endif
#define RAW_CAPACITY 128U
#define RAW_PAYLOAD_MAX 48U
typedef struct {
    uint32_t sequence,ms,dropped;
    uint8_t kind,length,payload[RAW_PAYLOAD_MAX];
} RawRecord;
static RawRecord records[RAW_CAPACITY];
static unsigned head,tail,count;
static uint32_t next_sequence,dropped;
static uint8_t enabled,poll_busy;
static uint8_t imu_bytes[11];
static unsigned imu_count;
static uint32_t imu_first_ms,imu_last_ms;

static void put32(uint8_t *p,uint32_t n)
{ p[0]=(uint8_t)n;p[1]=(uint8_t)(n>>8);p[2]=(uint8_t)(n>>16);p[3]=(uint8_t)(n>>24); }
static uint16_t crc16(const uint8_t *p,unsigned n)
{
    uint16_t crc=0xffff;unsigned bit;
    while(n--) {
        crc^=(uint16_t)*p++<<8;
        for(bit=0;bit<8;bit++) crc=(uint16_t)((crc&0x8000)?(crc<<1)^0x1021:crc<<1);
    }
    return crc;
}
/* 调用方持有PRIMASK锁。只复制最多48字节；没有格式化、串口或等待。
 * 序号包含被丢弃的记录，下一条有效记录同时带累计丢弃数。 */
static void push_locked(uint8_t kind,const void *payload,unsigned length,uint32_t ms)
{
    RawRecord *r;
    if(!enabled) return;
    ++next_sequence;
    if(length>RAW_PAYLOAD_MAX || count==RAW_CAPACITY) {++dropped;return;}
    r=&records[tail];r->sequence=next_sequence;r->ms=ms;r->dropped=dropped;
    r->kind=kind;r->length=(uint8_t)length;
    if(length) memcpy(r->payload,payload,length);
    tail=(tail+1U)%RAW_CAPACITY;++count;
}
void motion_raw_push(uint8_t kind,const void *payload,unsigned length)
{
    uint32_t saved=__get_PRIMASK();__disable_irq();
    push_locked(kind,payload,length,pwm_sample_millis());
    __set_PRIMASK(saved);
}
void motion_raw_init(void)
{
    uint8_t config[12];uint32_t saved=__get_PRIMASK();__disable_irq();
    head=tail=count=0;next_sequence=dropped=0;imu_count=0;poll_busy=0;enabled=1;
    __set_PRIMASK(saved);
    put32(config,MOTION_RAW_LOG_BAUD);put32(config+4,NAV_HEADING_CONTROL_PERIOD_MS);
    put32(config+8,RAW_CAPACITY);motion_raw_push(8,config,sizeof(config));
}
static void flush_imu_locked(void)
{
    uint8_t data[19];
    if(!imu_count) return;
    put32(data,imu_first_ms);put32(data+4,imu_last_ms);
    memcpy(data+8,imu_bytes,imu_count);
    push_locked(4,data,8+imu_count,imu_last_ms);imu_count=0;
}
/* 按到达顺序分块，保留坏校验、非0x55字节；块不是设备协议帧。
 * 只标记首尾字节的MCU接收时间，不能冒充传感器采样时间。 */
void motion_raw_imu_byte(uint8_t byte)
{
    uint32_t saved=__get_PRIMASK();__disable_irq();
    if(enabled) {
        imu_last_ms=pwm_sample_millis();
        if(!imu_count) imu_first_ms=imu_last_ms;
        imu_bytes[imu_count++]=byte;
        if(imu_count==sizeof(imu_bytes)) flush_imu_locked();
    }
    __set_PRIMASK(saved);
}
void motion_raw_can(uint8_t kind,uint32_t id,uint8_t ide,uint8_t rtr,
                    uint8_t dlc,uint8_t detail,const volatile uint8_t *data,
                    uint32_t ticket,uint32_t batch)
{
    uint8_t p[24]={0};unsigned i;
    put32(p,id);p[4]=ide;p[5]=rtr;p[6]=dlc;p[7]=detail;
    for(i=0;i<dlc && i<8;i++) p[8+i]=data[i];
    put32(p+16,ticket);put32(p+20,batch);
    motion_raw_push(kind,p,kind==1?16:24);
}
void motion_raw_tx_result(uint8_t mailbox,uint8_t status,uint8_t reason,uint32_t ticket,uint32_t batch)
{
    uint8_t p[12]={0};p[0]=mailbox;p[1]=status;p[2]=reason;
    put32(p+4,ticket);put32(p+8,batch);motion_raw_push(3,p,sizeof(p));
}
void motion_raw_control(float target,float yaw,float output,uint32_t elapsed,
                         uint32_t duration,unsigned phase,unsigned error,unsigned active)
{
    uint8_t p[32];
    memcpy(p,&target,4);memcpy(p+4,&yaw,4);memcpy(p+8,&output,4);
    put32(p+12,elapsed);put32(p+16,duration);put32(p+20,phase);
    put32(p+24,error);put32(p+28,active);motion_raw_push(5,p,sizeof(p));
}
/* 每次最多一帧，1M波特率下最长70字节约0.7ms；发送时中断保持开启。
 * 不在段尾清空整个队列，不在控制/CAN/IMU中断发送，避免改变段间停顿。
 * 队列不足只记丢失，不反向阻塞运动。文本日志仅在完整二进制帧之间出现。 */
void motion_raw_poll(void)
{
    RawRecord r;uint8_t frame[70];unsigned n;uint16_t crc;uint32_t saved;
    if(!enabled || poll_busy || __get_IPSR()!=0 || __get_PRIMASK()!=0) return;
    poll_busy=1;
#if MOTOR_READONLY_DIAGNOSTICS
    can_driver_readonly_poll();
#endif
    saved=__get_PRIMASK();__disable_irq();
    if(imu_count && (uint32_t)(pwm_sample_millis()-imu_last_ms)>=2U) flush_imu_locked();
    if(!count) {__set_PRIMASK(saved);poll_busy=0;return;}
    r=records[head];head=(head+1U)%RAW_CAPACITY;--count;__set_PRIMASK(saved);
    memcpy(frame,"MR01",4);frame[4]=r.kind;frame[5]=r.length;frame[6]=frame[7]=0;
    put32(frame+8,r.sequence);put32(frame+12,r.ms);put32(frame+16,r.dropped);
    memcpy(frame+20,r.payload,r.length);n=20+r.length;crc=crc16(frame,n);
    frame[n++]=(uint8_t)crc;frame[n++]=(uint8_t)(crc>>8);
    Serial_SendArray(frame,(uint16_t)n);poll_busy=0;
}
#endif
