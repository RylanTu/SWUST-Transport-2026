#include "usart5.h"
#include "optical_flow.h"
#include "robot_config.h"
#include "imu.h"
#include "PWM.h"
#include "Serial.h"
/* UART5仅接光流；屏幕USART6和视觉USART1保持原连接。 */
#if FLOW_RAW_CAPTURE_MODE
/* Single producer ISR, single consumer foreground. Sequence gaps expose drops. */
typedef struct { uint32_t seq,ms; uint8_t status,byte; } RawByte;
static volatile RawByte raw_ring[1024];
static volatile uint32_t raw_head,raw_tail,raw_seq;
static void raw_capture(uint8_t byte,uint32_t status) {
    uint32_t seq=raw_seq++,head=raw_head;
    if(head-raw_tail>=1024) return;
    raw_ring[head&1023].seq=seq;raw_ring[head&1023].ms=pwm_sample_millis();
    raw_ring[head&1023].status=(uint8_t)status;raw_ring[head&1023].byte=byte;
    __DMB();raw_head=head+1;
}
#endif
void optical_flow_raw_poll(void) {
#if FLOW_RAW_CAPTURE_MODE
    uint8_t packet[13],sum=0;unsigned i;RawByte r;uint32_t tail=raw_tail;
    if(tail==raw_head)return;
    __DMB();r=raw_ring[tail&1023];__DMB();raw_tail=tail+1;
    packet[0]=0xa5;packet[1]=0x5a;
    for(i=0;i<4;i++){packet[2+i]=(uint8_t)(r.seq>>(8*i));packet[6+i]=(uint8_t)(r.ms>>(8*i));}
    packet[10]=r.status;packet[11]=r.byte;
    for(i=0;i<12;i++)sum^=packet[i];packet[12]=sum;
    for(i=0;i<13;i++)Serial_SendByte(packet[i]);
#endif
}
static FlowDecoder flow_decoder;
static volatile FlowSample flow_published;
static const FlowConfig flow_config={FLOW_HEIGHT_MM,FLOW_AXIS_XX,FLOW_AXIS_XY,
    FLOW_AXIS_YX,FLOW_AXIS_YY,FLOW_OFFSET_X_MM,FLOW_OFFSET_Y_MM,
    FLOW_YAW_SIGN,FLOW_MIN_QUALITY};
void uart5_init(u32 bound)
{
#if !NAV_OPTICAL_FLOW_MODE && !FLOW_RAW_CAPTURE_MODE
    /* 暂停光流时关闭外设与中断，不能只停止解析却继续逐字节抢占控制周期。
     * UART5仅接光流，不影响USART6屏幕、USART2陀螺仪或USART1视觉。 */
    (void)bound;
    NVIC_DisableIRQ(UART5_IRQn);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART5,ENABLE);
    RCC_APB1PeriphResetCmd(RCC_APB1Periph_UART5,ENABLE);
    RCC_APB1PeriphResetCmd(RCC_APB1Periph_UART5,DISABLE);
    NVIC_ClearPendingIRQ(UART5_IRQn);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART5,DISABLE);
    memset(&flow_decoder,0,sizeof(flow_decoder));
    memset((void *)&flow_published,0,sizeof(flow_published));
#else
    GPIO_InitTypeDef gpio; USART_InitTypeDef uart; NVIC_InitTypeDef irq;
    memset(&flow_decoder,0,sizeof(flow_decoder));
    memset((void *)&flow_published,0,sizeof(flow_published));
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC|RCC_AHB1Periph_GPIOD,ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART5,ENABLE);
    GPIO_PinAFConfig(GPIOC,GPIO_PinSource12,GPIO_AF_UART5);
    GPIO_PinAFConfig(GPIOD,GPIO_PinSource2,GPIO_AF_UART5);
    GPIO_StructInit(&gpio); gpio.GPIO_Mode=GPIO_Mode_AF;
    gpio.GPIO_Speed=GPIO_Speed_50MHz; gpio.GPIO_PuPd=GPIO_PuPd_UP;
    gpio.GPIO_Pin=GPIO_Pin_12; GPIO_Init(GPIOC,&gpio);
    gpio.GPIO_Pin=GPIO_Pin_2; GPIO_Init(GPIOD,&gpio);
    USART_StructInit(&uart); uart.USART_BaudRate=bound;
    uart.USART_Mode=USART_Mode_Rx|USART_Mode_Tx; USART_Init(UART5,&uart);
    /* 87 us/byte: must preempt TIM4 and remain unmasked by CAN BASEPRI=0x40. */
    irq.NVIC_IRQChannel=UART5_IRQn; irq.NVIC_IRQChannelPreemptionPriority=0;
    irq.NVIC_IRQChannelSubPriority=1; irq.NVIC_IRQChannelCmd=ENABLE;
    NVIC_Init(&irq); USART_ITConfig(UART5,USART_IT_RXNE,ENABLE); USART_Cmd(UART5,ENABLE);
#endif
}
void UART5_IRQHandler(void)
{
#if NAV_OPTICAL_FLOW_MODE || FLOW_RAW_CAPTURE_MODE
    uint32_t status=UART5->SR;
    if(status&(USART_SR_RXNE|USART_SR_ORE|USART_SR_FE|USART_SR_NE)) {
        uint8_t byte=(uint8_t)UART5->DR;
#if FLOW_RAW_CAPTURE_MODE
        raw_capture(byte,status);
#endif
        if(status&(USART_SR_ORE|USART_SR_FE|USART_SR_NE)) {
            if(status&USART_SR_ORE) ++flow_decoder.sample.uart_overruns;
            if(status&(USART_SR_FE|USART_SR_NE)) ++flow_decoder.sample.uart_errors;
            flow_decoder.count=0; flow_decoder.previous_valid=0;
            flow_decoder.sample.valid=0; ++flow_decoder.sample.invalid_packets;
        } else if(NAV_OPTICAL_FLOW_MODE) {
            float yaw; uint32_t seq,stamp,now=pwm_sample_millis();
            imu_yaw_sample(&yaw,&seq,&stamp);
            flow_decode_byte(&flow_decoder,&flow_config,byte,now,yaw,
                             seq && now-stamp<=FLOW_MAX_AGE_MS);
        }
        {
            uint32_t mask=__get_PRIMASK();
            __disable_irq(); flow_published=flow_decoder.sample; __set_PRIMASK(mask);
        }
    }
#endif
}
void optical_flow_snapshot(FlowSample *sample)
{
    uint32_t mask=__get_PRIMASK();
    __disable_irq(); *sample=flow_published; __set_PRIMASK(mask);
}
/* 只在前台输出，接收中断不打印、不控制电机。 */
void optical_flow_diagnostics(void)
{
#if NAV_OPTICAL_FLOW_MODE && FLOW_SERIAL_LOG_ENABLED
    FlowSample s;
    uint32_t snapshot_ms;
    char text[128];
    optical_flow_snapshot(&s);
    snapshot_ms=pwm_sample_millis();
    snprintf(text,sizeof(text),"~FLOW n=%lu ok=%u status=%02X dt=%u raw=%d,%d\n",
        (unsigned long)s.sequence,s.valid,s.status,s.dt_us,s.raw_x,s.raw_y);
    Serial_SendString(text);
    snprintf(text,sizeof(text),"~FLOW xy=%.2f,%.2f v=%.1f,%.1f crc=%lu bad=%lu\n",
        (double)s.world_x_mm,(double)s.world_y_mm,(double)s.vx_mm_s,(double)s.vy_mm_s,
        (unsigned long)s.crc_errors,(unsigned long)s.invalid_packets);
    Serial_SendString(text);
    /* Same snapshot as xy above; separate rejection causes before tuning axes. */
    snprintf(text,sizeof(text),"~FLOWLINK ORE=%lu UART=%lu QUALITY=%lu DT=%lu YAW=%lu\n",
        (unsigned long)s.uart_overruns,(unsigned long)s.uart_errors,
        (unsigned long)s.quality_rejects,(unsigned long)s.timing_rejects,
        (unsigned long)s.yaw_rejects);
    Serial_SendString(text);
    snprintf(text,sizeof(text),"~FLOWAXIS yaw=%.2f rawsum=%ld,%ld us=%lu packets=%lu age=%lu\n",
        (double)s.yaw_deg,(long)s.integrated_raw_x,(long)s.integrated_raw_y,
        (unsigned long)s.integrated_us,(unsigned long)s.packets,
        (unsigned long)(snapshot_ms-s.stamp_ms));
    Serial_SendString(text);
    /* Cumulative bins: subtract consecutive snapshots for each route interval. */
    snprintf(text,sizeof(text),"~FLOWQ bins=%lu,%lu,%lu,%lu,%lu lost_us=%lu seed=%lu min=%u h=%u\n",
        (unsigned long)s.quality_bins[0],(unsigned long)s.quality_bins[1],
        (unsigned long)s.quality_bins[2],(unsigned long)s.quality_bins[3],
        (unsigned long)s.quality_bins[4],(unsigned long)s.quality_rejected_us,
        (unsigned long)s.reseed_packets,(unsigned)FLOW_MIN_QUALITY,(unsigned)FLOW_HEIGHT_MM);
    Serial_SendString(text);
    snprintf(text,sizeof(text),"~FLOWCFG slow=%u route=%d center=%d curve=%d\n",
        (unsigned)FLOW_SPEED_COMPARE_MODE,NAV_ROUTE_SPEED,NAV_CENTER_CROSS_SPEED,NAV_CURVE_SPEED);
    Serial_SendString(text);
#endif
}
void UART5_SendArray(uint8_t *data,uint16_t length)
{
    unsigned i;
    for(i=0;i<length;i++) {
        while(USART_GetFlagStatus(UART5,USART_FLAG_TXE)==RESET) {}
        USART_SendData(UART5,data[i]);
    }
}
void UART5_SendString(char *text)
{ UART5_SendArray((uint8_t *)text,(uint16_t)strlen(text)); }
