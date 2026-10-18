#include "usart5.h"
#include "optical_flow.h"
#include "robot_config.h"
#include "imu.h"
#include "PWM.h"
#include "Serial.h"
/* UART5仅接光流；屏幕USART6和视觉USART1保持原连接。 */
static FlowDecoder flow_decoder;
static volatile FlowSample flow_published;
static const FlowConfig flow_config={FLOW_HEIGHT_MM,FLOW_AXIS_XX,FLOW_AXIS_XY,
    FLOW_AXIS_YX,FLOW_AXIS_YY,FLOW_OFFSET_X_MM,FLOW_OFFSET_Y_MM,
    FLOW_YAW_SIGN,FLOW_MIN_QUALITY};
void uart5_init(u32 bound)
{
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
    irq.NVIC_IRQChannel=UART5_IRQn; irq.NVIC_IRQChannelPreemptionPriority=3;
    irq.NVIC_IRQChannelSubPriority=0; irq.NVIC_IRQChannelCmd=ENABLE;
    NVIC_Init(&irq); USART_ITConfig(UART5,USART_IT_RXNE,ENABLE); USART_Cmd(UART5,ENABLE);
}
void UART5_IRQHandler(void)
{
    uint32_t status=UART5->SR;
    if(status&(USART_SR_RXNE|USART_SR_ORE|USART_SR_FE|USART_SR_NE)) {
        uint8_t byte=(uint8_t)UART5->DR;
        if(status&(USART_SR_ORE|USART_SR_FE|USART_SR_NE)) {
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
    char text[128];
    optical_flow_snapshot(&s);
    snprintf(text,sizeof(text),"~FLOW n=%lu ok=%u status=%02X dt=%u raw=%d,%d\n",
        (unsigned long)s.sequence,s.valid,s.status,s.dt_us,s.raw_x,s.raw_y);
    Serial_SendString(text);
    snprintf(text,sizeof(text),"~FLOW xy=%.2f,%.2f v=%.1f,%.1f crc=%lu bad=%lu\n",
        (double)s.world_x_mm,(double)s.world_y_mm,(double)s.vx_mm_s,(double)s.vy_mm_s,
        (unsigned long)s.crc_errors,(unsigned long)s.invalid_packets);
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
