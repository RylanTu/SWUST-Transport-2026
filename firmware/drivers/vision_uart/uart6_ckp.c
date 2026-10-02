#include "stm32f4xx.h"                  // Device header
#include "usart.h"
#include "uart6_ckp.h"
#include "delay.h"

#define HMI_CONFIG_HEAD 0xA7
#define HMI_CONFIG_VERSION 4U
#define HMI_CONFIG_TAIL 0x7A
static volatile uint8_t hmi_config_ready = 0;
static volatile uint8_t hmi_config_locked = 0;
static volatile HMI_RoutePacket hmi_packet;
static uint8_t hmi_rx_window[14];
static uint8_t hmi_rx_count = 0;

/**************************************************************************
Function: Serial port 6 initialization
Input   : none
Output  : none
函数功能：串口6初始化
入口参数：无
返回  值：无
**************************************************************************/
void uart6_init(uint32_t bound)
{  	 
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	// 使能GPIOC时钟和USART6时钟
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);	  // 使能GPIO时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART6, ENABLE); // 使能USART6时钟
	
	// 配置GPIO复用功能
	GPIO_PinAFConfig(GPIOC, GPIO_PinSource6, GPIO_AF_USART6);  // PC6 -> USART6_TX
	GPIO_PinAFConfig(GPIOC, GPIO_PinSource7, GPIO_AF_USART6);  // PC7 -> USART6_RX
	
	// GPIO初始化
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;              // 复用模式
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;            // 推挽输出
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;         // 高速50MHz
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;              // 上拉
	GPIO_Init(GPIOC, &GPIO_InitStructure);  		          // 初始化
	
	// 配置USART6中断优先级
	NVIC_InitStructure.NVIC_IRQChannel = USART6_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1; // 抢占优先级
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;        // 子优先级
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;           // IRQ通道使能
	NVIC_Init(&NVIC_InitStructure);	
	
	// 初始化USART6
	USART_InitStructure.USART_BaudRate = bound;               // 串口波特率
	USART_InitStructure.USART_WordLength = USART_WordLength_8b; // 字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1;    // 一个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;       // 无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; // 无硬件流控
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx; // 收发模式
	USART_Init(USART6, &USART_InitStructure);                 // 初始化USART6
	
	// 使能USART6接收中断
	USART_ITConfig(USART6, USART_IT_RXNE, ENABLE);            // 开启接收中断
	USART_Cmd(USART6, ENABLE);                                // 使能USART6
}

//字符串发送函数
void HMISends(char *buf1)		  
{
	u8 i=0;
	while(1)
	{
		if(buf1[i] != 0)
	 	{
			USART_SendData(USART6,buf1[i]);  //发送一个字节
			while(USART_GetFlagStatus(USART6,USART_FLAG_TXE)==RESET){};//等待发送结束
		 	i++;
		}
		else
		{
			return ;
		}
	}
}

//字节发送函数
void HMISendb(uint8_t k)		         
{		 
	 uint8_t i;
	 for(i=0; i<3; i++)
	 {
			if(k != 0)
			{
				USART_SendData(USART6,k);  //发送一个字节
				while(USART_GetFlagStatus(USART6,USART_FLAG_TXE)==RESET){};//等待发送结束
			}
			else
			{
				return ;
			}
	 } 
} 

uint8_t HMI_TakeRoutePacket(HMI_RoutePacket *packet)
{
    uint32_t saved_irq;
    uint8_t ready;
    if (packet == 0) return 0;
    saved_irq = __get_PRIMASK(); __disable_irq();
    ready = hmi_config_ready;
    if (ready) { *packet = hmi_packet; hmi_config_ready = 0; }
    __set_PRIMASK(saved_irq);
    return ready;
}

void HMI_LockRouteConfig(void)
{
    uint32_t saved_irq = __get_PRIMASK();
    __disable_irq();
    hmi_config_locked = 1;
    hmi_config_ready = 0;
    hmi_rx_count = 0;
    __set_PRIMASK(saved_irq);
}

void HMI_UnlockRouteConfig(void)
{
    uint32_t saved_irq = __get_PRIMASK();
    __disable_irq();
    hmi_config_locked = 0;
    hmi_config_ready = 0;
    hmi_rx_count = 0;
    __set_PRIMASK(saved_irq);
}

uint8_t HMI_IsRouteConfigLocked(void)
{
    return hmi_config_locked;
}

/* ROUTE_RX_TEST_BEGIN
 * A7 04 kind sequenceLE16 tokenLE16 zone maskLE32 xor(first12) 7A.
 * Old V1/V2/V3 packets are rejected because obstacle semantics have changed.
 */
void HMI_ProcessRxByte(uint8_t data)
{
    uint8_t i, check = 0;
    if (hmi_config_locked) { hmi_rx_count = 0; return; }
    if (hmi_rx_count == 14)
    {
        for (i=0; i<13; ++i) hmi_rx_window[i]=hmi_rx_window[i+1];
        hmi_rx_count=13;
    }
    hmi_rx_window[hmi_rx_count++]=data;
    if (hmi_rx_count != 14) return;
    for (i=0; i<12; ++i) check ^= hmi_rx_window[i];
    if (hmi_rx_window[0] == HMI_CONFIG_HEAD && hmi_rx_window[1] == HMI_CONFIG_VERSION &&
        (hmi_rx_window[7] == 1 || hmi_rx_window[7] == 2) &&
        ((hmi_rx_window[2] <= 3 && hmi_rx_window[10] <= 31 && hmi_rx_window[11] == 0) ||
         (hmi_rx_window[2] == 5 && hmi_rx_window[5] == 1 && hmi_rx_window[6] == 0 &&
          hmi_rx_window[8] == 0 && hmi_rx_window[9] == 0 &&
          hmi_rx_window[10] == 0 && hmi_rx_window[11] == 0) ||
         (hmi_rx_window[2] == 6 && hmi_rx_window[5] >= 1 && hmi_rx_window[5] <= 3 &&
          hmi_rx_window[6] == 0 && hmi_rx_window[8] == 0 && hmi_rx_window[9] == 0 &&
          hmi_rx_window[10] == 0 && hmi_rx_window[11] == 0) ||
         (hmi_rx_window[2] == 4 && hmi_rx_window[5] >= 1 && hmi_rx_window[5] <= 9 &&
          hmi_rx_window[6] == 0 && hmi_rx_window[8] <= 6 && hmi_rx_window[9] == 0 &&
          hmi_rx_window[10] == 0 && hmi_rx_window[11] == 0)) &&
        hmi_rx_window[12] == check && hmi_rx_window[13] == HMI_CONFIG_TAIL)
    {
        hmi_packet.kind=hmi_rx_window[2];
        hmi_packet.sequence=(uint16_t)hmi_rx_window[3] | ((uint16_t)hmi_rx_window[4]<<8);
        hmi_packet.token=(uint16_t)hmi_rx_window[5] | ((uint16_t)hmi_rx_window[6]<<8);
        hmi_packet.start_zone=hmi_rx_window[7];
        hmi_packet.obstacle_mask=(uint32_t)hmi_rx_window[8] | ((uint32_t)hmi_rx_window[9]<<8) |
            ((uint32_t)hmi_rx_window[10]<<16) | ((uint32_t)hmi_rx_window[11]<<24);
        hmi_config_ready=1; hmi_rx_count=0;
    }
}
/* ROUTE_RX_TEST_END */

void USART6_IRQHandler(void)
{
    if (USART_GetITStatus(USART6, USART_IT_RXNE) != RESET)
    {
        uint8_t data = (uint8_t)USART_ReceiveData(USART6);
        USART_ClearITPendingBit(USART6, USART_IT_RXNE);
        HMI_ProcessRxByte(data);
    }
}
