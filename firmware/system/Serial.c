#include "robot_config.h"
#include "stm32f4xx.h"                  // Device header
#include "Serial.h"
#include "motion_raw_log.h"
#include <stdio.h>
#include <stdarg.h>


uint8_t Serial_TxPacket[SERIAL_PAYLOAD_SIZE];
uint8_t Serial_TxType = SERIAL_MSG_STATUS;
volatile uint8_t Serial_RxPacket[SERIAL_PAYLOAD_SIZE];
volatile uint8_t Serial_RxType = 0;
volatile uint8_t Serial_RxFlag = 0;
int code1[3] = {0,0,0};
int code2[3] = {0,0,0};
/* 中断只写待取邮箱；Serial_RxPacket 是前台快照，解析期间不会被新帧改写。 */
static uint8_t ordinary_payload[SERIAL_PAYLOAD_SIZE];
static volatile uint8_t ordinary_type;
static volatile uint8_t dynamic_pending;
static uint8_t dynamic_payload[SERIAL_PAYLOAD_SIZE];

uint8_t Serial_TakeDynamic(uint8_t payload[SERIAL_PAYLOAD_SIZE])
{
    uint32_t saved=__get_PRIMASK();
    uint8_t ready,i;
    __disable_irq();
    ready=dynamic_pending;
    if(ready) for(i=0;i<SERIAL_PAYLOAD_SIZE;i++) payload[i]=dynamic_payload[i];
    dynamic_pending=0;
    __set_PRIMASK(saved);
    return ready;
}

/**
  * 函    数：串口初始化
  * 参    数：无
  * 返 回 值：无
  */
void Serial_Init(void)
{
	/*开启时钟*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);	//开启USART1的时钟
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);	//开启GPIOA的时钟（对于F407，GPIO使用AHB1时钟）

	/*GPIO初始化*/
	GPIO_InitTypeDef GPIO_InitStructure;

	/* 配置PA9为USART1的TX (复用推挽输出) */
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);  // 将PA9配置为USART1的复用功能
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;                 // 选择PA9引脚
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;              // 设置为复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;         // 速度选择50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;            // 推挽输出
	GPIO_Init(GPIOA, &GPIO_InitStructure);                    // 初始化PA9

	/* 配置PA10为USART1的RX (上拉输入) */
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);  // 将PA10配置为USART1的复用功能
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;                // 选择PA10引脚
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;              // 设置为复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;         // 速度选择50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;            // 推挽输出（对于输入引脚，此设置不会生效，但可以保持一致）
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;              // 上拉输入
	GPIO_Init(GPIOA, &GPIO_InitStructure);                    // 初始化PA10
	
	/*USART初始化*/
	USART_InitTypeDef USART_InitStructure;					//定义结构体变量
	USART_InitStructure.USART_BaudRate = MOTION_RAW_LOG_ACTIVE ? MOTION_RAW_LOG_BAUD : (FLOW_RAW_CAPTURE_MODE ? FLOW_RAW_OUTPUT_BAUD : ((DYNAMIC_GRASP_ENABLED || DUAL_CAMERA_CALIBRATION_MODE || NAV_DYNAMIC_QR_TEST || NAV_MOTION_STATION_VISION || NAV_MOTION_QR_ENABLED) ? DYNAMIC_GRASP_BAUD : 9600));
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;	//硬件流控制，不需要
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;	//模式，发送模式和接收模式均选择
	USART_InitStructure.USART_Parity = USART_Parity_No;		//奇偶校验，不需要
	USART_InitStructure.USART_StopBits = USART_StopBits_1;	//停止位，选择1位
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;		//字长，选择8位
	USART_Init(USART1, &USART_InitStructure);				//将结构体变量交给USART_Init，配置USART1
	
	/*中断输出配置*/
	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);			//开启串口接收数据的中断
	
	/*NVIC中断分组*/
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);			//配置NVIC为分组2
	
	/*NVIC配置*/
	NVIC_InitTypeDef NVIC_InitStructure;					//定义结构体变量
	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;		//选择配置NVIC的USART1线
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			//指定NVIC线路使能
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;		//指定NVIC线路的抢占优先级为0
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;		//指定NVIC线路的响应优先级为0
	NVIC_Init(&NVIC_InitStructure);							//将结构体变量交给NVIC_Init，配置NVIC外设
	
	/*USART使能*/
	USART_Cmd(USART1, ENABLE);								//使能USART1，串口开始运行
    motion_raw_init();
}


/**
  * 函    数：串口发送一个字节
  * 参    数：Byte 要发送的一个字节
  * 返 回 值：无
  */
void Serial_SendByte(uint8_t Byte)
{
	USART_SendData(USART1, Byte);		//将字节数据写入数据寄存器，写入后USART自动生成时序波形
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);	//等待发送完成
	/*下次写入数据寄存器会自动清除发送完成标志位，故此循环后，无需清除标志位*/
}


/**
  * 函    数：串口发送一个数组
  * 参    数：Array 要发送数组的首地址
  * 参    数：Length 要发送数组的长度
  * 返 回 值：无
  */
void Serial_SendArray(uint8_t *Array, uint16_t Length)
{
	uint16_t i;
	for (i = 0; i < Length; i ++)		//遍历数组
	{
		Serial_SendByte(Array[i]);		//依次调用Serial_SendByte发送每个字节数据
	}
}

/**
  * 函    数：串口发送一个字符串
  * 参    数：String 要发送字符串的首地址
  * 返 回 值：无
  */
void Serial_SendString(char *String)
{
    /* 不用8位索引；长于255字节的诊断行也必须正确结束。仅供前台调用。 */
    if(!String) return;
    while(*String) Serial_SendByte((uint8_t)*String++);
}

void Serial_Printf(char *format, ...)
{
    char text[160];
    int length;
    va_list args;
    va_start(args,format);
    length=vsnprintf(text,sizeof(text),format,args);
    va_end(args);
    /* 前台遥测有界输出；禁止从中断调用。截断的控制行不发送。 */
    if(length>0 && length<(int)sizeof(text)) Serial_SendArray((uint8_t *)text,(uint16_t)length);
}

/**
  * 函    数：串口发送数据包
  * 参    数：无
  * 返 回 值：无
  * 说    明：调用此函数后，Serial_TxPacket数组的内容将加上包头（FF）包尾（FE）后，作为数据包发送出去
  */
void Serial_SendPacket(void)
{
	uint8_t checksum = 0;
	uint8_t i;
	Serial_SendByte(0xFF);
	Serial_SendByte(Serial_TxType);
	checksum ^= Serial_TxType;
	for (i = 0; i < SERIAL_PAYLOAD_SIZE; i ++)
	{
		Serial_SendByte(Serial_TxPacket[i]);
		checksum ^= Serial_TxPacket[i];
	}
	Serial_SendByte(checksum);
	Serial_SendByte(0xFE);
}

void Serial_SetTxType(uint8_t message_type)
{
	Serial_TxType = message_type;
}

/**
  * 函    数：获取串口接收数据包标志位
  * 参    数：无
  * 返 回 值：串口接收数据包标志位，范围：0~1，接收到数据包后，标志位置1，读取后标志位自动清零
  */
/* 匹配、复制、消费同处一个极短临界区；恢复调用者原有中断状态。
 * expected_type==0 表示任意类型。未匹配不能消费，也不能改写前台快照。 */
uint8_t Serial_TakeMessage(uint8_t expected_type, uint8_t *type, uint8_t *payload)
{
    uint32_t saved=__get_PRIMASK();
    uint8_t ready,i;
    __disable_irq();
    ready=Serial_RxFlag && (!expected_type || ordinary_type==expected_type);
    if(ready) {
        *type=ordinary_type;
        for(i=0;i<SERIAL_PAYLOAD_SIZE;i++) payload[i]=ordinary_payload[i];
        Serial_RxFlag=0;
    }
    __set_PRIMASK(saved);
    return ready;
}

uint8_t Serial_GetRxFlag(void)
{
    return Serial_GetRxMessage(0);
}

uint8_t Serial_GetRxMessage(uint8_t expected_type)
{
    uint8_t type,payload[SERIAL_PAYLOAD_SIZE],i;
    if(!Serial_TakeMessage(expected_type,&type,payload)) return 0;
    Serial_RxType=type;
    for(i=0;i<SERIAL_PAYLOAD_SIZE;i++) Serial_RxPacket[i]=payload[i];
    return 1;
}

void Serial_ClearRxPacket(void)
{
    uint32_t saved=__get_PRIMASK();
    uint8_t i;
    __disable_irq();
    Serial_RxFlag=0;
    __set_PRIMASK(saved);
    Serial_RxType=0;
    for(i=0;i<SERIAL_PAYLOAD_SIZE;i++) Serial_RxPacket[i]=0;
}

static uint8_t RxState = 0;		//定义表示当前状态机状态的静态变量

void set_Rxstate(uint8_t i)
{
	RxState = i;
}

/**
  * 函    数：USART1中断函数
  * 参    数：无
  * 返 回 值：无
  * 注意事项：此函数为中断函数，无需调用，中断触发后自动执行
  *           函数名为预留的指定名称，可以从启动文件复制
  *           请确保函数名正确，不能有任何差异，否则中断函数将不能进入
  */
void USART1_IRQHandler(void)
{
	static uint8_t pRxPacket = 0;	//定义表示当前接收数据位置的静态变量
	static uint8_t checksum = 0;
	static uint8_t received_checksum = 0;
    static uint8_t incoming_type,incoming[SERIAL_PAYLOAD_SIZE];
	if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET)		//判断是否是USART1的接收事件触发的中断
	{
		uint8_t RxData = USART_ReceiveData(USART1);				//读取数据寄存器，存放在接收的数据变量
		
		/*使用状态机的思路，依次处理数据包的不同部分*/
		
		/*当前状态为0，接收数据包包头*/
		if (RxState == 0)
		{
			if (RxData == 0xFF)			//如果数据确实是包头
			{
				RxState = 1;			//置下一个状态
				pRxPacket = 0;			//数据包的位置归零
				checksum = 0;
			}
		}
		/*状态1：消息类型*/
		else if (RxState == 1)
		{
			incoming_type = RxData;
			checksum ^= RxData;
			RxState = 2;
		}
		/*状态2：15字节载荷*/
		else if (RxState == 2)
		{
			incoming[pRxPacket] = RxData;
			checksum ^= RxData;
			pRxPacket ++;				//数据包的位置自增
			if (pRxPacket >= SERIAL_PAYLOAD_SIZE)
			{
				RxState = 3;
			}
		}
		/*状态3：异或校验*/
		else if (RxState == 3)
		{
			received_checksum = RxData;
			RxState = 4;
		}
		/*状态4：包尾*/
		else if (RxState == 4)
		{
			if ((RxData == 0xFE) && (received_checksum == checksum))
			{
                uint8_t i;
                if(incoming_type==SERIAL_MSG_DYNAMIC) {
                    for(i=0;i<SERIAL_PAYLOAD_SIZE;i++) dynamic_payload[i]=incoming[i];
                    dynamic_pending=1;
                } else {
                    /* 半帧或坏校验不能污染上一条合法回复。 */
                    for(i=0;i<SERIAL_PAYLOAD_SIZE;i++) ordinary_payload[i]=incoming[i];
                    ordinary_type=incoming_type;
                    Serial_RxFlag=1;
                }
			}
			RxState = 0;
		}
		USART_ClearITPendingBit(USART1, USART_IT_RXNE);		//清除标志位
	}
}
