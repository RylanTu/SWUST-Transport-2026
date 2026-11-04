#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdio.h>

#define SERIAL_PAYLOAD_SIZE 15

#define SERIAL_MSG_TASK      ((uint8_t)'Q')
#define SERIAL_MSG_POSITION  ((uint8_t)'P')
#define SERIAL_MSG_VERIFY    ((uint8_t)'V')
#define SERIAL_MSG_STATUS    ((uint8_t)'S')
#define SERIAL_MSG_ERROR     ((uint8_t)'E')
#define SERIAL_MSG_CALIBRATION ((uint8_t)'M')
#define SERIAL_MSG_DYNAMIC ((uint8_t)'D')
/* 连续控制专用邮箱：仅发布校验完整帧，取出时原子复制，不与普通回复混用。 */
uint8_t Serial_TakeDynamic(uint8_t payload[SERIAL_PAYLOAD_SIZE]);

extern uint8_t Serial_TxPacket[SERIAL_PAYLOAD_SIZE];
extern uint8_t Serial_TxType;
extern volatile uint8_t Serial_RxPacket[SERIAL_PAYLOAD_SIZE];
extern volatile uint8_t Serial_RxType;
extern int code1[3];
extern int code2[3];
extern volatile uint8_t Serial_RxFlag;


void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendArray(uint8_t *Array, uint16_t Length);
void Serial_SendString(char *String);
void Serial_SendNumber(uint32_t Number, uint8_t Length);
void Serial_Printf(char *format, ...);
void set_Rxstate(uint8_t i);

void Serial_SendPacket(void);
void Serial_SetTxType(uint8_t message_type);
/* 原子取出普通消息；类型0接受任意消息。旧Get接口返回稳定的前台快照。 */
uint8_t Serial_TakeMessage(uint8_t expected_type, uint8_t *type, uint8_t *payload);
uint8_t Serial_GetRxFlag(void);
uint8_t Serial_GetRxMessage(uint8_t expected_type);
void Serial_ClearRxPacket(void);

#endif
