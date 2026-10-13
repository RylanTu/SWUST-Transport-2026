#ifndef __IMU_H
#define __IMU_H

#include <stdint.h>
uint32_t imu_angle_sequence(void);
void imu_yaw_sample(float *yaw,uint32_t *sequence,uint32_t *stamp);
void imu_init();
void imu_scan(float* fAcc,float* fGyro,float* fAngle);
void Uart2Send(unsigned char *p_data, unsigned int uiSize);
void Usart2Init(unsigned int uiBaud);

#endif