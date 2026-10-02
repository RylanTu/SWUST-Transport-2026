#ifndef __UART6_CKP_H
#define __UART6_CKP_H
#include "stdio.h"	
#include "stm32f4xx_conf.h"
#include "sys.h" 

void uart6_init(uint32_t bound);
void HMISends(char *buf1);		  
void HMISendb(uint8_t k);	
typedef struct
{
    uint8_t kind; /* 0 edit, 1 confirm, 2 frozen start, 3 start request, 4 color calibration, 5 Jetson reboot, 6 parked IMU */
    uint16_t sequence;
    uint16_t token; /* kind 4: action 1..9; kind 6: 1 calibrate, 2 exit, 3 hold */
    uint8_t start_zone; /* kind 4: group 1 material, 2 ring */
    uint32_t obstacle_mask; /* route mask; kind 4: selected color 0..6 */
} HMI_RoutePacket;
uint8_t HMI_TakeRoutePacket(HMI_RoutePacket *packet);
void HMI_ProcessRxByte(uint8_t data);
void HMI_LockRouteConfig(void);
void HMI_UnlockRouteConfig(void);
uint8_t HMI_IsRouteConfigLocked(void);

#endif
