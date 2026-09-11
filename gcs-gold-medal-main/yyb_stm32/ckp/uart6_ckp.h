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
    uint8_t kind; /* 0 edit, 1 confirm, 2 frozen start snapshot */
    uint16_t sequence;
    uint16_t token;
    uint8_t start_zone;
    uint32_t obstacle_mask; /* bits 0..8 junctions, 9..20 road midpoints */
} HMI_RoutePacket;
uint8_t HMI_TakeRoutePacket(HMI_RoutePacket *packet);
void HMI_ProcessRxByte(uint8_t data);
void HMI_LockRouteConfig(void);
void HMI_UnlockRouteConfig(void);
uint8_t HMI_IsRouteConfigLocked(void);

#endif
