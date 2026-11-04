#ifndef MOTION_RAW_LOG_H
#define MOTION_RAW_LOG_H
#include <stdint.h>
#include "robot_config.h"

/* 原始遥测仅旁路记录，不改变目标、反馈、验收或停止策略。
 * 1 CAN接收；2 CAN邮箱提交；3 邮箱结果；4 IMU原始字节块；
 * 5 控制状态；6 名义位置和请求目标；7 收尾状态；8 启动信息。
 * 发送成功只代表CAN控制器完成发送，不代表电机接受/执行。 */
#if MOTION_RAW_LOG_ACTIVE
void motion_raw_init(void);
void motion_raw_push(uint8_t kind,const void *payload,unsigned length);
void motion_raw_poll(void);
void motion_raw_imu_byte(uint8_t byte);
void motion_raw_can(uint8_t kind,uint32_t id,uint8_t ide,uint8_t rtr,
                    uint8_t dlc,uint8_t detail,const volatile uint8_t *data,
                    uint32_t ticket,uint32_t batch);
void motion_raw_tx_result(uint8_t mailbox,uint8_t status,uint8_t reason,
                          uint32_t ticket,uint32_t batch);
void motion_raw_control(float target,float yaw,float output,uint32_t elapsed,
                         uint32_t duration,unsigned phase,unsigned error,unsigned active);
#else
#define motion_raw_init() ((void)0)
#define motion_raw_push(...) ((void)0)
#define motion_raw_poll() ((void)0)
#define motion_raw_imu_byte(...) ((void)0)
#define motion_raw_can(...) ((void)0)
#define motion_raw_tx_result(...) ((void)0)
#define motion_raw_control(...) ((void)0)
#endif
#endif
