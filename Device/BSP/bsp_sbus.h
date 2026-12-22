/*
 * bsp_sbus.h
 *
 *  Created on: Mar 8, 2022
 *      Author: Administrator
 */

#ifndef BSP_SBUS_H_
#define BSP_SBUS_H_

#include "stdint.h"

#define SBUS_SIGNAL_OK          0x00
#define SBUS_SIGNAL_LOST        0x01
#define SBUS_SIGNAL_FAILSAFE    0x03
#define SBUS_ALL_CHANNELS       0x00

#ifdef __cplusplus
extern "C" {
#endif
// 本机 SBUS 原始通道值（11 位），来源为接收机实测及故障快照。
// CH5/SWA 中挡上电；CH6/SWB 低挡上电、高挡解锁；CH7/SWC 低挡正常、高于中点急停。
#define SBUS_LOW  192
#define SBUS_MID  992
#define SBUS_HIGH 1792
// 原控制量每 5 格对应原始值 8 格，原摇杆启动偏移 200 对应 320。
#define SBUS_STICK_THRESHOLD 320

// 下标从 0 开始，默认发布 CH1～CH10；故障快照也保存原始值。
extern int16_t g_sbus_channels[18];
// SWC 急停由 UART5 锁存，拨回正常档不会解除，须复位主控。
extern volatile uint8_t emergency_stop_latched;
extern volatile uint32_t sbus_uart_error_count;
extern volatile uint32_t sbus_uart_last_error;
void SBUS_Reveive(uint8_t data);
uint8_t SBUS_Handle(void);  // 解析到一帧有效数据时返回 1。
uint8_t SBUS_IsOnline(void);

#ifdef __cplusplus
}

#endif

#endif /* BSP_SBUS_H_ */
