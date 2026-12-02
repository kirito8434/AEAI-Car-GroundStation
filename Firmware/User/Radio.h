#ifndef __RADIO_H
#define __RADIO_H

#include "stm32f10x.h"

/* 下行指令类型 */
#define CMD_MANUAL 0x10   /* payload: vL i16, vR i16 (mm/s) */
#define CMD_GOTO   0x11   /* payload: x i16, y i16 (cm)     */
#define CMD_STOP   0x12
#define CMD_ZERO   0x13

/* 上行遥测类型 */
#define TLM_STATE 0x01

void Radio_Init(void);          /* USART1 9600 8N1, PA9=TX, PA10=RX */
void Radio_Poll(void);          /* 主循环调用: 解析收到的指令帧 */
void Radio_SendTelemetry(void); /* 100ms 周期: 回传结构化状态帧 */
uint32_t Radio_LastCmdMs(void); /* 最后收到指令的时间戳, 用于失联停车 */

#endif
