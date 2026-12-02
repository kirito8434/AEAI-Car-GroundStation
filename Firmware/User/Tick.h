#ifndef __TICK_H
#define __TICK_H

#include "stm32f10x.h"

void Tick_Init(void);        /* TIM1 1kHz 毫秒时基 */
uint32_t GetTick(void);

#endif
