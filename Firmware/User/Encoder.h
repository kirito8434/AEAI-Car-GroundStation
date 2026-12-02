#ifndef __ENCODER_H
#define __ENCODER_H

#include "stm32f10x.h"

/* ===== 按你的电机实际参数修改 ===== */
/* JGB520 编码器每转线数(电机轴) x 减速比 x 2(AB两相,4倍频=乘4) */
#define ENCODER_CPR      3900.0f   /* 例: 13线 x 30减速比 x 2相(2倍计数)=780; 4倍频再x2 -> 按实测改 */
#define WHEEL_DIAMETER_MM 65.0f    /* 轮子直径 mm, 按实测改 */
#define PI_F 3.1415926f

void Encoder_Init(void);
/* 返回本次读取间隔内编码器增量(带符号), 内部清零计数 */
int32_t Encoder_GetDelta(uint8_t ch);     /* ch: 1=左(TIM2), 2=右(TIM4) */
/* 由增量换算走过的距离 mm */
float Encoder_DeltaToMM(int32_t delta);

#endif
