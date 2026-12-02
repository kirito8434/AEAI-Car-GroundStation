#include "Encoder.h"

/*
 * 编码器接口 (AB相正交解码, 4倍频):
 *   左电机编码器: TIM2_CH1=PA0, TIM2_CH2=PA1
 *   右电机编码器: TIM4_CH1=PB6, TIM4_CH2=PB7
 * 注意: 若车轮转向与计数方向相反, 在 Encoder_GetDelta 返回值前加负号即可。
 */

static void EncoderTIM_Init(TIM_TypeDef *TIMx, uint16_t pin1, uint16_t pin2,
                            GPIO_TypeDef *port, uint32_t timClk)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;

    RCC_APB1PeriphClockCmd(timClk, ENABLE);

    GPIO_InitStructure.GPIO_Pin = pin1 | pin2;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;   /* 上拉输入, 编码器开漏输出时更稳 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(port, &GPIO_InitStructure);

    TIM_TimeBaseStructure.TIM_Period = 0xFFFF;      /* 最大计数范围, 用溢出前取差即可 */
    TIM_TimeBaseStructure.TIM_Prescaler = 0;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIMx, &TIM_TimeBaseStructure);

    /* 双通道正交, TI1+TI2 同时计数(4倍频) */
    TIM_EncoderInterfaceConfig(TIMx, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    TIM_Cmd(TIMx, ENABLE);
}

void Encoder_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
    EncoderTIM_Init(TIM2, GPIO_Pin_0, GPIO_Pin_1, GPIOA, RCC_APB1Periph_TIM2);  /* 左 */
    EncoderTIM_Init(TIM4, GPIO_Pin_6, GPIO_Pin_7, GPIOB, RCC_APB1Periph_TIM4);  /* 右 */
}

int32_t Encoder_GetDelta(uint8_t ch)
{
    TIM_TypeDef *TIMx = (ch == 1) ? TIM2 : TIM4;
    int16_t delta = (int16_t)TIM_GetCounter(TIMx);  /* 强转处理溢出回绕 */
    TIM_SetCounter(TIMx, 0);
    return (int32_t)delta;
}

float Encoder_DeltaToMM(int32_t delta)
{
    return (float)delta / ENCODER_CPR * PI_F * WHEEL_DIAMETER_MM;
}
