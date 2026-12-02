#include "Motor.h"

/*
 * 接线 (L298N):
 *   ENA <- PA6  (TIM3_CH1 PWM)   IN1 <- PB12, IN2 <- PB13   左电机
 *   ENB <- PA7  (TIM3_CH2 PWM)   IN3 <- PB14, IN4 <- PB15   右电机
 * PWM 10kHz, 8 位精度习惯下 ARR=99 -> 占空比 0~100 映射到 0~1000
 */

void Motor_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    /* PWM 引脚 PA6 PA7 复用推挽 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 方向引脚 PB12~PB15 推挽输出 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* 默认全低 = 滑行停止 */
    GPIO_ResetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15);

    /* TIM3: 72MHz / 72 / 100 = 10kHz */
    TIM_TimeBaseStructure.TIM_Period = 100 - 1;        /* ARR, 占空比分辨率 1% */
    TIM_TimeBaseStructure.TIM_Prescaler = 72 - 1;      /* PSC */
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure);

    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OCInitStructure.TIM_Pulse = 0;
    TIM_OC1Init(TIM3, &TIM_OCInitStructure);
    TIM_OC2Init(TIM3, &TIM_OCInitStructure);
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM3, ENABLE);
    TIM_Cmd(TIM3, ENABLE);
}

/* speed: -1000~+1000, 正=前进, 负=后退 */
static void SetOneMotor(uint16_t channel, uint16_t inH, uint16_t inL, int16_t speed)
{
    uint16_t pwm;
    if (speed > 1000) speed = 1000;
    if (speed < -1000) speed = -1000;

    if (speed > 0) {           /* 前进: INH=1, INL=0 */
        GPIO_SetBits(GPIOB, inH);
        GPIO_ResetBits(GPIOB, inL);
        pwm = speed;
    } else if (speed < 0) {    /* 后退: INH=0, INL=1 */
        GPIO_ResetBits(GPIOB, inH);
        GPIO_SetBits(GPIOB, inL);
        pwm = -speed;
    } else {                   /* 停止: 双低滑行 */
        GPIO_ResetBits(GPIOB, inH);
        GPIO_ResetBits(GPIOB, inL);
        pwm = 0;
    }
    pwm = pwm / 10;            /* 1000 -> ARR 100 */
    if (channel == 1) TIM_SetCompare1(TIM3, pwm);
    else              TIM_SetCompare2(TIM3, pwm);
}

void Motor_SetSpeed(int16_t left, int16_t right)
{
    SetOneMotor(1, GPIO_Pin_12, GPIO_Pin_13, left);   /* 左: ENA/IN1/IN2 */
    SetOneMotor(2, GPIO_Pin_14, GPIO_Pin_15, right);  /* 右: ENB/IN3/IN4 */
}

void Motor_Stop(void)
{
    Motor_SetSpeed(0, 0);
}
