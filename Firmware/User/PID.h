#ifndef __PID_H
#define __PID_H

typedef struct {
    float kp, ki, kd;
    float integral;
    float lastErr;
    float integralLimit;   /* 积分限幅 */
    float outLimit;        /* 输出限幅 */
} PID_TypeDef;

void PID_Init(PID_TypeDef *pid, float kp, float ki, float kd, float iLim, float outLim);
float PID_Calc(PID_TypeDef *pid, float target, float actual, float dt);
void PID_Reset(PID_TypeDef *pid);

#endif
