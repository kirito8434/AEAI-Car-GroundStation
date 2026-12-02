#include "PID.h"

void PID_Init(PID_TypeDef *pid, float kp, float ki, float kd, float iLim, float outLim)
{
    pid->kp = kp; pid->ki = ki; pid->kd = kd;
    pid->integral = 0; pid->lastErr = 0;
    pid->integralLimit = iLim; pid->outLimit = outLim;
}

float PID_Calc(PID_TypeDef *pid, float target, float actual, float dt)
{
    float err = target - actual;
    float out;

    pid->integral += err * dt;
    if (pid->integral > pid->integralLimit)  pid->integral = pid->integralLimit;
    if (pid->integral < -pid->integralLimit) pid->integral = -pid->integralLimit;

    out = pid->kp * err
        + pid->ki * pid->integral
        + pid->kd * (err - pid->lastErr) / dt;
    pid->lastErr = err;

    if (out > pid->outLimit)  out = pid->outLimit;
    if (out < -pid->outLimit) out = -pid->outLimit;
    return out;
}

void PID_Reset(PID_TypeDef *pid)
{
    pid->integral = 0;
    pid->lastErr = 0;
}
