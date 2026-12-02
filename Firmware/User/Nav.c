#include "Nav.h"
#include "Motor.h"
#include "Encoder.h"
#include "MPU6050.h"
#include "PID.h"
#include <math.h>

/* ===== 速度环 PID 参数 (先按默认值调, 再实测整定) ===== */
#define SP_KP 1.2f
#define SP_KI 0.8f
#define SP_KD 0.0f
/* ===== 航向纠偏参数 (直线行驶的关键) ===== */
#define HD_KP 3.0f        /* 每度偏差补偿的 mm/s 差速 */
#define ROT_SPEED 120.0f  /* 原地转向轮速 mm/s */
#define GOTO_SPEED 300.0f /* 前往目标巡航速度 mm/s */
#define ARRIVE_CM 8.0f    /* 到点判定半径 cm */
#define AIM_DEG   6.0f    /* 对准判定角度 deg */

#define DT 0.01f          /* 控制周期 10ms */

CarState gCar;
static PID_TypeDef pidL, pidR;
static float setL = 0, setR = 0;   /* 轮速目标 mm/s */

static float NormDeg(float d)      /* 归一化到 (-180,180] */
{
    while (d > 180.0f)  d -= 360.0f;
    while (d <= -180.0f) d += 360.0f;
    return d;
}

void Nav_Init(void)
{
    Nav_Zero();
    PID_Init(&pidL, SP_KP, SP_KI, SP_KD, 500.0f, 1000.0f);
    PID_Init(&pidR, SP_KP, SP_KI, SP_KD, 500.0f, 1000.0f);
}

void Nav_Zero(void)
{
    gCar.x = 0; gCar.y = 0; gCar.heading = 0;
    gCar.speedL = 0; gCar.speedR = 0;
    gCar.mode = MODE_IDLE;
    gCar.targetX = 0; gCar.targetY = 0;
    setL = 0; setR = 0;
    Motor_Stop();
}

void Nav_Manual(float vL, float vR)
{
    gCar.mode = MODE_MANUAL;
    setL = vL; setR = vR;
}

void Nav_Goto(float x, float y)
{
    gCar.targetX = x; gCar.targetY = y;
    gCar.mode = MODE_GOTO_ROT;
}

void Nav_Stop(void)
{
    gCar.mode = MODE_IDLE;
    setL = 0; setR = 0;
    PID_Reset(&pidL); PID_Reset(&pidR);
    Motor_Stop();
}

void Nav_Update10ms(void)
{
    /* --- 1. 里程计更新 --- */
    int32_t dL = Encoder_GetDelta(1);
    int32_t dR = Encoder_GetDelta(2);
    float mmL = Encoder_DeltaToMM(dL);
    float mmR = Encoder_DeltaToMM(dR);

    gCar.speedL = mmL / DT;
    gCar.speedR = mmR / DT;

    /* 陀螺仪积分航向 (deg/s * s) */
    gCar.heading += MPU6050_GetGyroZ() * DT;
    gCar.heading = NormDeg(gCar.heading);

    /* 位置积分: 用本轮平均速度沿航向前进 */
    {
        float dMM = (mmL + mmR) / 2.0f;
        float rad = gCar.heading * PI_F / 180.0f;
        gCar.x += dMM * sinf(rad) / 10.0f;   /* mm -> cm */
        gCar.y += dMM * cosf(rad) / 10.0f;
    }

    /* --- 2. 模式机 --- */
    switch (gCar.mode) {
    case MODE_IDLE:
        setL = 0; setR = 0;
        break;

    case MODE_MANUAL:
        /* setL/setR 已在 Nav_Manual 写入 */
        break;

    case MODE_GOTO_ROT: {
        float want = atan2f(gCar.targetX - gCar.x, gCar.targetY - gCar.y) * 180.0f / PI_F;
        float err = NormDeg(want - gCar.heading);
        if (fabsf(err) < AIM_DEG) {
            gCar.mode = MODE_GOTO_RUN;
            PID_Reset(&pidL); PID_Reset(&pidR);
        } else {
            float s = ROT_SPEED;
            if (err > 0) { setL = s;  setR = -s; }   /* 右转 */
            else         { setL = -s; setR = s;  }   /* 左转 */
        }
        break;
    }

    case MODE_GOTO_RUN: {
        float dx = gCar.targetX - gCar.x;
        float dy = gCar.targetY - gCar.y;
        float dist = sqrtf(dx * dx + dy * dy);
        if (dist < ARRIVE_CM) {
            Nav_Stop();
            gCar.mode = MODE_GOTO_DONE;
            break;
        }
        /* 航向纠偏: 目标航向与当前航向差 -> 左右轮差速 */
        float want = atan2f(dx, dy) * 180.0f / PI_F;
        float err = NormDeg(want - gCar.heading);
        float corr = HD_KP * err;
        float s = GOTO_SPEED;
        setL = s - corr;
        setR = s + corr;
        if (setL > 1000) setL = 1000; if (setL < -1000) setL = -1000;
        if (setR > 1000) setR = 1000; if (setR < -1000) setR = -1000;
        break;
    }

    case MODE_GOTO_DONE:
    default:
        break;
    }

    /* --- 3. 速度环输出 --- */
    if (gCar.mode == MODE_IDLE || gCar.mode == MODE_GOTO_DONE) {
        Motor_Stop();
    } else {
        int16_t pwmL = (int16_t)PID_Calc(&pidL, setL, gCar.speedL, DT);
        int16_t pwmR = (int16_t)PID_Calc(&pidR, setR, gCar.speedR, DT);
        Motor_SetSpeed(pwmL, pwmR);
    }
}
