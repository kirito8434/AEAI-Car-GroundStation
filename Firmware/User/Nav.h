#ifndef __NAV_H
#define __NAV_H

#include "stm32f10x.h"

/* ===== 底盘几何参数, 按实测修改 ===== */
#define WHEEL_BASE_MM 180.0f    /* 两轮中心距 mm, 实测后改 */

typedef enum {
    MODE_IDLE = 0,      /* 停车待命 */
    MODE_MANUAL = 1,    /* 手动: 直接给左右轮速度目标 mm/s */
    MODE_GOTO_ROT = 2,  /* 前往目标: 原地转向对准 */
    MODE_GOTO_RUN = 3,  /* 前往目标: 直行逼近 */
    MODE_GOTO_DONE = 4  /* 到达 */
} CarMode;

typedef struct {
    float x;            /* 位置 cm */
    float y;
    float heading;      /* 航向 deg, 顺时针为正 */
    float speedL;       /* 实测轮速 mm/s */
    float speedR;
    CarMode mode;
    float targetX;      /* 目标 cm */
    float targetY;
} CarState;

extern CarState gCar;

void Nav_Init(void);
void Nav_Manual(float vL, float vR);     /* mm/s */
void Nav_Goto(float x, float y);         /* cm */
void Nav_Stop(void);
void Nav_Zero(void);                     /* 里程计清零, 当前点为原点 */
/* 10ms 控制周期: 更新里程计 + 模式机 + 输出电机 PWM */
void Nav_Update10ms(void);

#endif
