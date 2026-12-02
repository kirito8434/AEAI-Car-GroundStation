#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f10x.h"

uint8_t MPU6050_Init(void);          /* 返回 0 成功, 1 失败(检查接线) */
void MPU6050_Calibrate(void);        /* 静止约 2s, 标定陀螺仪 Z 零偏, 上电后调用一次 */
float MPU6050_GetGyroZ(void);        /* 单位: deg/s, 已扣零偏 */

#endif
