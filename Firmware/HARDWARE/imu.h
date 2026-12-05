#ifndef __IMU_H
#define __IMU_H

#include <stdint.h>

/* 初始化 I2C1、MPU6050 与 TIM3（10 ms 节拍），返回 0 表示成功 */
uint8_t  IMU_Init(void);

/* 读三轴加速度与角速度原始值，返回 0 表示成功 */
uint8_t  IMU_Read(int16_t acc[3], int16_t gyro[3]);

/* 原始值换算：加速度 mg，角速度 °/s（±2 g / ±250 °/s 量程） */
void     IMU_ToPhysical(const int16_t acc[3], const int16_t gyro[3], float acc_mg[3], float gyro_dps[3]);

void     IMU_TimerIRQ(void);    /* TIM3 中断入口 */
uint8_t  IMU_TakeTick(void);    /* 取走 10 ms 节拍标志 */

#endif
