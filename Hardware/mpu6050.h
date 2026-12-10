#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f10x.h"

/* 初始化 MPU6050 (使用 PB6=SCL, PB7=SDA 软件 I2C) */
void MPU6050_Init(void);

/* 读取芯片 ID (WHO_AM_I, 正版通常为 0x68) */
uint8_t MPU6050_GetID(void);

/* 读取 Z 轴原始角速度 (16位有符号整数) */
int16_t MPU6050_GetGyroZ_Raw(void);

/* 上电静止零偏校准 (调用时务必保持小车静止约 1 秒) */
void MPU6050_Calibrate(void);

/* 读取校准后的 Z 轴角速度 (单位: 度/秒) */
float MPU6050_GetGyroZ_DPS(void);

/* 按时间步长 dt(秒) 积分更新偏航角 Yaw, 返回当前角度 (单位: 度) */
float MPU6050_UpdateYaw(float dt);

/* 获取当前偏航角 Yaw ([-180,180]) / 累计总角度 (不回绕) / 清零 */
float MPU6050_GetYaw(void);
float MPU6050_GetTotalYaw(void);
void MPU6050_ResetYaw(void);

/* 读取/调整陀螺仪灵敏度比例系数与零偏 (用于跑圈及过点静止校准) */
float MPU6050_GetGyroScale(void);
void MPU6050_SetGyroScale(float scale);
float MPU6050_GetBias(void);
void MPU6050_SetBias(float bias);

#endif
