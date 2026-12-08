#ifndef __ODOMETRY_H
#define __ODOMETRY_H

#include "stm32f10x.h"

/* ================= 机械标定参数 (按自己小车实测微调) ================= */
/* 往前推小车时, 如果某侧编码器读数为负, 把对应符号改成 -1 */
#define ODOM_LEFT_SIGN    (1)
#define ODOM_RIGHT_SIGN   (-1)

/* 每厘米对应的编码器脉冲数 (按实测 150cm -> 140 修正: 73.5 * 140 / 150 = 68.6) */
#define ODOM_PULSES_PER_CM  68.6f
/* ===================================================================== */

/* 清零 X, Y 坐标、累计路程与陀螺仪 Yaw 角度 */
void Odom_Reset(void);

/* 每 10ms 调用一次 (dt = 0.01f): 融合左右编码器与 MPU6050 更新 (X, Y) */
void Odom_Update(float dt);

/* 读取当前全局坐标 X, Y (单位: cm) */
float Odom_GetX(void);
float Odom_GetY(void);

/* 读取最近一次 10ms 周期内的左右轮速度 (单位: 脉冲/10ms, 已统一为向前为正) */
int16_t Odom_GetSpeedL(void);
int16_t Odom_GetSpeedR(void);

/* 读取当前偏航角 Yaw (单位: 度) 与累计行驶总路程 (单位: cm) */
float Odom_GetYaw(void);
float Odom_GetTotalDist(void);

/* 计算起点 (0, 0) 到当前 (X, Y) 的直线距离 (用于自动测 AB / BC 跨度) */
float Odom_GetLineDist(void);

/* 计算起点 (0, 0) 到当前 (X, Y) 连线的角度 (单位: 度, 用于半圆弧自动算直行方向) */
float Odom_GetChordAngle(void);

#endif
