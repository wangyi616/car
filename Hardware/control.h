#ifndef __CONTROL_H
#define __CONTROL_H

#include "stm32f10x.h"

/* ================= 方向极性微调 (架空测试时确认) ================= */
/* 手把车头往左拧时, 如果左轮变快右轮变慢(加剧左偏), 把 1 改成 -1 */
#define YAW_TURN_SIGN   (1)
/* 灰度循迹转向极性: 压线偏左时如果往左拐(越偏越远), 把 1 改成 -1 */
#define GRAY_TURN_SIGN  (1)
/* ================================================================= */

/* 自定义任务参数结构体 (标准地图默认: AB=100cm, BC=80cm) */
typedef struct {
    float   dist_AB;      /* A 到 B 直行距离 (cm), 标准地图 100.0 */
    float   dist_BC;      /* B 到 C 半圆跨度 (cm), 标准地图 80.0 (R=40cm) */
    float   angle_add;    /* 题目3在自动算出的最小斜穿角基础上"改大"的角度 (度), 默认 0.0 */
    uint8_t task_mode;    /* 1:题目1  2:题目2  3:题目3  4:4圈8字  5:跑圈自动调PID+测地图大小 */
    uint8_t circle_num;   /* 圈数 */
} CarConfig_t;

extern CarConfig_t g_car_cfg;

/* 初始化 5 路灰度引脚与控制状态 */
void Control_Init(void);

/* 启动 / 紧急停止小车 */
void Control_Start(void);
void Control_Stop(void);
uint8_t Control_IsRunning(void);

/* 获取当前状态机阶段编号 (方便 OLED 显示调试) */
uint8_t Control_GetStep(void);

/* 计算并返回题目3的几何最小旋转角 (atan2(BC, AB), 单位: 度) */
float Control_GetMinAngle(void);

/* 无线/菜单动态调整灰度循迹 PD 参数与基础速度 */
void Control_SetGrayPID(float kp, float kd);
float Control_GetGrayKp(void);
float Control_GetGrayKd(void);
void Control_SetSpeed(float fast_spd, float slow_spd);

/* 查询并清除“自动调参/地图测量/陀螺仪校准已更新”标志 */
uint8_t Control_TakeAutoTuneFlag(void);
uint8_t Control_TakeMapUpdateFlag(void);
uint8_t Control_TakeGyroTuneFlag(void);

/* 每 10ms 在 TIM4 中断里调用一次: 执行速度闭环 + 航向/循迹 + 状态机 */
void Control_10ms_Loop(void);

#endif
