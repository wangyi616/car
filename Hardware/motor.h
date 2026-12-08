#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f10x.h"

#define MOTOR_MAX_PWM  7200

/* 初始化电机驱动 (TIM1: PA8=PWMA, PA11=PWMB; 方向: PB12~PB15) */
void Motor_Init(void);

/* 单独设置左/右轮 PWM (-7200 ~ +7200, 正数正转, 负数反转, 0 刹车/停止) */
void Motor_SetLeft(int16_t pwm);
void Motor_SetRight(int16_t pwm);

/* 同时设置左右轮 PWM */
void Motor_SetPWM(int16_t left_pwm, int16_t right_pwm);

/* 双轮立即停止 */
void Motor_Stop(void);

#endif
