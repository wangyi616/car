#ifndef __TIMER_H
#define __TIMER_H

#include "stm32f10x.h"

/* 初始化 TIM4 为 10ms 定时中断 (100Hz 控制心跳) */
void Timer4_Init_10ms(void);

/* 10ms 周期回调函数 (在定时器中断里自动被调用, 用户在 main.c 或控制文件里实现) */
void Timer4_10ms_Callback(void);

#endif
