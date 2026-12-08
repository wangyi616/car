#ifndef __ENCODER_H
#define __ENCODER_H

#include "stm32f10x.h"

/* 初始化左右轮编码器 (左轮 TIM2: PA0/PA1, 右轮 TIM3: PA6/PA7) */
void Encoder_Init(void);

/* 读取左轮自上次调用以来的增量脉冲数 (正转/反转带正负号) 并清零计数 */
int16_t Encoder_GetLeft(void);

/* 读取右轮自上次调用以来的增量脉冲数 (正转/反转带正负号) 并清零计数 */
int16_t Encoder_GetRight(void);

#endif
