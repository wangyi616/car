#include "timer.h"

void Timer4_Init_10ms(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    /* 1. 开启 TIM4 时钟 (TIM4 挂在 APB1 总线上, 输入时钟 72MHz) */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

    /* 2. 配置 10ms 定时周期: 72,000,000 / 7200 / 100 = 100 Hz (10ms) */
    TIM_TimeBaseStructInit(&TIM_TimeBaseInitStructure);
    TIM_TimeBaseInitStructure.TIM_Prescaler     = 7200 - 1;  /* 72MHz / 7200 = 10kHz */
    TIM_TimeBaseInitStructure.TIM_Period        = 100 - 1;   /* 计 100 个数 = 10ms */
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseInitStructure);

    /* 3. 开启 TIM4 更新中断 */
    TIM_ClearFlag(TIM4, TIM_FLAG_Update);
    TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE);

    /* 4. 配置中断优先级 (NVIC) */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    NVIC_InitStructure.NVIC_IRQChannel                   = TIM4_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    /* 5. 启动定时器 */
    TIM_Cmd(TIM4, ENABLE);
}

/* 弱定义默认空回调, 防止用户还没写回调函数时编译报错 */
__weak void Timer4_10ms_Callback(void)
{
}

void TIM4_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM4, TIM_IT_Update) == SET)
    {
        TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
        Timer4_10ms_Callback();
    }
}
