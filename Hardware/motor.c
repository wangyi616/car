#include "motor.h"

void Motor_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    /* 1. 开启 GPIOA, GPIOB 和高级定时器 TIM1 时钟 (都在 APB2 总线上) */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_TIM1, ENABLE);

    /* 2. 配置 PA8 (TIM1_CH1 -> PWMA) 和 PA11 (TIM1_CH4 -> PWMB) 为复用推挽输出 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_8 | GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 3. 配置 PB5(STBY) 和 PB12~PB15(AIN1/2, BIN1/2 方向) 为普通推挽输出 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_5 | GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* 默认方向脚全拉低 (停止), 同时拉高 PB5 (STBY=1 使能 TB6612) */
    GPIO_ResetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15);
    GPIO_SetBits(GPIOB, GPIO_Pin_5);

    /* 4. 配置 TIM1 时基: 72MHz / 7200 = 10kHz PWM 频率 */
    TIM_TimeBaseStructInit(&TIM_TimeBaseInitStructure);
    TIM_TimeBaseInitStructure.TIM_Period        = MOTOR_MAX_PWM - 1;
    TIM_TimeBaseInitStructure.TIM_Prescaler     = 0;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStructure);

    /* 5. 配置 CH1 (PA8) 和 CH4 (PA11) 为 PWM 模式 1 */
    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OCInitStructure.TIM_Pulse       = 0;

    TIM_OC1Init(TIM1, &TIM_OCInitStructure);
    TIM_OC4Init(TIM1, &TIM_OCInitStructure);

    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(TIM1, TIM_OCPreload_Enable);

    /* 6. 高级定时器 TIM1 必须开启主输出使能 (MOE), 否则引脚没有波形! */
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
    TIM_Cmd(TIM1, ENABLE);
}

void Motor_SetLeft(int16_t pwm)
{
    if (pwm > MOTOR_MAX_PWM)  pwm = MOTOR_MAX_PWM;
    if (pwm < -MOTOR_MAX_PWM) pwm = -MOTOR_MAX_PWM;

    if (pwm > 0)
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_12);  /* AIN1 = 0 */
        GPIO_SetBits(GPIOB, GPIO_Pin_13);    /* AIN2 = 1 */
        TIM_SetCompare1(TIM1, (uint16_t)pwm);
    }
    else if (pwm < 0)
    {
        GPIO_SetBits(GPIOB, GPIO_Pin_12);    /* AIN1 = 1 */
        GPIO_ResetBits(GPIOB, GPIO_Pin_13);  /* AIN2 = 0 */
        TIM_SetCompare1(TIM1, (uint16_t)(-pwm));
    }
    else
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_13);
        TIM_SetCompare1(TIM1, 0);
    }
}

void Motor_SetRight(int16_t pwm)
{
    if (pwm > MOTOR_MAX_PWM)  pwm = MOTOR_MAX_PWM;
    if (pwm < -MOTOR_MAX_PWM) pwm = -MOTOR_MAX_PWM;

    if (pwm > 0)
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_14);  /* BIN1 = 0 */
        GPIO_SetBits(GPIOB, GPIO_Pin_15);    /* BIN2 = 1 */
        TIM_SetCompare4(TIM1, (uint16_t)pwm);
    }
    else if (pwm < 0)
    {
        GPIO_SetBits(GPIOB, GPIO_Pin_14);    /* BIN1 = 1 */
        GPIO_ResetBits(GPIOB, GPIO_Pin_15);  /* BIN2 = 0 */
        TIM_SetCompare4(TIM1, (uint16_t)(-pwm));
    }
    else
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_14 | GPIO_Pin_15);
        TIM_SetCompare4(TIM1, 0);
    }
}

void Motor_SetPWM(int16_t left_pwm, int16_t right_pwm)
{
    Motor_SetLeft(left_pwm);
    Motor_SetRight(right_pwm);
}

void Motor_Stop(void)
{
    Motor_SetPWM(0, 0);
}
