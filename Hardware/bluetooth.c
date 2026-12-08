#include "bluetooth.h"
#include "control.h"
#include "odometry.h"
#include "mpu6050.h"
#include <stdlib.h>

#define BT_BUF_SIZE 32

static volatile char bt_rx_buf[BT_BUF_SIZE];
static volatile uint8_t bt_rx_len = 0;
static volatile uint8_t bt_cmd_ready = 0;
static volatile char bt_instant_cmd = 0;

void BT_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    /* 1. 开启 GPIOA 和 USART1 时钟 (都在 APB2 上) */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* 2. PA9 (TX) 复用推挽输出, PA10 (RX) 浮空输入 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 3. 配置串口参数: 波特率(默认9600), 8位数据, 1停止位, 无校验 */
    USART_InitStructure.USART_BaudRate            = baudrate;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART1, &USART_InitStructure);

    /* 4. 开启接收中断 */
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART1, ENABLE);
}

void BT_SendString(const char *str)
{
    while (*str)
    {
        USART_SendData(USART1, (uint16_t)(*str++));
        while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    }
}

/* 重定向 printf 到蓝牙串口 (需要 Keil 勾选 Use MicroLIB) */
int fputc(int ch, FILE *f)
{
    (void)f;
    USART_SendData(USART1, (uint16_t)ch);
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    return ch;
}

void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET)
    {
        char ch = (char)USART_ReceiveData(USART1);

        /* 最高优先级急停: 任何状态下收到 T/t 立刻停车并清空残留缓冲 */
        if (ch == 'T' || ch == 't')
        {
            Control_Stop();
            bt_rx_len = 0;
            bt_cmd_ready = 0;
            bt_instant_cmd = 'T';
            return;
        }

        /* 单字符快捷发车: G/g */
        if (bt_rx_len == 0 && (ch == 'G' || ch == 'g'))
        {
            bt_instant_cmd = ch;
        }
        else if (ch == '\r' || ch == '\n' || ch == ';')
        {
            if (bt_rx_len > 0)
            {
                bt_rx_buf[bt_rx_len] = '\0';
                bt_cmd_ready = 1;
                bt_rx_len = 0;
            }
        }
        else if (bt_rx_len < BT_BUF_SIZE - 1)
        {
            bt_rx_buf[bt_rx_len++] = ch;
        }
        else
        {
            bt_rx_len = 0; /* 溢出保护, 自动清零 */
        }
    }
}

void BT_Process(void)
{
    /* 1. 处理单字符急停/发车反馈 */
    if (bt_instant_cmd)
    {
        char c = bt_instant_cmd;
        bt_instant_cmd = 0;
        if (c == 'G' || c == 'g') {
            Control_Start();
            printf("OK: Start Mode %d\r\n", g_car_cfg.task_mode);
        } else if (c == 'T') {
            Control_Stop();
            printf("OK: Stop\r\n");
        }
    }

    /* 2. 处理带参数的指令 (需以回车或分号 ; 结尾, 例如 M6; P8.5; D3.0; A100;) */
    if (bt_cmd_ready)
    {
        char cmd = bt_rx_buf[0];
        float val = (float)atof((const char *)&bt_rx_buf[1]);
        bt_cmd_ready = 0;

        switch (cmd)
        {
            case 'M': case 'm':
                if (val >= 1 && val <= 6) {
                    g_car_cfg.task_mode = (uint8_t)val;
                    printf("OK: Mode=%d\r\n", g_car_cfg.task_mode);
                }
                break;
            case 'A': case 'a':
                g_car_cfg.dist_AB = val;
                printf("OK: AB=%.1f\r\n", g_car_cfg.dist_AB);
                break;
            case 'B': case 'b':
                g_car_cfg.dist_BC = val;
                printf("OK: BC=%.1f\r\n", g_car_cfg.dist_BC);
                break;
            case 'R': case 'r':
            {
                float min_ang = Control_GetMinAngle();
                g_car_cfg.angle_add = val;
                printf("OK: Min=%.2f Add=%.2f Total=%.2f\r\n",
                       min_ang, g_car_cfg.angle_add, min_ang + g_car_cfg.angle_add);
                break;
            }
            case 'P': case 'p':
                Control_SetGrayPID(val, Control_GetGrayKd());
                printf("OK: Kp=%.2f\r\n", Control_GetGrayKp());
                break;
            case 'D': case 'd':
                Control_SetGrayPID(Control_GetGrayKp(), val);
                printf("OK: Kd=%.2f\r\n", Control_GetGrayKd());
                break;
            case 'S': case 's':
                Control_SetSpeed(val, val * 0.65f);
                printf("OK: Speed=%.1f\r\n", val);
                break;
            case 'C': case 'c':
                Control_Stop();
                TIM_Cmd(TIM4, DISABLE); /* 校准时暂停 TIM4, 防止与后台 I2C 抢占总线 */
                MPU6050_Calibrate();
                Odom_Reset();
                TIM_Cmd(TIM4, ENABLE);
                printf("OK: Calibrated & Reset (0,0)\r\n");
                break;
            default:
                printf("Cmd: G(Go) T(Stop) C;(Calib) M1~5; A B R P D S\r\n");
                break;
        }
    }
}
