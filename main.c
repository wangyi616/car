#include "stm32f10x.h"
#include "oled.h"
#include "mpu6050.h"
#include "encoder.h"
#include "motor.h"
#include "timer.h"
#include "odometry.h"
#include "control.h"
#include "bluetooth.h"

/* 每 10ms 由 TIM4 硬件中断自动调用: 更新里程计坐标/角度 + 执行闭环控制 */
void Timer4_10ms_Callback(void)
{
    Odom_Update(0.01f);
    Control_10ms_Loop();
}

static void delay_ms(volatile uint32_t ms)
{
    while (ms--) {
        volatile uint32_t i = 7200;
        while (i--) {}
    }
}

int main(void)
{
    uint8_t bt_tick = 0;

    /* 1. 初始化各外设模块 */
    OLED_Init();
    Motor_Init();
    Encoder_Init();
    Control_Init();
    BT_Init(9600);

    /* 2. 上电静止 1 秒校准 MPU6050 零漂 */
    OLED_ShowString(1, 1, "Calibrating...");
    MPU6050_Init();
    MPU6050_Calibrate();

    /* 3. 清零起点 (0, 0) 并启动 10ms 控制心跳 */
    Odom_Reset();
    Timer4_Init_10ms();

    /* 默认参数: 题目1, 场地 AB=150cm, BC=150cm */
    g_car_cfg.task_mode = 1;
    g_car_cfg.angle_add = 0.0f;
    BT_SendString("Car Ready! Map 150x150, MinAng=45.0 deg\r\n");

    OLED_Clear();
    OLED_ShowString(1, 1, "M:  St:  Run:");
    OLED_ShowString(2, 1, "X(cm):");
    OLED_ShowString(3, 1, "Y(cm):");
    OLED_ShowString(4, 1, "Yaw  :");

    while (1)
    {
        /* 1. 处理蓝牙无线指令 */
        BT_Process();

        /* 2. 刷新 OLED 状态显示 */
        OLED_ShowNum(1, 3,  g_car_cfg.task_mode, 1);
        OLED_ShowNum(1, 8,  Control_GetStep(), 1);
        OLED_ShowNum(1, 14, Control_IsRunning(), 1);
        OLED_ShowSignedNum(2, 7, (int32_t)Odom_GetX(), 4);
        OLED_ShowSignedNum(3, 7, (int32_t)Odom_GetY(), 4);
        OLED_ShowSignedNum(4, 7, (int32_t)Odom_GetYaw(), 3);

        /* 3. 自动调参或地图测量有更新时, 立即通知上位机同步数值 */
        if (Control_TakeAutoTuneFlag())
        {
            printf("AutoTune Kp=%.2f Kd=%.2f\r\n", Control_GetGrayKp(), Control_GetGrayKd());
        }
        if (Control_TakeMapUpdateFlag())
        {
            printf("MapSize AB=%.1f BC=%.1f MinAng=%.2f\r\n",
                   g_car_cfg.dist_AB, g_car_cfg.dist_BC, Control_GetMinAngle());
        }
        if (Control_TakeGyroTuneFlag())
        {
            printf("AutoGyro Scale=%.2f\r\n", MPU6050_GetGyroScale());
        }

        /* 4. 运行时每 100ms 回传一次坐标与角度到电脑蓝牙控制台 (轨迹更圆滑) */
        bt_tick++;
        if (bt_tick >= 2)
        {
            bt_tick = 0;
            if (Control_IsRunning())
            {
                printf("M%d S%d X=%.1f Y=%.1f Yaw=%.1f AB=%.1f BC=%.1f\r\n",
                       g_car_cfg.task_mode, Control_GetStep(),
                       Odom_GetX(), Odom_GetY(), Odom_GetYaw(),
                       g_car_cfg.dist_AB, g_car_cfg.dist_BC);
            }
        }

        delay_ms(50);
    }
}
