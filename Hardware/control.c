#include "control.h"
#include "motor.h"
#include "mpu6050.h"
#include "odometry.h"
#include <math.h>

#define RAD_TO_DEG  57.295779513f

/* 默认参数配置 (当前场地实测: AB=150cm, BC=150cm) */
CarConfig_t g_car_cfg = {
    150.0f,  /* dist_AB (cm) */
    150.0f,  /* dist_BC (cm) */
    0.0f,    /* angle_add (度, 在最小旋转角45度基础上改大的增量) */
    1,       /* task_mode: 默认题目1 */
    4        /* circle_num */
};

/* PID 参数 (参考初值, 下地后按实际情况微调) */
static float kp_spd = 140.0f, ki_spd = 18.0f;          /* 左右轮速度环 PI */
static float kp_yaw = 0.65f,  kd_yaw = 0.08f;          /* 陀螺仪航向环 PD */
static float kp_gray = 6.5f,  kd_gray = 2.0f;          /* 5 路灰度循迹 PD */

static float base_speed_fast = 28.0f;                  /* 正常直行目标速度 (脉冲/10ms, 约38cm/s) */
static float base_speed_slow = 18.0f;                  /* 弯道/接近目标减速速度 */

/* 内部状态变量 */
static volatile uint8_t is_running = 0;
static volatile uint8_t fsm_step = 0;
static volatile uint8_t loop_cnt = 0;
static float seg_start_dist = 0.0f;
static float target_yaw = 0.0f;

static float err_i_L = 0.0f, err_i_R = 0.0f;
static float last_gray_err = 0.0f;

/* Mode 5 在线自动调参 & 跑圈测地图变量 */
static uint16_t tune_tick = 0;
static uint16_t tune_cross_cnt = 0;
static uint16_t tune_edge_cnt = 0;
static float    tune_prev_sign_err = 0.0f;
static volatile uint8_t auto_tune_updated = 0;

static float    auto_yaw_dir = 0.0f;
static float    arc_start_yaw = 0.0f;
static volatile uint8_t map_updated = 0;
static volatile uint8_t gyro_tune_updated = 0;
static uint8_t  gray_lost_cnt = 0;
static uint8_t  gray_hit_cnt = 0;

/* 过 A/B/C/D 点短暂停顿 0.35s + 闪灯 + 无损更新零偏 */
static uint8_t  vertex_pause_cnt = 0;
static int32_t  vertex_bias_sum = 0;
static uint8_t  vertex_bias_samples = 0;

float Control_GetMinAngle(void)
{
    if (g_car_cfg.dist_AB < 1.0f) return 38.66f;
    return atan2f(g_car_cfg.dist_BC, g_car_cfg.dist_AB) * RAD_TO_DEG;
}

/* 角度过零归一化到 [-180, +180] */
static float WrapAngle180(float deg)
{
    while (deg > 180.0f)  deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}

/* 读取 5 路灰度 (黑线=1, 白区=0) */
static void Gray_Read(uint8_t s[5])
{
    s[0] = GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_2);
    s[1] = GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_3);
    s[2] = GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_4);
    s[3] = GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_5);
    s[4] = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_0);
}

static uint8_t Gray_AnyLine(void)
{
    uint8_t s[5];
    Gray_Read(s);
    return (s[0] || s[1] || s[2] || s[3] || s[4]);
}

/* 5 路灰度加权误差 (-2 ~ +2) */
static float Gray_GetError(void)
{
    uint8_t s[5];
    const float weight[5] = { -2.0f, -1.0f, 0.0f, 1.0f, 2.0f };
    float sum = 0.0f;
    uint8_t cnt = 0, i;

    Gray_Read(s);
    for (i = 0; i < 5; i++)
    {
        if (s[i]) {
            sum += weight[i];
            cnt++;
        }
    }
    if (cnt == 0) return last_gray_err; /* 短暂丢线保持上次误差 */
    return sum / (float)cnt;
}

/* 左右轮速度 PI 闭环输出 */
static void Speed_PID_Output(float target_L, float target_R)
{
    float err_L = target_L - (float)Odom_GetSpeedL();
    float err_R = target_R - (float)Odom_GetSpeedR();
    float pwm_L, pwm_R;

    err_i_L += err_L;
    err_i_R += err_R;

    /* 积分限幅防飞车 */
    if (err_i_L > 250.0f)  err_i_L = 250.0f;
    if (err_i_L < -250.0f) err_i_L = -250.0f;
    if (err_i_R > 250.0f)  err_i_R = 250.0f;
    if (err_i_R < -250.0f) err_i_R = -250.0f;

    pwm_L = kp_spd * err_L + ki_spd * err_i_L;
    pwm_R = kp_spd * err_R + ki_spd * err_i_R;

    Motor_SetPWM((int16_t)pwm_L, (int16_t)pwm_R);
}

/* 陀螺仪直线/定角闭环 */
static void Drive_Straight_Yaw(float spd, float yaw_ref)
{
    float err = WrapAngle180(yaw_ref - Odom_GetYaw());
    float gz  = MPU6050_GetGyroZ_DPS();
    float turn = (kp_yaw * err - kd_yaw * gz) * YAW_TURN_SIGN;

    Speed_PID_Output(spd - turn, spd + turn);
}

/* 5 路灰度圆弧循迹 */
static void Drive_Gray_Track(float spd)
{
    float err = Gray_GetError();
    float turn = (kp_gray * err + kd_gray * (err - last_gray_err)) * GRAY_TURN_SIGN;
    last_gray_err = err;

    Speed_PID_Output(spd - turn, spd + turn);
}

void Control_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOC, ENABLE);

    /* PC13 板载 LED (到达 A/B/C/D 点闪烁提示) */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_13;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOC, &GPIO_InitStructure);
    GPIO_SetBits(GPIOC, GPIO_Pin_13);

    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_0;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    is_running = 0;
    fsm_step = 0;
}

void Control_Start(void)
{
    /* 发车前静止重校零偏 (暂停 TIM4 避免软件 I2C 冲突) */
    TIM_Cmd(TIM4, DISABLE);
    MPU6050_Calibrate();
    Odom_Reset();
    TIM_Cmd(TIM4, ENABLE);

    err_i_L = 0.0f;
    err_i_R = 0.0f;
    last_gray_err = 0.0f;
    seg_start_dist = 0.0f;
    target_yaw = 0.0f;
    loop_cnt = 0;
    tune_tick = 0;
    tune_cross_cnt = 0;
    tune_edge_cnt = 0;
    tune_prev_sign_err = 0.0f;
    arc_start_yaw = 0.0f;
    gray_lost_cnt = 0;
    gray_hit_cnt = 0;
    vertex_pause_cnt = 0;
    vertex_bias_sum = 0;
    vertex_bias_samples = 0;
    fsm_step = 1;
    is_running = 1;
}

void Control_Stop(void)
{
    is_running = 0;
    fsm_step = 0;
    Motor_Stop();
}

uint8_t Control_IsRunning(void) { return is_running; }
uint8_t Control_GetStep(void)   { return fsm_step; }

void Control_SetGrayPID(float kp, float kd) { kp_gray = kp; kd_gray = kd; }
float Control_GetGrayKp(void) { return kp_gray; }
float Control_GetGrayKd(void) { return kd_gray; }
void Control_SetSpeed(float fast_spd, float slow_spd) { base_speed_fast = fast_spd; base_speed_slow = slow_spd; }

uint8_t Control_TakeAutoTuneFlag(void)
{
    if (auto_tune_updated) {
        auto_tune_updated = 0;
        return 1;
    }
    return 0;
}

uint8_t Control_TakeMapUpdateFlag(void)
{
    if (map_updated) {
        map_updated = 0;
        return 1;
    }
    return 0;
}

uint8_t Control_TakeGyroTuneFlag(void)
{
    if (gyro_tune_updated) {
        gyro_tune_updated = 0;
        return 1;
    }
    return 0;
}

void Control_10ms_Loop(void)
{
    float seg_dist, total_diag_angle;
    float min_straight_guard = g_car_cfg.dist_AB * 0.5f;

    if (!is_running)
    {
        Motor_Stop();
        return;
    }

    /* 若处于 A/B/C/D 顶点短暂停顿状态 (350ms): 刹停 + 亮灯 + 静止更新陀螺仪零偏 */
    if (vertex_pause_cnt > 0)
    {
        Motor_Stop();
        GPIO_ResetBits(GPIOC, GPIO_Pin_13); /* 点亮 PC13 提示到达顶点 */
        if (vertex_pause_cnt <= 25)         /* 前 100ms 等车身彻底停稳, 后 250ms 采样零偏 */
        {
            vertex_bias_sum += MPU6050_GetGyroZ_Raw();
            vertex_bias_samples++;
        }
        vertex_pause_cnt--;
        if (vertex_pause_cnt == 0)
        {
            if (vertex_bias_samples > 0)
            {
                float new_bias = (float)vertex_bias_sum / (float)vertex_bias_samples;
                MPU6050_SetBias(0.5f * MPU6050_GetBias() + 0.5f * new_bias);
            }
            GPIO_SetBits(GPIOC, GPIO_Pin_13); /* 熄灭 LED */
            err_i_L = 0.0f;
            err_i_R = 0.0f;
            seg_start_dist = Odom_GetTotalDist();
            arc_start_yaw = Odom_GetYaw();
        }
        return;
    }

    seg_dist = Odom_GetTotalDist() - seg_start_dist;

    /* 实时防抖计数: 连续白区(出弧) / 连续压线(入弧停线) */
    if (Gray_AnyLine())
    {
        gray_lost_cnt = 0;
        if (gray_hit_cnt < 20) gray_hit_cnt++;
    }
    else
    {
        gray_hit_cnt = 0;
        if (gray_lost_cnt < 20) gray_lost_cnt++;
    }

    switch (g_car_cfg.task_mode)
    {
        /* 题目 1: A -> B 直线行驶, 压到 B 点黑线后稳稳停在线上 */
        case 1:
        {
            if (fsm_step == 1)
            {
                float spd = (seg_dist > g_car_cfg.dist_AB - 18.0f) ? base_speed_slow : base_speed_fast;
                Drive_Straight_Yaw(spd, 0.0f);
                if ((seg_dist > min_straight_guard && gray_hit_cnt >= 2) || seg_dist >= g_car_cfg.dist_AB + 8.0f)
                {
                    seg_start_dist = Odom_GetTotalDist();
                    fsm_step = 2; /* 压线后微冲 1.5cm 确保车身稳稳停在线上 */
                }
            }
            else
            {
                Drive_Straight_Yaw(base_speed_slow, 0.0f);
                if (seg_dist >= 1.5f) Control_Stop();
            }
            break;
        }

        /* 题目 2: 单圈循环 (A->B直行 -> B->C弧 -> C->D直行 -> D->A弧停在线上) */
        case 2:
        {
            if (fsm_step == 1 || fsm_step == 3) /* 直行段 */
            {
                float spd = (seg_dist > g_car_cfg.dist_AB - 18.0f) ? base_speed_slow : base_speed_fast;
                target_yaw = (fsm_step == 1) ? 0.0f : 180.0f;
                Drive_Straight_Yaw(spd, target_yaw);
                if (seg_dist > min_straight_guard && gray_hit_cnt >= 2)
                {
                    seg_start_dist = Odom_GetTotalDist();
                    arc_start_yaw = Odom_GetYaw();
                    gray_lost_cnt = 0;
                    vertex_pause_cnt = 35;
                    vertex_bias_sum = 0;
                    vertex_bias_samples = 0;
                    fsm_step++;
                }
            }
            else if (fsm_step == 2 || fsm_step == 4) /* 半圆弧段 */
            {
                Drive_Gray_Track(base_speed_slow);
                if (fabsf(WrapAngle180(Odom_GetYaw() - arc_start_yaw)) >= 140.0f && gray_lost_cnt >= 4)
                {
                    if (fsm_step == 4)
                    {
                        Control_Stop(); /* 回到 A 点出弧瞬间停在 A 点线上 */
                    }
                    else
                    {
                        seg_start_dist = Odom_GetTotalDist();
                        gray_hit_cnt = 0;
                        vertex_pause_cnt = 35;
                        vertex_bias_sum = 0;
                        vertex_bias_samples = 0;
                        fsm_step++;
                    }
                }
            }
            break;
        }

        /* 题目 3 / 4: 官方原题 8 字路径 A->C(斜穿) -> C->B(右弧) -> B->D(斜穿) -> D->A(左弧停线) */
        case 3:
        case 4:
        {
            float diag_len = sqrtf(g_car_cfg.dist_AB * g_car_cfg.dist_AB + g_car_cfg.dist_BC * g_car_cfg.dist_BC);
            total_diag_angle = Control_GetMinAngle() + g_car_cfg.angle_add;

            if (fsm_step == 1 || fsm_step == 3) /* 斜穿盲区: Step1(A->C右下), Step3(B->D左下) */
            {
                float spd = (seg_dist > diag_len - 20.0f) ? base_speed_slow : base_speed_fast;

                if (fsm_step == 1)
                    target_yaw = WrapAngle180(-total_diag_angle);
                else
                    target_yaw = WrapAngle180(-(180.0f - total_diag_angle));

                Drive_Straight_Yaw(spd, target_yaw);
                if (seg_dist > diag_len * 0.5f && gray_hit_cnt >= 2)
                {
                    seg_start_dist = Odom_GetTotalDist();
                    arc_start_yaw = Odom_GetYaw();
                    gray_lost_cnt = 0;
                    vertex_pause_cnt = 35;
                    vertex_bias_sum = 0;
                    vertex_bias_samples = 0;
                    fsm_step++;
                }
            }
            else if (fsm_step == 2 || fsm_step == 4) /* 沿半圆弧循迹: Step2(C->B右弧), Step4(D->A左弧) */
            {
                Drive_Gray_Track(base_speed_slow);
                if (fabsf(WrapAngle180(Odom_GetYaw() - arc_start_yaw)) >= 140.0f && gray_lost_cnt >= 4)
                {
                    if (fsm_step == 4)
                    {
                        loop_cnt++;
                        if ((g_car_cfg.task_mode == 3 && loop_cnt >= 1) ||
                            (g_car_cfg.task_mode == 4 && loop_cnt >= g_car_cfg.circle_num))
                        {
                            Control_Stop(); /* 回到 A 点出弧瞬间停在 A 点线上 */
                            break;
                        }
                        fsm_step = 1;
                    }
                    else
                    {
                        fsm_step++;
                    }
                    seg_start_dist = Odom_GetTotalDist();
                    gray_hit_cnt = 0;
                    vertex_pause_cnt = 35;
                    vertex_bias_sum = 0;
                    vertex_bias_samples = 0;
                }
            }
            break;
        }

        /* 模式 5: 双半圆弧连续跑圈 (自动调PID + 自动测AB/BC) */
        case 5:
        case 6:
        {
            if (fsm_step == 1 || fsm_step == 3) /* 走黑线半圆弧 + 在线调PID */
            {
                float err_now = Gray_GetError();
                Drive_Gray_Track(base_speed_slow);

                if ((err_now > 0.4f && tune_prev_sign_err < -0.4f) ||
                    (err_now < -0.4f && tune_prev_sign_err > 0.4f))
                {
                    tune_cross_cnt++;
                    tune_prev_sign_err = err_now;
                }
                else if (fabsf(err_now) > 0.4f && tune_prev_sign_err == 0.0f)
                {
                    tune_prev_sign_err = err_now;
                }
                if (fabsf(err_now) >= 1.5f) tune_edge_cnt++;

                tune_tick++;
                if (tune_tick >= 100)
                {
                    if (tune_cross_cnt >= 4)
                    {
                        if (kd_gray < 10.0f) kd_gray += 0.3f;
                        else if (kp_gray > 3.5f) kp_gray -= 0.3f;
                        auto_tune_updated = 1;
                    }
                    else if (tune_edge_cnt >= 20)
                    {
                        if (kp_gray < 16.0f) kp_gray += 0.4f;
                        auto_tune_updated = 1;
                    }
                    tune_tick = 0;
                    tune_cross_cnt = 0;
                    tune_edge_cnt = 0;
                }

                /* 出弧瞬间 (转过至少 140 度且连续 40ms 全白, 自适应任意尺寸新地图) */
                if (fabsf(WrapAngle180(Odom_GetYaw() - arc_start_yaw)) >= 140.0f && gray_lost_cnt >= 4)
                {
                    if (fsm_step == 1)
                    {
                        float chord_ang = Odom_GetChordAngle();
                        float yaw_now = Odom_GetYaw();
                        float cand1 = WrapAngle180(chord_ang + 90.0f);
                        float cand2 = WrapAngle180(chord_ang - 90.0f);
                        g_car_cfg.dist_BC = Odom_GetLineDist();
                        auto_yaw_dir = (fabsf(WrapAngle180(cand1 - yaw_now)) < fabsf(WrapAngle180(cand2 - yaw_now))) ? cand1 : cand2;
                    }
                    else
                    {
                        auto_yaw_dir = WrapAngle180(auto_yaw_dir + 180.0f);
                    }
                    seg_start_dist = Odom_GetTotalDist();
                    gray_hit_cnt = 0;
                    fsm_step++;
                }
            }
            else if (fsm_step == 2 || fsm_step == 4) /* 空白直道盲跑 */
            {
                Drive_Straight_Yaw(base_speed_slow, auto_yaw_dir);
                if (seg_dist > 25.0f && gray_hit_cnt >= 2)
                {
                    if (fsm_step == 2)
                    {
                        g_car_cfg.dist_AB = seg_dist;
                        map_updated = 1;
                    }
                    if (fsm_step == 4)
                    {
                        Odom_Reset();
                        seg_start_dist = 0.0f;
                        arc_start_yaw = 0.0f;
                        fsm_step = 1;
                    }
                    else
                    {
                        seg_start_dist = Odom_GetTotalDist();
                        arc_start_yaw = Odom_GetYaw();
                        fsm_step++;
                    }
                    gray_lost_cnt = 0;
                }
            }
            break;
        }

        default:
            Control_Stop();
            break;
    }
}
