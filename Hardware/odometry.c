#include "odometry.h"
#include "encoder.h"
#include "mpu6050.h"
#include <math.h>

#define DEG_TO_RAD  0.0174532925f
#define RAD_TO_DEG  57.295779513f

static volatile float odom_x = 0.0f;
static volatile float odom_y = 0.0f;
static volatile float odom_dist = 0.0f;
static volatile float odom_yaw = 0.0f;
static volatile int16_t odom_speed_l = 0;
static volatile int16_t odom_speed_r = 0;

void Odom_Reset(void)
{
    /* 先读一次清掉历史残留脉冲 */
    Encoder_GetLeft();
    Encoder_GetRight();
    MPU6050_ResetYaw();

    odom_x = 0.0f;
    odom_y = 0.0f;
    odom_dist = 0.0f;
    odom_yaw = 0.0f;
    odom_speed_l = 0;
    odom_speed_r = 0;
}

void Odom_Update(float dt)
{
    int16_t pl = Encoder_GetLeft()  * ODOM_LEFT_SIGN;
    int16_t pr = Encoder_GetRight() * ODOM_RIGHT_SIGN;

    odom_speed_l = pl;
    odom_speed_r = pr;

    /* 1. 计算这 dt 时间内的中心前进距离 (cm) */
    float ds_cm = ((float)(pl + pr) * 0.5f) / ODOM_PULSES_PER_CM;

    /* 2. 更新陀螺仪偏航角 (度 -> 弧度) */
    float yaw_deg = MPU6050_UpdateYaw(dt);
    float yaw_rad = yaw_deg * DEG_TO_RAD;

    /* 3. 航位推算积分: 把这一小步投影到 X, Y 坐标轴 */
    odom_x    += ds_cm * cosf(yaw_rad);
    odom_y    += ds_cm * sinf(yaw_rad);
    odom_dist += fabsf(ds_cm);
    odom_yaw   = yaw_deg;
}

float Odom_GetX(void)         { return odom_x; }
float Odom_GetY(void)         { return odom_y; }
int16_t Odom_GetSpeedL(void)  { return odom_speed_l; }
int16_t Odom_GetSpeedR(void)  { return odom_speed_r; }
float Odom_GetYaw(void)       { return odom_yaw; }
float Odom_GetTotalDist(void) { return odom_dist; }

float Odom_GetLineDist(void)
{
    return sqrtf(odom_x * odom_x + odom_y * odom_y);
}

float Odom_GetChordAngle(void)
{
    return atan2f(odom_y, odom_x) * RAD_TO_DEG;
}
