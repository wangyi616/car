#include "mpu6050.h"
#include <math.h>

/* 引脚宏定义: PB6 -> SCL, PB7 -> SDA */
#define MPU_W_SCL(x)  GPIO_WriteBit(GPIOB, GPIO_Pin_6, (BitAction)(x))
#define MPU_W_SDA(x)  GPIO_WriteBit(GPIOB, GPIO_Pin_7, (BitAction)(x))
#define MPU_R_SDA()   GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_7)

/* MPU6050 寄存器地址 (7位从机地址 0x68, 写地址 0xD0, 读地址 0xD1) */
#define MPU_ADDR        0xD0
#define MPU_SMPLRT_DIV  0x19
#define MPU_CONFIG      0x1A
#define MPU_GYRO_CONFIG 0x1B
#define MPU_ACCEL_CONFIG 0x1C
#define MPU_GYRO_ZOUT_H 0x47
#define MPU_PWR_MGMT_1  0x6B
#define MPU_WHO_AM_I    0x75

static float gz_bias = 0.0f;          /* 静止零偏 */
static float yaw_angle = 0.0f;        /* 归一化偏航角 [-180, +180] (度) */
static float total_yaw_angle = 0.0f;  /* 连续累计偏航角 (不回绕, 用于整圈 360 度自校准) */
static float gyro_lsb_per_dps = 15.98f; /* 陀螺仪灵敏度系数 (可自动微调) */

static void MPU_I2C_Delay(void)
{
    volatile uint8_t i = 10;
    while (i--);
}

static void MPU_I2C_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* 开漏输出 (Out_OD): 读数据时释放 SDA, 让 MPU6050 可以把 SDA 拉低回传数据 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_OD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    MPU_W_SCL(1);
    MPU_W_SDA(1);
}

static void MPU_I2C_Start(void)
{
    MPU_W_SDA(1);
    MPU_W_SCL(1);
    MPU_I2C_Delay();
    MPU_W_SDA(0);
    MPU_I2C_Delay();
    MPU_W_SCL(0);
}

static void MPU_I2C_Stop(void)
{
    MPU_W_SDA(0);
    MPU_I2C_Delay();
    MPU_W_SCL(1);
    MPU_I2C_Delay();
    MPU_W_SDA(1);
    MPU_I2C_Delay();
}

static void MPU_I2C_SendByte(uint8_t Byte)
{
    uint8_t i;
    for (i = 0; i < 8; i++)
    {
        MPU_W_SDA((Byte & (0x80 >> i)) ? 1 : 0);
        MPU_I2C_Delay();
        MPU_W_SCL(1);
        MPU_I2C_Delay();
        MPU_W_SCL(0);
    }
}

static uint8_t MPU_I2C_ReceiveByte(void)
{
    uint8_t i, Byte = 0x00;
    MPU_W_SDA(1);  /* 主机释放 SDA 控制权, 准备读取从机输出 */
    for (i = 0; i < 8; i++)
    {
        MPU_I2C_Delay();
        MPU_W_SCL(1);
        MPU_I2C_Delay();
        if (MPU_R_SDA() == 1)
        {
            Byte |= (0x80 >> i);
        }
        MPU_W_SCL(0);
    }
    return Byte;
}

static void MPU_I2C_SendAck(uint8_t AckBit)
{
    MPU_W_SDA(AckBit);
    MPU_I2C_Delay();
    MPU_W_SCL(1);
    MPU_I2C_Delay();
    MPU_W_SCL(0);
}

static uint8_t MPU_I2C_ReceiveAck(void)
{
    uint8_t AckBit;
    MPU_W_SDA(1);
    MPU_I2C_Delay();
    MPU_W_SCL(1);
    MPU_I2C_Delay();
    AckBit = MPU_R_SDA();
    MPU_W_SCL(0);
    return AckBit;
}

static void MPU6050_WriteReg(uint8_t RegAddress, uint8_t Data)
{
    MPU_I2C_Start();
    MPU_I2C_SendByte(MPU_ADDR);
    MPU_I2C_ReceiveAck();
    MPU_I2C_SendByte(RegAddress);
    MPU_I2C_ReceiveAck();
    MPU_I2C_SendByte(Data);
    MPU_I2C_ReceiveAck();
    MPU_I2C_Stop();
}

static uint8_t MPU6050_ReadReg(uint8_t RegAddress)
{
    uint8_t Data;
    MPU_I2C_Start();
    MPU_I2C_SendByte(MPU_ADDR);
    MPU_I2C_ReceiveAck();
    MPU_I2C_SendByte(RegAddress);
    MPU_I2C_ReceiveAck();

    /* 重复起始信号, 切换为读模式 */
    MPU_I2C_Start();
    MPU_I2C_SendByte(MPU_ADDR | 0x01);
    MPU_I2C_ReceiveAck();
    Data = MPU_I2C_ReceiveByte();
    MPU_I2C_SendAck(1);  /* 只读 1 字节, 回传 NACK 结束 */
    MPU_I2C_Stop();

    return Data;
}

void MPU6050_Init(void)
{
    MPU_I2C_Init();

    MPU6050_WriteReg(MPU_PWR_MGMT_1,   0x01); /* 解除休眠, 选 X 轴陀螺仪时钟 */
    MPU6050_WriteReg(MPU_SMPLRT_DIV,   0x04); /* 采样率分频 -> 200Hz */
    MPU6050_WriteReg(MPU_CONFIG,       0x03); /* 数字低通滤波 42Hz (抗电机震动) */
    MPU6050_WriteReg(MPU_GYRO_CONFIG,  0x18); /* 陀螺仪量程 +-2000 deg/s (16.4 LSB/(deg/s)) */
    MPU6050_WriteReg(MPU_ACCEL_CONFIG, 0x00); /* 加速度计 +-2g */
}

uint8_t MPU6050_GetID(void)
{
    return MPU6050_ReadReg(MPU_WHO_AM_I);
}

int16_t MPU6050_GetGyroZ_Raw(void)
{
    uint8_t DataH = MPU6050_ReadReg(MPU_GYRO_ZOUT_H);
    uint8_t DataL = MPU6050_ReadReg(MPU_GYRO_ZOUT_H + 1);
    return (int16_t)((DataH << 8) | DataL);
}

void MPU6050_Calibrate(void)
{
    int32_t sum = 0;
    uint16_t i;
    volatile uint32_t d;

    for (i = 0; i < 200; i++)
    {
        sum += MPU6050_GetGyroZ_Raw();
        for (d = 0; d < 20000; d++); /* 间隔约 3~5ms 采一次 */
    }
    gz_bias = (float)sum / 200.0f;
    yaw_angle = 0.0f;
    total_yaw_angle = 0.0f;
}

float MPU6050_GetGyroZ_DPS(void)
{
    /* 使用可自动校准的比例系数 gyro_lsb_per_dps */
    float gz = ((float)MPU6050_GetGyroZ_Raw() - gz_bias) / gyro_lsb_per_dps;

    /* 死区滤波: 静止时小于 0.35 度/秒 的噪声直接滤掉, 抑制零漂 */
    if (fabsf(gz) < 0.35f)
    {
        gz = 0.0f;
    }
    return gz;
}

float MPU6050_UpdateYaw(float dt)
{
    float gz = MPU6050_GetGyroZ_DPS();
    float d_yaw = gz * dt;
    yaw_angle += d_yaw;
    total_yaw_angle += d_yaw;

    /* 归一化到 [-180, +180] 度 */
    if (yaw_angle > 180.0f)       yaw_angle -= 360.0f;
    else if (yaw_angle < -180.0f) yaw_angle += 360.0f;

    return yaw_angle;
}

float MPU6050_GetYaw(void)
{
    return yaw_angle;
}

float MPU6050_GetTotalYaw(void)
{
    return total_yaw_angle;
}

void MPU6050_ResetYaw(void)
{
    yaw_angle = 0.0f;
    total_yaw_angle = 0.0f;
}

float MPU6050_GetGyroScale(void)
{
    return gyro_lsb_per_dps;
}

void MPU6050_SetGyroScale(float scale)
{
    if (scale >= 14.0f && scale <= 18.0f)
    {
        gyro_lsb_per_dps = scale;
    }
}

float MPU6050_GetBias(void)
{
    return gz_bias;
}

void MPU6050_SetBias(float bias)
{
    gz_bias = bias;
}
