#include "MPU6050.h"
#include "Delay.h"

/*
 * MPU6050 软件 I2C (江协科技风格):
 *   SCL = PB8, SDA = PB9, 接 3.3V (不要接 5V!)
 * 只读陀螺仪 Z 轴用于航向积分。量程默认 +-250dps, 灵敏度 131 LSB/(deg/s)。
 */

#define MPU6050_ADDR   0xD0          /* 7位地址0x68 << 1, AD0接地 */
#define REG_WHO_AM_I   0x75
#define REG_PWR_MGMT1  0x6B
#define REG_GYRO_Z     0x47          /* GYRO_ZOUT_H */
#define REG_SMPLRT_DIV 0x19
#define REG_CONFIG     0x1A
#define REG_GYRO_CFG   0x1B
#define REG_ACCEL_CFG  0x1C

#define SCL_H  GPIO_SetBits(GPIOB, GPIO_Pin_8)
#define SCL_L  GPIO_ResetBits(GPIOB, GPIO_Pin_8)
#define SDA_H  GPIO_SetBits(GPIOB, GPIO_Pin_9)
#define SDA_L  GPIO_ResetBits(GPIOB, GPIO_Pin_9)
#define SDA_READ GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_9)

static float gyroZBias = 0.0f;

static void SoftI2C_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;   /* 开漏, 空闲被上拉成高 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
    SCL_H; SDA_H;
}

static void I2C_Start(void)  { SDA_H; SCL_H; SDA_L; SCL_L; }
static void I2C_Stop(void)   { SDA_L; SCL_H; SDA_H; }

static void I2C_WriteBit(uint8_t bit)
{
    if (bit) SDA_H; else SDA_L;
    SCL_H; SCL_L;
}

static uint8_t I2C_ReadBit(void)
{
    uint8_t bit;
    SDA_H;              /* 释放总线, 由从机驱动 */
    SCL_H;
    bit = SDA_READ;
    SCL_L;
    return bit;
}

static void I2C_WriteByte(uint8_t byte)
{
    uint8_t i;
    for (i = 0; i < 8; i++) I2C_WriteBit(byte & (0x80 >> i));
    (void)I2C_ReadBit();    /* 读 ACK, 不判 */
}

static uint8_t I2C_ReadByte(uint8_t ack)
{
    uint8_t i, byte = 0;
    for (i = 0; i < 8; i++) {
        byte <<= 1;
        if (I2C_ReadBit()) byte |= 1;
    }
    I2C_WriteBit(ack ? 0 : 1);   /* ACK=0 应答, NACK=1 结束 */
    return byte;
}

static void WriteReg(uint8_t reg, uint8_t data)
{
    I2C_Start();
    I2C_WriteByte(MPU6050_ADDR);        /* 写 */
    I2C_WriteByte(reg);
    I2C_WriteByte(data);
    I2C_Stop();
}

static uint8_t ReadReg(uint8_t reg)
{
    uint8_t data;
    I2C_Start();
    I2C_WriteByte(MPU6050_ADDR);        /* 写, 指定寄存器 */
    I2C_WriteByte(reg);
    I2C_Start();
    I2C_WriteByte(MPU6050_ADDR | 0x01); /* 读 */
    data = I2C_ReadByte(0);             /* NACK 结束 */
    I2C_Stop();
    return data;
}

static int16_t ReadReg16(uint8_t regH)
{
    uint8_t hi, lo;
    I2C_Start();
    I2C_WriteByte(MPU6050_ADDR);
    I2C_WriteByte(regH);
    I2C_Start();
    I2C_WriteByte(MPU6050_ADDR | 0x01);
    hi = I2C_ReadByte(1);   /* ACK, 继续读 */
    lo = I2C_ReadByte(0);   /* NACK, 结束 */
    I2C_Stop();
    return (int16_t)((hi << 8) | lo);
}

uint8_t MPU6050_Init(void)
{
    SoftI2C_Init();
    Delay_ms(50);
    if (ReadReg(REG_WHO_AM_I) != 0x68) return 1;   /* 没找到器件 */
    WriteReg(REG_PWR_MGMT1, 0x01);     /* 解除睡眠, 时钟源 X 轴陀螺 PLL */
    WriteReg(REG_SMPLRT_DIV, 0x09);    /* 采样分频 -> 100Hz 输出 */
    WriteReg(REG_CONFIG,    0x03);     /* DLPF ~44Hz */
    WriteReg(REG_GYRO_CFG,  0x00);     /* +-250dps */
    WriteReg(REG_ACCEL_CFG, 0x00);     /* +-2g (备用) */
    return 0;
}

static float RawGyroZ(void)
{
    return (float)ReadReg16(REG_GYRO_Z) / 131.0f;   /* deg/s */
}

void MPU6050_Calibrate(void)
{
    uint16_t i;
    float sum = 0;
    const uint16_t N = 200;
    for (i = 0; i < N; i++) {
        sum += RawGyroZ();
        Delay_ms(10);
    }
    gyroZBias = sum / N;
}

float MPU6050_GetGyroZ(void)
{
    return RawGyroZ() - gyroZBias;
}
