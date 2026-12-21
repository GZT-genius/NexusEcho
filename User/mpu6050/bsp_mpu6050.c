#include "bsp_mpu6050.h"
#include "stm32f10x.h"
#include "FreeRTOS.h"
#include "task.h"

/* MPU6050 寄存器 */
#define REG_SMPLRT_DIV    0x19U
#define REG_CONFIG        0x1AU
#define REG_GYRO_CONFIG   0x1BU
#define REG_ACCEL_CONFIG  0x1CU
#define REG_ACCEL_XOUT_H  0x3BU
#define REG_INT_PIN_CFG   0x37U
#define REG_INT_ENABLE    0x38U
#define REG_PWR_MGMT_1    0x6BU
#define REG_WHO_AM_I      0x75U

/* 宏别名，便于按需修改引脚 */
#define MPU_SCL_PORT      MPU6050_I2C_PORT
#define MPU_SDA_PORT      MPU6050_I2C_PORT
#define MPU_SCL_PIN       MPU6050_SCL_PIN
#define MPU_SDA_PIN       MPU6050_SDA_PIN

#define SCL_HIGH()        GPIO_SetBits(MPU_SCL_PORT, MPU_SCL_PIN)
#define SCL_LOW()         GPIO_ResetBits(MPU_SCL_PORT, MPU_SCL_PIN)
#define SDA_HIGH()        GPIO_SetBits(MPU_SDA_PORT, MPU_SDA_PIN)
#define SDA_LOW()         GPIO_ResetBits(MPU_SDA_PORT, MPU_SDA_PIN)
#define SDA_READ()        GPIO_ReadInputDataBit(MPU_SDA_PORT, MPU_SDA_PIN)

/* 简单的软件 I2C 延时：约几个 us，适配 100~200kHz */
static void MPU_I2C_Delay(void)
{
    volatile uint8_t i;
    for (i = 0U; i < 40U; i++)
    {
        __NOP();
    }
}

static void MPU_I2C_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(MPU6050_I2C_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = MPU_SCL_PIN | MPU_SDA_PIN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_OD;   /* 开漏，依赖总线上拉 */
    GPIO_Init(MPU6050_I2C_PORT, &GPIO_InitStructure);

    SCL_HIGH();
    SDA_HIGH();
}

/* INT 引脚：PB6 上拉输入 + EXTI6 下降沿中断（MPU6050 开漏低有效，数据就绪拉低 50us） */
void MPU6050_INT_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    EXTI_InitTypeDef EXTI_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(MPU6050_INT_CLK | RCC_APB2Periph_AFIO, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = MPU6050_INT_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MPU6050_INT_PORT, &GPIO_InitStructure);

    GPIO_EXTILineConfig(MPU6050_INT_EXTI_PORT, MPU6050_INT_EXTI_PIN);

    EXTI_InitStructure.EXTI_Line    = MPU6050_INT_EXTI_LINE;
    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_Init(&EXTI_InitStructure);

    /* 抢占优先级 6：必须 >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY(5) */
    NVIC_InitStructure.NVIC_IRQChannel                   = MPU6050_INT_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 6;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    EXTI_ClearITPendingBit(MPU6050_INT_EXTI_LINE);
}

static uint8_t MPU_I2C_Start(void)
{
    SDA_HIGH();
    SCL_HIGH();
    MPU_I2C_Delay();

    if (SDA_READ() == Bit_RESET)
    {
        return 1U;              /* 总线被拉低，异常 */
    }

    SDA_LOW();
    MPU_I2C_Delay();
    SCL_LOW();
    MPU_I2C_Delay();
    return 0U;
}

static void MPU_I2C_Stop(void)
{
    SCL_LOW();
    SDA_LOW();
    MPU_I2C_Delay();
    SCL_HIGH();
    MPU_I2C_Delay();
    SDA_HIGH();
    MPU_I2C_Delay();
}

/* 写 1 字节，返回 0 表示收到 ACK，1 表示 NACK/失败 */
static uint8_t MPU_I2C_WriteByte(uint8_t data)
{
    uint8_t i;
    uint8_t ack;

    for (i = 0U; i < 8U; i++)
    {
        if ((data & 0x80U) != 0U)
        {
            SDA_HIGH();
        }
        else
        {
            SDA_LOW();
        }
        data <<= 1;
        MPU_I2C_Delay();
        SCL_HIGH();
        MPU_I2C_Delay();
        SCL_LOW();
        MPU_I2C_Delay();
    }

    /* 第 9 个时钟：释放 SDA，读取从机 ACK */
    SDA_HIGH();
    MPU_I2C_Delay();
    SCL_HIGH();
    MPU_I2C_Delay();
    ack = (SDA_READ() == Bit_RESET) ? 0U : 1U;
    SCL_LOW();
    MPU_I2C_Delay();

    return ack;
}

/* 读 1 字节，ack=1 时给从机 ACK，ack=0 时给 NACK */
static uint8_t MPU_I2C_ReadByte(uint8_t ack)
{
    uint8_t i;
    uint8_t data = 0U;

    SDA_HIGH();
    for (i = 0U; i < 8U; i++)
    {
        data <<= 1;
        MPU_I2C_Delay();
        SCL_HIGH();
        MPU_I2C_Delay();
        if (SDA_READ() != Bit_RESET)
        {
            data |= 1U;
        }
        SCL_LOW();
        MPU_I2C_Delay();
    }

    if (ack != 0U)
    {
        SDA_LOW();
    }
    else
    {
        SDA_HIGH();
    }
    MPU_I2C_Delay();
    SCL_HIGH();
    MPU_I2C_Delay();
    SCL_LOW();
    MPU_I2C_Delay();
    SDA_HIGH();
    MPU_I2C_Delay();

    return data;
}

static uint8_t MPU_WriteReg(uint8_t reg, uint8_t val)
{
    if (MPU_I2C_Start() != 0U)
    {
        return 1U;
    }
    if (MPU_I2C_WriteByte((uint8_t)(MPU6050_I2C_ADDR << 1)) != 0U)
    {
        MPU_I2C_Stop();
        return 2U;
    }
    if (MPU_I2C_WriteByte(reg) != 0U)
    {
        MPU_I2C_Stop();
        return 3U;
    }
    if (MPU_I2C_WriteByte(val) != 0U)
    {
        MPU_I2C_Stop();
        return 4U;
    }
    MPU_I2C_Stop();
    return 0U;
}

static uint8_t MPU_ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;

    if (MPU_I2C_Start() != 0U)
    {
        return 1U;
    }
    if (MPU_I2C_WriteByte((uint8_t)(MPU6050_I2C_ADDR << 1)) != 0U)
    {
        MPU_I2C_Stop();
        return 2U;
    }
    if (MPU_I2C_WriteByte(reg) != 0U)
    {
        MPU_I2C_Stop();
        return 3U;
    }
    if (MPU_I2C_Start() != 0U)          /* 重复起始 */
    {
        MPU_I2C_Stop();
        return 4U;
    }
    if (MPU_I2C_WriteByte((uint8_t)((MPU6050_I2C_ADDR << 1) | 0x01U)) != 0U)
    {
        MPU_I2C_Stop();
        return 5U;
    }

    for (i = 0U; i < len; i++)
    {
        buf[i] = MPU_I2C_ReadByte((i == (uint8_t)(len - 1U)) ? 0U : 1U);
    }

    MPU_I2C_Stop();
    return 0U;
}

/* 整数平方根（不依赖浮点库） */
static uint32_t MPU_Isqrt(uint32_t x)
{
    uint32_t res = 0U;
    uint32_t bit = 1UL << 30;

    while (bit > x)
    {
        bit >>= 2;
    }
    while (bit != 0U)
    {
        if (x >= (res + bit))
        {
            x -= (res + bit);
            res = (res >> 1) + bit;
        }
        else
        {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

uint8_t MPU6050_Init(void)
{
    uint8_t id = 0xFFU;

    MPU_I2C_Init();
    vTaskDelay(pdMS_TO_TICKS(20));

    /* 复位 + 等待内部稳定 */
    if (MPU_WriteReg(REG_PWR_MGMT_1, 0x80U) != 0U)
    {
        return 1U;
    }
    vTaskDelay(pdMS_TO_TICKS(100));

    /* 唤醒：PLL 使用 X 轴陀螺作为时钟源 */
    if (MPU_WriteReg(REG_PWR_MGMT_1, 0x01U) != 0U)
    {
        return 2U;
    }

    /* 采样率 50Hz（DLPF 开启时 base=1kHz）：1kHz/(1+19)=50Hz，与 INT 频率一致 */
    if (MPU_WriteReg(REG_SMPLRT_DIV, 0x13U) != 0U)
    {
        return 3U;
    }

    /* DLPF 加速度带宽约 44Hz，滤掉高频抖动 */
    if (MPU_WriteReg(REG_CONFIG, 0x03U) != 0U)
    {
        return 4U;
    }

    /* 陀螺仪量程 ±2000 dps（计步主要用加速度，这里正常配置即可） */
    if (MPU_WriteReg(REG_GYRO_CONFIG, 0x18U) != 0U)
    {
        return 5U;
    }

    /* 加速度计量程 ±4g：灵敏度 8192 LSB/g，步行冲击不易饱和 */
    if (MPU_WriteReg(REG_ACCEL_CONFIG, 0x08U) != 0U)
    {
        return 6U;
    }

    /* INT 引脚：低电平有效、开漏输出、50us 脉冲；使能数据就绪中断
     * 开漏低有效可避免 PB6 板载 I2C EEPROM 上拉电阻把高有效脉冲淹没 */
    if (MPU_WriteReg(REG_INT_PIN_CFG, 0xC0U) != 0U)
    {
        return 7U;
    }
    if (MPU_WriteReg(REG_INT_ENABLE, 0x01U) != 0U)
    {
        return 8U;
    }

    /* 读一次 WHO_AM_I 确认总线通信正常（兼容常见克隆芯片） */
    if (MPU_ReadRegs(REG_WHO_AM_I, &id, 1U) != 0U)
    {
        return 9U;
    }
    if ((id == 0x00U) || (id == 0xFFU))
    {
        return 10U;
    }

    return 0U;
}

uint8_t MPU6050_ReadAccelMg(uint16_t *mag_mg)
{
    uint8_t raw[6];
    int16_t ax, ay, az;
    int32_t sx, sy, sz;
    uint32_t sum;
    uint32_t mag_raw;
    uint32_t val;

    if (mag_mg == 0)
    {
        return 1U;
    }

    if (MPU_ReadRegs(REG_ACCEL_XOUT_H, raw, 6U) != 0U)
    {
        return 2U;
    }

    ax = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
    ay = (int16_t)(((uint16_t)raw[2] << 8) | raw[3]);
    az = (int16_t)(((uint16_t)raw[4] << 8) | raw[5]);

    sx = (int32_t)ax * (int32_t)ax;
    sy = (int32_t)ay * (int32_t)ay;
    sz = (int32_t)az * (int32_t)az;
    sum = (uint32_t)sx + (uint32_t)sy + (uint32_t)sz;

    mag_raw = MPU_Isqrt(sum);
    val = (mag_raw * 1000UL) / 8192UL;    /* ±4g：8192 LSB/g */
    if (val > 65535UL)
    {
        val = 65535UL;
    }
    *mag_mg = (uint16_t)val;

    return 0U;
}
