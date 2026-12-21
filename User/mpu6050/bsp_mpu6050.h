#ifndef __BSP_MPU6050_H
#define __BSP_MPU6050_H

#include <stdint.h>
#include "stm32f10x.h"

/* MPU6050 六轴传感器（I2C 软件模拟 + INT 数据就绪中断）：
 *   SCL -> PB8
 *   SDA -> PB9
 *   INT -> PB6（EXTI6 下降沿，MPU6050 开漏低有效，数据就绪时拉低 50us）
 *   VCC -> 3V3，GND -> GND，AD0 -> GND（I2C 地址 0x68）
 * 注意：PB0 是板载绿灯，且与 KEY1(PA0) 共用 EXTI0，不能接 INT。
 * 如果实际接在其它引脚，只改下面的端口/引脚宏即可。
 */
#define MPU6050_I2C_PORT      GPIOB
#define MPU6050_I2C_CLK       RCC_APB2Periph_GPIOB
#define MPU6050_SCL_PIN       GPIO_Pin_8
#define MPU6050_SDA_PIN       GPIO_Pin_9
#define MPU6050_I2C_ADDR      0x68U     /* 7 位地址：AD0=0 -> 0x68 */

/* INT 数据就绪中断引脚（当前接 PB6，可改 PB7 等空闲引脚并同步改端口/EXTI 宏） */
#define MPU6050_INT_PORT      GPIOB
#define MPU6050_INT_CLK       RCC_APB2Periph_GPIOB
#define MPU6050_INT_PIN       GPIO_Pin_6
#define MPU6050_INT_EXTI_LINE EXTI_Line6
#define MPU6050_INT_EXTI_PORT GPIO_PortSourceGPIOB
#define MPU6050_INT_EXTI_PIN  GPIO_PinSource6
#define MPU6050_INT_IRQn      EXTI9_5_IRQn

void MPU6050_INT_Init(void);                   /* INT 引脚上拉输入 + EXTI 下降沿 */
uint8_t MPU6050_Init(void);                    /* 0=成功，非 0=失败 */
uint8_t MPU6050_ReadAccelMg(uint16_t *mag_mg); /* 读取合加速度，单位 mg；0=成功 */

#endif /* __BSP_MPU6050_H */
