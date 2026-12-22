#ifndef __BSP_MPU6050_H
#define __BSP_MPU6050_H

#include <stdint.h>
#include "stm32f10x.h"

/* MPU6050 六轴传感器（I2C 软件模拟 + INT 数据就绪中断，方案二接线）：
 *   SCL -> PB6（与板载 AT24C02 EEPROM 共用 I2C1 总线，有上拉，地址不冲突）
 *   SDA -> PB7
 *   INT -> PB12（EXTI12 下降沿，MPU6050 开漏低有效，数据就绪时拉低 50us）
 *   VCC -> 3V3，GND -> GND，AD0 -> GND（I2C 地址 0x68）
 * 注意：PB8/PB9 留给板载 ESP8266 的 EN/RST，不能接 MPU6050；
 *       PB0 是板载绿灯且与 KEY1(PA0) 共用 EXTI0，也不能接 INT。
 */
#define MPU6050_I2C_PORT      GPIOB
#define MPU6050_I2C_CLK       RCC_APB2Periph_GPIOB
#define MPU6050_SCL_PIN       GPIO_Pin_6
#define MPU6050_SDA_PIN       GPIO_Pin_7
#define MPU6050_I2C_ADDR      0x68U     /* 7 位地址：AD0=0 -> 0x68 */

/* INT 数据就绪中断引脚（当前接 PB12，与 KEY2 共用 EXTI15_10 中断入口） */
#define MPU6050_INT_PORT      GPIOB
#define MPU6050_INT_CLK       RCC_APB2Periph_GPIOB
#define MPU6050_INT_PIN       GPIO_Pin_12
#define MPU6050_INT_EXTI_LINE EXTI_Line12
#define MPU6050_INT_EXTI_PORT GPIO_PortSourceGPIOB
#define MPU6050_INT_EXTI_PIN  GPIO_PinSource12
#define MPU6050_INT_IRQn      EXTI15_10_IRQn

void MPU6050_INT_Init(void);                   /* INT 引脚上拉输入 + EXTI 下降沿 */
uint8_t MPU6050_Init(void);                    /* 0=成功，非 0=失败 */
uint8_t MPU6050_ReadAccelMg(uint16_t *mag_mg); /* 读取合加速度，单位 mg；0=成功 */

#endif /* __BSP_MPU6050_H */
