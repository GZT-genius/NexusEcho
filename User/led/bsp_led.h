#ifndef __BSP_LED_H
#define __BSP_LED_H

#include "stm32f10x.h"

/* ============================ 板载 RGB 三色灯 ============================
 * 硬件：共阳极接法，LED 阳极统一接 3.3V，阴极经限流电阻接到 MCU 引脚
 *       引脚输出【低电平】-> 对应颜色点亮
 *       引脚输出【高电平】-> 对应颜色熄灭
 *
 * 引脚分配（依据指南者原理图）：
 *   RED   -> PB5  （TIM3_CH2，串 470R）
 *   GREEN -> PB0  （TIM3_CH3，串 330R）
 *   BLUE  -> PB1  （TIM3_CH4，串 100R）
 * ==================================================================== */
#define LED_GPIO_PORT       GPIOB
#define LED_GPIO_CLK        RCC_APB2Periph_GPIOB

#define LED_R_PIN           GPIO_Pin_5
#define LED_G_PIN           GPIO_Pin_0
#define LED_B_PIN           GPIO_Pin_1

/* 单通道开关（低电平点亮） */
#define LED_R_ON()          GPIO_ResetBits(LED_GPIO_PORT, LED_R_PIN)
#define LED_R_OFF()         GPIO_SetBits(LED_GPIO_PORT, LED_R_PIN)
#define LED_G_ON()          GPIO_ResetBits(LED_GPIO_PORT, LED_G_PIN)
#define LED_G_OFF()         GPIO_SetBits(LED_GPIO_PORT, LED_G_PIN)
#define LED_B_ON()          GPIO_ResetBits(LED_GPIO_PORT, LED_B_PIN)
#define LED_B_OFF()         GPIO_SetBits(LED_GPIO_PORT, LED_B_PIN)

void LED_Init(void);
void LED_SetColor(uint8_t r, uint8_t g, uint8_t b);
void LED_Off(void);

#endif /* __BSP_LED_H */
