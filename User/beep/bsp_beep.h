#ifndef __BSP_BEEP_H
#define __BSP_BEEP_H

#include "stm32f10x.h"

/* 硬件连接：蜂鸣器由 S8550(PNP) 三极管驱动，控制引脚为 PA8
 * PA8 输出低电平 -> 三极管导通 -> 蜂鸣器响
 * PA8 输出高电平 -> 三极管截止 -> 蜂鸣器不响
 */
#define BEEP_GPIO_PORT      GPIOA
#define BEEP_GPIO_CLK       RCC_APB2Periph_GPIOA
#define BEEP_GPIO_PIN       GPIO_Pin_8

#define BEEP_ON()           GPIO_ResetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)
#define BEEP_OFF()          GPIO_SetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)

void BEEP_Init(void);

#endif /* __BSP_BEEP_H */
