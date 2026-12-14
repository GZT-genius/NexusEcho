#ifndef __BSP_BEEP_H
#define __BSP_BEEP_H

#include "stm32f10x.h"

/* ============================ 板载蜂鸣器 ============================
 * 硬件（依据野火指南者原理图，Q4 = NPN 三极管）：
 *   PA8 --R19 1K--> Q4 基极（基极另有 R12 10K 下拉到 GND）
 *   Q4 发射极 -> GND
 *   Q4 集电极 -> 蜂鸣器 -> 3V3
 *
 *   => PA8 输出【高电平】：基极有电流，三极管导通，蜂鸣器响
 *   => PA8 输出【低电平】：三极管截止，蜂鸣器不响
 *
 * 注意：早期代码按“低电平响”写，结果上电就一直响，现已改正。
 * ==================================================================== */
#define BEEP_GPIO_PORT      GPIOA
#define BEEP_GPIO_CLK       RCC_APB2Periph_GPIOA
#define BEEP_GPIO_PIN       GPIO_Pin_8

#define BEEP_ON()           GPIO_SetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)
#define BEEP_OFF()          GPIO_ResetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)

void BEEP_Init(void);

#endif /* __BSP_BEEP_H */
