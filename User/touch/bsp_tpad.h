#ifndef __BSP_TPAD_H
#define __BSP_TPAD_H

#include <stdint.h>

/* 野火指南者电容触摸按键 TPAD1：
 *   TPAD1 -> PA1（TIM5_CH2 输入捕获），R20 5.1K 上拉到 3V3
 *   手指触摸时电容变大，RC 充电时间变长，TIM5 捕获值明显变大。
 */
void    TPAD_Init(void);
uint8_t TPAD_Scan(void);      /* 检测到一次有效“按下”返回 1，按住不连发 */

#endif
