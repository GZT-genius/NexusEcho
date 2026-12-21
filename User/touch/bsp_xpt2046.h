#ifndef __BSP_XPT2046_H
#define __BSP_XPT2046_H

#include <stdint.h>

void    XPT2046_Init(void);
uint8_t XPT2046_IsPressed(void);
uint8_t XPT2046_Scan(void);      /* 检测到一次有效“按下”返回 1，按住不连发 */

#endif /* __BSP_XPT2046_H */
