#include "bsp_xpt2046.h"
#include "stm32f10x.h"

#define XPT2046_CONFIRM_CNT  2U   /* 连续 2 次检测到低电平才算按下 */
#define XPT2046_RELEASE_CNT  2U   /* 连续 2 次检测到高电平才算松手 */

/* 野火指南者 3.2 寸屏（WF3.2LCD）触摸引脚：
 *   XPT2046 DCLK  -> PE0
 *   XPT2046 DIN   -> PE2
 *   XPT2046 DOUT  -> PE3
 *   XPT2046 CS#   -> PD13
 *   XPT2046 PENIRQ-> PE4（按下时为低电平）
 * 页面切换只需要判断“有没有按下”，直接轮询 PENIRQ 即可，不需要读坐标。
 */
void XPT2046_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD | RCC_APB2Periph_GPIOE, ENABLE);

    /* PD13: CS#，先拉高取消片选；PE0 CLK、PE2 DIN 输出低电平 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13;
    GPIO_Init(GPIOD, &GPIO_InitStructure);
    GPIO_SetBits(GPIOD, GPIO_Pin_13);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_2;
    GPIO_Init(GPIOE, &GPIO_InitStructure);
    GPIO_ResetBits(GPIOE, GPIO_Pin_0 | GPIO_Pin_2);

    /* PE3 DOUT、PE4 PENIRQ：上拉输入 */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_3 | GPIO_Pin_4;
    GPIO_Init(GPIOE, &GPIO_InitStructure);
}

uint8_t XPT2046_IsPressed(void)
{
    return (GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_4) == Bit_RESET) ? 1U : 0U;
}

uint8_t XPT2046_Scan(void)
{
    static uint8_t hold = 0U;
    static uint8_t down_cnt = 0U;
    static uint8_t up_cnt = 0U;

    if (hold != 0U)
    {
        if (XPT2046_IsPressed() == 0U)
        {
            up_cnt++;
            if (up_cnt >= XPT2046_RELEASE_CNT)
            {
                up_cnt = 0U;
                hold = 0U;
            }
        }
        else
        {
            up_cnt = 0U;
        }
        return 0U;
    }

    if (XPT2046_IsPressed() != 0U)
    {
        down_cnt++;
        if (down_cnt >= XPT2046_CONFIRM_CNT)
        {
            down_cnt = 0U;
            up_cnt = 0U;
            hold = 1U;
            return 1U;
        }
    }
    else
    {
        down_cnt = 0U;
    }

    return 0U;
}
