#include "bsp_beep.h"

/**
  * @brief  蜂鸣器 GPIO 初始化
  * @param  无
  * @retval 无
  */
void BEEP_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* 打开 GPIOA 的时钟 */
    RCC_APB2PeriphClockCmd(BEEP_GPIO_CLK, ENABLE);

    /* PA8 配置为推挽输出 */
    GPIO_InitStructure.GPIO_Pin   = BEEP_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_GPIO_PORT, &GPIO_InitStructure);

    /* 上电默认关闭蜂鸣器 */
    BEEP_OFF();
}
