#include "bsp_led.h"

/**
  * @brief  RGB 三色灯初始化：PB5、PB0、PB1 配置为推挽输出
  * @param  无
  * @retval 无
  */
void LED_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* 打开 GPIOB 时钟 */
    RCC_APB2PeriphClockCmd(LED_GPIO_CLK, ENABLE);

    /* PB5 / PB0 / PB1 一起配置为推挽输出 */
    GPIO_InitStructure.GPIO_Pin   = LED_R_PIN | LED_G_PIN | LED_B_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LED_GPIO_PORT, &GPIO_InitStructure);

    /* 上电先全灭 */
    LED_Off();
}

/**
  * @brief  设置 RGB 颜色（纯开关，只有亮和灭，不做亮度调节）
  * @param  r：1 亮红，0 灭
  * @param  g：1 亮绿，0 灭
  * @param  b：1 亮蓝，0 灭
  * @retval 无
  */
void LED_SetColor(uint8_t r, uint8_t g, uint8_t b)
{
    if (r) { LED_R_ON(); } else { LED_R_OFF(); }
    if (g) { LED_G_ON(); } else { LED_G_OFF(); }
    if (b) { LED_B_ON(); } else { LED_B_OFF(); }
}

/**
  * @brief  三色全灭
  * @param  无
  * @retval 无
  */
void LED_Off(void)
{
    LED_R_OFF();
    LED_G_OFF();
    LED_B_OFF();
}
