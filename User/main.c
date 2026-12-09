#include "stm32f10x.h"
#include "bsp_led.h"

/* ============================ 七色循环（彩虹灯） ============================
 * 一颗 RGB 三色灯，通过三个通道的不同组合，依次点亮七种颜色：
 *   红 -> 黄 -> 绿 -> 青 -> 蓝 -> 紫 -> 白 -> 循环
 *
 * 组合关系（1 = 该通道亮，0 = 灭）：
 *   红 (1,0,0)   黄 (1,1,0)   绿 (0,1,0)   青 (0,1,1)
 *   蓝 (0,0,1)   紫 (1,0,1)   白 (1,1,1)
 *
 * 每种颜色停留 COLOR_MS 毫秒，改这个数值就能调快慢。
 * ======================================================================== */
#define COLOR_MS    800

typedef struct
{
    uint8_t r;
    uint8_t g;
    uint8_t b;
} RGB_TypeDef;

/* 七种颜色表，顺序即彩虹顺序 */
static const RGB_TypeDef s_Rainbow[7] =
{
    {1, 0, 0},      /* 红 */
    {1, 1, 0},      /* 黄 */
    {0, 1, 0},      /* 绿 */
    {0, 1, 1},      /* 青 */
    {0, 0, 1},      /* 蓝 */
    {1, 0, 1},      /* 紫 */
    {1, 1, 1}       /* 白 */
};

static void Delay_ms(uint32_t ms);

/**
  * @brief  主函数：RGB 灯七色循环显示
  * @param  无
  * @retval 无
  */
int main(void)
{
    uint8_t i;

    LED_Init();                         /* 初始化 PB5/PB0/PB1，上电全灭 */

    while (1)
    {
        for (i = 0; i < 7; i++)
        {
            LED_SetColor(s_Rainbow[i].r, s_Rainbow[i].g, s_Rainbow[i].b);
            Delay_ms(COLOR_MS);
        }
    }
}

/**
  * @brief  毫秒级延时（利用内核 SysTick 定时器，不开中断）
  * @param  ms：延时的毫秒数
  * @retval 无
  */
static void Delay_ms(uint32_t ms)
{
    /* 重装载值 = 系统时钟 / 1000，即每计满一次为 1ms */
    SysTick->LOAD = SystemCoreClock / 1000 - 1;
    SysTick->VAL  = 0;
    /* 时钟源选择内核时钟(HCLK)，并使能定时器（不开中断） */
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    while (ms--)
    {
        /* COUNTFLAG 置 1 表示计满了一个 1ms，读 CTRL 会自动清零该标志 */
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0);
    }

    SysTick->CTRL = 0;                  /* 关闭 SysTick */
    SysTick->VAL  = 0;
}

/*********************************************END OF FILE**********************/
