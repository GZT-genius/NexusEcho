#include "stm32f10x.h"
#include "bsp_beep.h"

/* ============================ SOS 求救信号 ============================
 * 摩尔斯码 ··· ——— ···  （S = 三个点，O = 三个划，再一个 S）
 *
 * 时间约定（沿用国际摩尔斯码的标准比例）：
 *   点(·)                    = 1 个 unit
 *   划(—)                    = 3 个 unit
 *   同一字母内两个符号的间隔  = 1 个 unit
 *   相邻两个字母之间的间隔    = 3 个 unit
 *   每一轮 SOS 之间的间隔     = 7 个 unit
 *
 * unit 取 150ms，就是平时听到的"嘀嘀嘀 嗒嗒嗒 嘀嘀嘀"的节奏。
 * 想让它响得快一点就把 UNIT_MS 改小（比如 100），慢一点就改大（比如 200）。
 * ==================================================================== */
#define UNIT_MS     150
#define DOT_MS      (1 * UNIT_MS)       /* 点：150ms  */
#define DASH_MS     (3 * UNIT_MS)       /* 划：450ms  */
#define GAP_ELEM    (1 * UNIT_MS)       /* 字母内间隔 */
#define GAP_LETTER  (3 * UNIT_MS)       /* 字母间间隔 */
#define GAP_ROUND   (7 * UNIT_MS)       /* 轮次间间隔 */

static void Delay_ms(uint32_t ms);
static void Beep_Once(uint16_t on_ms, uint16_t off_ms);

/**
  * @brief  主函数：蜂鸣器循环发出 SOS 求救信号
  * @param  无
  * @retval 无
  */
int main(void)
{
    BEEP_Init();                        /* 初始化 PA8，上电不响 */

    while (1)
    {
        /* ---------- 第一个 S：三个点 · · · ---------- */
        Beep_Once(DOT_MS,  GAP_ELEM);
        Beep_Once(DOT_MS,  GAP_ELEM);
        Beep_Once(DOT_MS,  GAP_LETTER);  /* 最后一个点后面接字母间隔 */

        /* ---------- 中间的 O：三个划 — — — ---------- */
        Beep_Once(DASH_MS, GAP_ELEM);
        Beep_Once(DASH_MS, GAP_ELEM);
        Beep_Once(DASH_MS, GAP_LETTER);

        /* ---------- 第二个 S：三个点 · · · ---------- */
        Beep_Once(DOT_MS,  GAP_ELEM);
        Beep_Once(DOT_MS,  GAP_ELEM);
        Beep_Once(DOT_MS,  GAP_ROUND);   /* 最后一个点后面接轮次间隔，然后重来 */
    }
}

/**
  * @brief  响一声：响 on_ms 毫秒，再静音 off_ms 毫秒
  * @param  on_ms ：响的时长
  * @param  off_ms：响完后的停顿时长
  * @retval 无
  */
static void Beep_Once(uint16_t on_ms, uint16_t off_ms)
{
    BEEP_ON();
    Delay_ms(on_ms);
    BEEP_OFF();
    Delay_ms(off_ms);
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
