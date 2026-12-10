#include "stm32f10x.h"
#include "bsp_beep.h"
#include "bsp_led.h"

/* ==========================================================================
 * 功能：
 *   K1 按一下 —— 蜂鸣器完整播一轮 SOS，播完立刻停（不需要再按一次）
 *   K2 按一下 —— 彩灯七色循环；再按一下 —— 全灭
 *
 * 本版把“调用逻辑”和“SOS 代码”全部重写，思路换成最简单直接的方式：
 *   按键 -> 只置一个请求标志
 *   主循环 -> 看到标志就调用 SOS_PlayOnce() 阻塞播完一整轮
 *   Beep_Once() -> 每一次“响”结束都会先 BEEP_SET_OFF() 再去停，绝不残留
 *   整个函数返回前再无条件关一次
 *   => 蜂鸣器只有可能在 Beep_Once 的“响”期间是开着的，其余任何时刻都是关
 *
 * 如果烧进去发现“上电就一直响、按键反而让它停一下”，说明板上是三极管
 * 反相驱动，把下面 BEEP_ACTIVE_LOW 改成 0 即可（一处开关，全程序生效）。
 * ========================================================================== */

/* ------------------------------ 开关与参数 ------------------------------ */
#define BEEP_ACTIVE_LOW     0       /* 0 = 高电平响（本板 NPN 低边开关）；1 = 低电平响 */
#define SWAP_KEYS           0       /* 1 = 交换两个按键的功能 */

#define TICK_MS             10      /* 主循环节拍 ms */
#define COLOR_MS            500     /* 彩灯每种颜色停留多久 */

#define DOT_MS              150     /* 短音 */
#define DASH_MS             450     /* 长音 */
#define GAP_ELEM_MS         150     /* 同一字母内符号之间 */
#define GAP_LETTER_MS       450     /* 字母与字母之间 */
#define GAP_ROUND_MS        1050    /* 一轮与下一轮之间 */

#define COLOR_TICKS         (COLOR_MS / TICK_MS)

/* ------------------------------ 按键引脚 ------------------------------ */
#define KEY1_PORT           GPIOA
#define KEY1_PIN            GPIO_Pin_0
#define KEY2_PORT           GPIOC
#define KEY2_PIN            GPIO_Pin_13

/* 统一的“响 / 停”出口，极性由 BEEP_ACTIVE_LOW 决定
 * 本板 Q4 为 NPN：PA8 -> R19 1K -> 基极，基极经 R12 10K 下拉到地，
 * 发射极接 GND，集电极接蜂鸣器（蜂鸣器另一端接 3V3）
 * => PA8 高电平 -> 基极有电流 -> 导通 -> 响
 * => PA8 低电平 -> 截止 -> 不响
 */
#if BEEP_ACTIVE_LOW
#define BEEP_SET_ON()       BEEP_ON()       /* 低电平 -> 响 */
#define BEEP_SET_OFF()      BEEP_OFF()
#else
#define BEEP_SET_ON()       BEEP_OFF()      /* BEEP_OFF 宏是输出高电平 */
#define BEEP_SET_OFF()      BEEP_ON()       /* BEEP_ON 宏是输出低电平 */
#endif

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t      pin;
    uint8_t       idle;     /* 上电时学到的空闲电平 */
    uint8_t       old;      /* 上一次的按下状态 */
    uint8_t       stable;   /* 连续相同次数，用于消抖 */
} Key_TypeDef;

static Key_TypeDef s_Key1 = { KEY1_PORT, KEY1_PIN, 0, 0, 0 };
static Key_TypeDef s_Key2 = { KEY2_PORT, KEY2_PIN, 0, 0, 0 };

#if SWAP_KEYS
#define KEY_BEEP            (&s_Key2)
#define KEY_LED             (&s_Key1)
#else
#define KEY_BEEP            (&s_Key1)
#define KEY_LED             (&s_Key2)
#endif

/* 七种颜色：红 黄 绿 青 蓝 紫 白 */
typedef struct
{
    uint8_t r;
    uint8_t g;
    uint8_t b;
} RGB_TypeDef;

static const RGB_TypeDef s_Rainbow[7] =
{
    {1, 0, 0},  /* 红 */
    {1, 1, 0},  /* 黄 */
    {0, 1, 0},  /* 绿 */
    {0, 1, 1},  /* 青 */
    {0, 0, 1},  /* 蓝 */
    {1, 0, 1},  /* 紫 */
    {1, 1, 1}   /* 白 */
};

/* ------------------------------ 运行状态 ------------------------------ */
static uint8_t  g_sos_req   = 0;    /* 有 1 表示“请求播一轮” */
static uint8_t  g_led_on    = 0;
static uint16_t g_color_tick = 0;
static uint8_t  g_color_idx  = 0;

/* ------------------------------ 函数声明 ------------------------------ */
static void    Delay_ms(uint32_t ms);
static void    Service_Delay(uint16_t ms);
static void    Beep_Once(uint16_t on_ms, uint16_t off_ms);
static void    SOS_PlayOnce(void);
static void    KEY_Init(void);
static uint8_t KEY_Scan(Key_TypeDef *key);
static void    LED_Toggle(void);
static void    LED_Task(void);

/**
  * @brief  主函数
  */
int main(void)
{
    BEEP_Init();                /* PA8 推挽输出 */
    BEEP_SET_OFF();             /* 立刻明确置为“不响” */
    LED_Init();                 /* PB5/PB0/PB1，上电全灭 */
    KEY_Init();                 /* PA0 / PC13 输入 + 学习空闲电平 */

    while (1)
    {
        /* ---- 1. 按键只负责“提要求”，不直接操作硬件 ---- */
        if (KEY_Scan(KEY_BEEP) != 0)
        {
            g_sos_req = 1;
        }

        if (KEY_Scan(KEY_LED) != 0)
        {
            LED_Toggle();
        }

        /* ---- 2. 有请求就完整播一轮，函数返回时一定是关的 ---- */
        if (g_sos_req != 0)
        {
            g_sos_req = 0;
            SOS_PlayOnce();
        }

        /* ---- 3. 彩灯刷新 + 走一拍 ---- */
        LED_Task();
        Delay_ms(TICK_MS);
    }
}

/* ============================ SOS 播放 ============================ */

/**
  * @brief  响 on_ms，然后停 off_ms
  * @note   关键点：响的这段时间一结束，先把引脚置为“停”，再去等 off_ms。
  *         所以任何一次调用返回时，蜂鸣器都是关着的。
  */
static void Beep_Once(uint16_t on_ms, uint16_t off_ms)
{
    BEEP_SET_ON();              /* 开始响 */
    Service_Delay(on_ms);       /* 响 on_ms（期间彩灯照常刷新） */
    BEEP_SET_OFF();             /* 先关，绝不等下一句 */
    Service_Delay(off_ms);      /* 再停 off_ms */
}

/**
  * @brief  完整播放一轮 SOS：S(...) O(---) S(...)
  * @note   最后再无条件关一次，作为兜底
  */
static void SOS_PlayOnce(void)
{
    /* ---------------- S : 三个短音 ---------------- */
    Beep_Once(DOT_MS, GAP_ELEM_MS);
    Beep_Once(DOT_MS, GAP_ELEM_MS);
    Beep_Once(DOT_MS, GAP_LETTER_MS);

    /* ---------------- O : 三个长音 ---------------- */
    Beep_Once(DASH_MS, GAP_ELEM_MS);
    Beep_Once(DASH_MS, GAP_ELEM_MS);
    Beep_Once(DASH_MS, GAP_LETTER_MS);

    /* ---------------- S : 三个短音 ---------------- */
    Beep_Once(DOT_MS, GAP_ELEM_MS);
    Beep_Once(DOT_MS, GAP_ELEM_MS);
    Beep_Once(DOT_MS, GAP_ROUND_MS);

    BEEP_SET_OFF();             /* 兜底：函数返回前引脚一定是“停” */
}

/**
  * @brief  带“服务”的延时：按 10ms 切片，切片之间刷新彩灯、响应 K2
  * @param  ms：要延时的毫秒数
  * @note   这样蜂鸣器在播 SOS 的 5 秒里，彩灯照样在走色、K2 照样能开关灯
  */
static void Service_Delay(uint16_t ms)
{
    uint16_t i;

    for (i = 0; i < ms; i = (uint16_t)(i + TICK_MS))
    {
        if (KEY_Scan(KEY_LED) != 0)     /* 播放期间也能切彩灯 */
        {
            LED_Toggle();
        }

        LED_Task();
        Delay_ms(TICK_MS);
    }
}

/* ============================ 彩灯 ============================ */

/**
  * @brief  彩灯开关翻转
  */
static void LED_Toggle(void)
{
    g_led_on     = (uint8_t)(g_led_on ? 0 : 1);
    g_color_tick = 0;

    if (g_led_on == 0)
    {
        LED_Off();
        g_color_idx = 0;
    }
}

/**
  * @brief  彩灯任务：每 COLOR_MS 换一种颜色
  */
static void LED_Task(void)
{
    if (g_led_on == 0)
    {
        return;
    }

    if (g_color_tick == 0)              /* 到点换色 */
    {
        LED_SetColor(s_Rainbow[g_color_idx].r,
                     s_Rainbow[g_color_idx].g,
                     s_Rainbow[g_color_idx].b);
        g_color_idx = (uint8_t)((g_color_idx + 1) % 7);
    }

    g_color_tick++;
    if (g_color_tick >= COLOR_TICKS)
    {
        g_color_tick = 0;
    }
}

/* ============================ 按键 ============================ */

/**
  * @brief  按键初始化：配置输入 + 学习空闲电平
  */
static void KEY_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC, ENABLE);

    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPD;      /* 下拉输入 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_InitStructure.GPIO_Pin = KEY1_PIN;
    GPIO_Init(KEY1_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &GPIO_InitStructure);

    Delay_ms(30);
    s_Key1.idle = GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) ? 1 : 0;
    s_Key2.idle = GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN) ? 1 : 0;

    s_Key1.old    = 0;
    s_Key2.old    = 0;
    s_Key1.stable = 0;
    s_Key2.stable = 0;
}

/**
  * @brief  按键扫描：与空闲电平不同且稳定 20ms 才算按下，只在“刚按下”返回 1
  */
static uint8_t KEY_Scan(Key_TypeDef *key)
{
    uint8_t level   = GPIO_ReadInputDataBit(key->port, key->pin) ? 1 : 0;
    uint8_t pressed = (level != key->idle) ? 1 : 0;

    if (pressed != key->old)
    {
        key->stable++;
        if (key->stable >= 2)
        {
            key->old    = pressed;
            key->stable = 0;
            if (pressed != 0)
            {
                return 1;
            }
        }
    }
    else
    {
        key->stable = 0;
    }

    return 0;
}

/* ============================ 延时 ============================ */

/**
  * @brief  毫秒级延时（SysTick 轮询，不开中断）
  */
static void Delay_ms(uint32_t ms)
{
    SysTick->LOAD = SystemCoreClock / 1000 - 1;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    while (ms--)
    {
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0);
    }

    SysTick->CTRL = 0;
    SysTick->VAL  = 0;
}

/*********************************************END OF FILE**********************/
