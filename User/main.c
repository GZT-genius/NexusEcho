#include "stm32f10x.h"
#include "bsp_beep.h"
#include "bsp_led.h"

/* ==========================================================================
 * 按键改用【外部中断 EXTI】控制，不再在主循环里轮询
 *
 *   K1 -> PA0  -> EXTI_Line0   -> EXTI0_IRQHandler      蜂鸣器：播一轮 SOS
 *   K2 -> PC13 -> EXTI_Line13  -> EXTI15_10_IRQHandler  彩灯：开 / 关
 *
 * 中断里只做两件事：清中断标志、置一个“按键发生了”的标志位。
 * 真正的动作放在主循环里执行，这样中断很短，不会卡住其它逻辑。
 *
 * 消抖方式：中断触发后置 lock，必须等按键松开（电平回低）才解锁，
 *          所以在一次按下过程中抖动产生的多次中断都会被 lock 挡掉。
 *
 * SOS 仍是“按一次播一轮、播完自动停”，采用 10ms 节拍的状态机推进，
 * 不阻塞主循环，因此播放期间按 K2 照样能开关彩灯。
 *
 * 硬件（依据野火指南者原理图 2020-05-06）：
 *   蜂鸣器   PA8，Q4 为 NPN，PA8 高电平 -> 导通 -> 响
 *   RGB 灯   红 PB5 / 绿 PB0 / 蓝 PB1，共阳极，低电平点亮
 *   按键     KEY1 -> PA0（第23脚），KEY2 -> PC13，4.7K 下拉 + 按下接 3V3
 *            => 空闲低电平，按下高电平，故 EXTI 用【上升沿】触发
 * ========================================================================== */

/* ------------------------------ 开关与参数 ------------------------------ */
#define SELF_TEST       0       /* 1 = 上电先响 300ms，方便确认极性 */
#define SWAP_KEYS       0       /* 1 = 交换两个按键的功能 */

#define TICK_MS         10      /* 主循环节拍 ms */
#define COLOR_MS        500     /* 彩灯每种颜色停留多久 */
#define SELF_BEEP_MS    300     /* 自检时蜂鸣器响多久 */
#define SOS_TIMEOUT_MS  8000    /* 看门狗：一轮 SOS 最多允许播多久 */

#define COLOR_TICKS     (COLOR_MS / TICK_MS)

/* ------------------------------ 按键引脚 ------------------------------ */
#define KEY1_PORT       GPIOA
#define KEY1_CLK        RCC_APB2Periph_GPIOA
#define KEY1_PIN        GPIO_Pin_0
#define KEY1_EXTI_LINE  EXTI_Line0
#define KEY1_EXTI_PORT  GPIO_PortSourceGPIOA
#define KEY1_EXTI_PIN   GPIO_PinSource0
#define KEY1_IRQn       EXTI0_IRQn

#define KEY2_PORT       GPIOC
#define KEY2_CLK        RCC_APB2Periph_GPIOC
#define KEY2_PIN        GPIO_Pin_13
#define KEY2_EXTI_LINE  EXTI_Line13
#define KEY2_EXTI_PORT  GPIO_PortSourceGPIOC
#define KEY2_EXTI_PIN   GPIO_PinSource13
#define KEY2_IRQn       EXTI15_10_IRQn

#define KEY1_DOWN()     (((KEY1_PORT->IDR) & KEY1_PIN) != 0)
#define KEY2_DOWN()     (((KEY2_PORT->IDR) & KEY2_PIN) != 0)

/* ============================ SOS 音序表 ============================
 * 平铺写法，单位 ms：正数 = 响，负数 = 停，交替排列
 *   短音 150，长音 450
 *   同字母符号间隔 150，字母间隔 450，一轮结束 1050
 *   S = . . .     O = - - -     S = . . .
 * ================================================================== */
static const int16_t s_SOS[] =
{
     150, -150,      /* S 第 1 个点 */
     150, -150,      /* S 第 2 个点 */
     150, -450,      /* S 第 3 个点 + 字母间隔 */
     450, -150,      /* O 第 1 个长音 */
     450, -150,      /* O 第 2 个长音 */
     450, -450,      /* O 第 3 个长音 + 字母间隔 */
     150, -150,      /* S 第 1 个点 */
     150, -150,      /* S 第 2 个点 */
     150, -1050      /* S 第 3 个点 + 一轮结束的长间隔 */
};

#define SOS_ITEMS   ((uint8_t)(sizeof(s_SOS) / sizeof(s_SOS[0])))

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

/* ------------------------------ 全局状态 ------------------------------ */
/* 中断与主循环共享，必须加 volatile，否则编译器可能把读操作优化掉 */
static volatile uint8_t g_key1_edge = 0;   /* 中断里置 1 */
static volatile uint8_t g_key2_edge = 0;

static uint8_t  g_k1_lock = 0;     /* 按下期间锁定，防止抖动重复触发 */
static uint8_t  g_k2_lock = 0;

static uint8_t  g_sos_on   = 0;    /* 1 = 正在播 SOS */
static uint8_t  g_sos_idx  = 0;
static uint16_t g_sos_cnt  = 0;
static uint16_t g_sos_run  = 0;

static uint8_t  g_led_on     = 0;
static uint16_t g_color_tick = 0;
static uint8_t  g_color_idx  = 0;

/* ------------------------------ 函数声明 ------------------------------ */
static void    Delay_ms(uint32_t ms);
static void    KEY_EXTI_Init(void);
static void    SOS_Start(void);
static void    SOS_Stop(void);
static void    SOS_Task(void);
static void    LED_Task(void);
static void    KEY_Process(void);

/**
  * @brief  主函数
  */
int main(void)
{
    BEEP_Init();                /* PA8 推挽输出，BEEP_OFF() -> 低电平 -> 不响 */
    LED_Init();                 /* PB5/PB0/PB1 推挽输出，上电全灭 */
    KEY_EXTI_Init();            /* PA0 / PC13 配置为 EXTI 上升沿中断 */

#if SELF_TEST
    BEEP_ON();
    Delay_ms(SELF_BEEP_MS);
    BEEP_OFF();
#endif

    while (1)
    {
        KEY_Process();          /* 处理中断置起来的标志 */
        SOS_Task();             /* 蜂鸣器任务：播 SOS */

        if (g_sos_on == 0)
        {
            BEEP_OFF();         /* 没在播就每拍强制关一次，绝不残留 */
        }

        LED_Task();             /* 彩灯任务 */
        Delay_ms(TICK_MS);      /* 走一个节拍 */
    }
}

/* ============================ 按键处理 ============================ */

/**
  * @brief  按键中断的后续处理（在主循环里执行，不在中断里做耗时操作）
  */
static void KEY_Process(void)
{
    /* ---- K1：蜂鸣器 ---- */
    if (g_key1_edge != 0)
    {
        g_key1_edge = 0;                    /* 先清标志 */

        if (g_k1_lock == 0)                 /* 抖动期间的重复中断会被锁挡掉 */
        {
            g_k1_lock = 1;

            if (g_sos_on == 0)
            {
                SOS_Start();                /* 没在播 -> 播一轮 */
            }
            else
            {
                SOS_Stop();                 /* 正在播 -> 立刻中止 */
            }
        }
    }

    if (KEY1_DOWN() == 0)                   /* 松开后解锁，允许下一次触发 */
    {
        g_k1_lock = 0;
    }

    /* ---- K2：彩灯 ---- */
    if (g_key2_edge != 0)
    {
        g_key2_edge = 0;

        if (g_k2_lock == 0)
        {
            g_k2_lock = 1;

            g_led_on     = (uint8_t)(g_led_on ? 0 : 1);
            g_color_tick = 0;

            if (g_led_on == 0)
            {
                LED_Off();
                g_color_idx = 0;
            }
        }
    }

    if (KEY2_DOWN() == 0)
    {
        g_k2_lock = 0;
    }
}

/**
  * @brief  按键 + EXTI + NVIC 初始化
  * @note   PA0/PC13：下拉输入；EXTI 上升沿触发（按下才产生中断）
  */
static void KEY_EXTI_Init(void)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    EXTI_InitTypeDef  EXTI_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    /* 1. 打开 GPIO 与 AFIO 时钟（EXTI 的引脚选择寄存器在 AFIO 里） */
    RCC_APB2PeriphClockCmd(KEY1_CLK | KEY2_CLK | RCC_APB2Periph_AFIO, ENABLE);

    /* 2. 两个按键都配成下拉输入 */
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_InitStructure.GPIO_Pin = KEY1_PIN;
    GPIO_Init(KEY1_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &GPIO_InitStructure);

    /* 3. 把 EXTI 线接到对应端口：PA0 -> Line0，PC13 -> Line13 */
    GPIO_EXTILineConfig(KEY1_EXTI_PORT, KEY1_EXTI_PIN);
    GPIO_EXTILineConfig(KEY2_EXTI_PORT, KEY2_EXTI_PIN);

    /* 4. EXTI 配置：中断模式 + 上升沿 + 使能 */
    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;

    EXTI_InitStructure.EXTI_Line = KEY1_EXTI_LINE;
    EXTI_Init(&EXTI_InitStructure);

    EXTI_InitStructure.EXTI_Line = KEY2_EXTI_LINE;
    EXTI_Init(&EXTI_InitStructure);

    /* 5. NVIC：使能两条中断，优先级给到较高（抢占 1，子优先级 1） */
    NVIC_InitStructure.NVIC_IRQChannel                   = KEY1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel                   = KEY2_IRQn;
    NVIC_Init(&NVIC_InitStructure);

    /* 6. 清掉可能残留的挂起标志，避免上电误触发 */
    EXTI_ClearITPendingBit(KEY1_EXTI_LINE);
    EXTI_ClearITPendingBit(KEY2_EXTI_LINE);
}

/**
  * @brief  EXTI0 中断服务函数：K1（PA0）
  * @note   只清标志 + 置标志，几微秒内返回
  */
void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(KEY1_EXTI_LINE) != RESET)
    {
        EXTI_ClearITPendingBit(KEY1_EXTI_LINE);

        if (KEY1_DOWN())            /* 真是按下（高电平）才上报，滤掉毛刺 */
        {
            g_key1_edge = 1;
        }
    }
}

/**
  * @brief  EXTI15_10 中断服务函数：K2（PC13）
  */
void EXTI15_10_IRQHandler(void)
{
    if (EXTI_GetITStatus(KEY2_EXTI_LINE) != RESET)
    {
        EXTI_ClearITPendingBit(KEY2_EXTI_LINE);

        if (KEY2_DOWN())
        {
            g_key2_edge = 1;
        }
    }
}

/* ============================ SOS 播放 ============================ */

/**
  * @brief  开始播放一轮 SOS
  */
static void SOS_Start(void)
{
    g_sos_on  = 1;
    g_sos_idx = 0;
    g_sos_run = 0;
    g_sos_cnt = (uint16_t)(s_SOS[0] / TICK_MS);    /* 第 0 项一定是“响” */
    BEEP_ON();
}

/**
  * @brief  停止播放，并确保引脚回到“不响”
  */
static void SOS_Stop(void)
{
    g_sos_on  = 0;
    g_sos_idx = 0;
    g_sos_cnt = 0;
    g_sos_run = 0;
    BEEP_OFF();
}

/**
  * @brief  SOS 播放任务：每 TICK_MS 调一次，走到表尾自动结束
  */
static void SOS_Task(void)
{
    int16_t  item;
    uint16_t ms;

    if (g_sos_on == 0)
    {
        return;
    }

    /* 看门狗：万一计数异常，8 秒也强制关断 */
    g_sos_run++;
    if (g_sos_run > (SOS_TIMEOUT_MS / TICK_MS))
    {
        SOS_Stop();
        return;
    }

    if (g_sos_cnt > 0)
    {
        g_sos_cnt--;
    }

    if (g_sos_cnt > 0)              /* 当前项还没走完 */
    {
        return;
    }

    g_sos_idx++;                    /* 切到下一项 */

    if (g_sos_idx >= SOS_ITEMS)     /* 整轮结束 */
    {
        SOS_Stop();
        return;
    }

    item = s_SOS[g_sos_idx];

    if (item > 0)
    {
        BEEP_ON();
        ms = (uint16_t)item;
    }
    else
    {
        BEEP_OFF();
        ms = (uint16_t)(-item);
    }

    g_sos_cnt = ms / TICK_MS;
}

/* ============================ 彩灯 ============================ */

/**
  * @brief  彩灯任务：开启后每 COLOR_MS 换一种颜色
  */
static void LED_Task(void)
{
    if (g_led_on == 0)
    {
        return;
    }

    if (g_color_tick == 0)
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
