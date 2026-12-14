#include "stm32f10x.h"
#include "bsp_beep.h"
#include "bsp_led.h"

/* ==========================================================================
 * 串口接收 + 纯字符返回（一次发送只回最后一个字符）
 *
 *   串口参数：USART1，PA9(TX) / PA10(RX)，115200，8 位数据，无校验，1 位停止
 *
 *   行为：
 *     电脑发 "123"，接收区只出现：  3
 *     电脑发 "A"，接收区只出现：    A
 *     不打印 "RX:"，不打印引号，不打印编码，不加任何说明文字
 *     一串数据只响应一次，响应的是这串里的最后一个字符
 *
 *   上电提示：由 SHOW_BANNER 控制，默认为 1，MCU 复位/上电后立即打印三行说明
 *
 * 实现思路：
 *   ISR 每收到一个字节就覆盖 s_last_ch（天然只保留最后一个），并置 s_rx_new；
 *   主循环看到 s_rx_new 就重置空闲计时器；
 *   连续 IDLE_MS 没有新数据，说明这一串结束，才把最后那个字符发回电脑。
 *
 * 硬件（依据野火指南者原理图 2020-05-06）：
 *   串口   CH340 的 TXD -> PA10，RXD -> PA9
 *   蜂鸣器 PA8，Q4 为 NPN，高电平响（本程序只初始化成“不响”）
 *   彩灯   红 PB5 / 绿 PB0 / 蓝 PB1，共阳极（本程序初始化成全灭）
 * ========================================================================== */

/* ------------------------------ 可调参数 ------------------------------ */
#define BAUDRATE        115200  /* 波特率，必须和串口助手一致 */
#define TICK_MS         5       /* 空闲检测的时间片，5ms */
#define IDLE_MS         50      /* 连续这么久没有新数据，就认为一串发完了 */
#define IDLE_TICKS      (IDLE_MS / TICK_MS)

#define REPLY_NEWLINE   0       /* 1 = 回完字符再补一个回车换行；0 = 只回字符 */
#define SHOW_BANNER     1       /* 1 = 上电打印提示；0 = 上电安静，只回数据 */

/* 中断写、主循环读，必须 volatile */
static volatile char    s_last_ch = 0;      /* 始终保存“最新收到”的那个字符 */
static volatile uint8_t s_rx_new  = 0;      /* 1 = 收到了新数据 */

static char     s_reply_ch    = 0;          /* 待返回的字符（一串里的最后一个） */
static uint8_t  s_has_pending = 0;          /* 1 = 有一串数据等着返回 */
static uint16_t s_idle_ticks  = 0;          /* 空闲计时 */

static void    Delay_ms(uint32_t ms);
static void    UART1_Init(void);
static void    UART_SendChar(char ch);
static void    UART_SendString(const char *str);

/**
  * @brief  主函数
  */
int main(void)
{
    BEEP_Init();            /* PA8 低电平 -> 蜂鸣器不响 */
    LED_Init();             /* 三色全灭 */
    UART1_Init();           /* USART1 115200，开接收中断 */

#if SHOW_BANNER
    UART_SendString("\r\n=== STM32F103 USART1 RXNE interrupt echo ===\r\n");
    UART_SendString("Baud 115200 8-N-1. Type a char, MCU echoes it.\r\n");
    UART_SendString("Ready.\r\n");
#endif

    while (1)
    {
        if (s_rx_new != 0)                  /* 来了新数据 */
        {
            s_rx_new = 0;

            s_reply_ch    = s_last_ch;      /* 覆盖旧值：永远只留最后一个 */
            s_has_pending = 1;
            s_idle_ticks  = 0;              /* 重新开始计时 */
        }
        else if (s_has_pending != 0)        /* 有数据待返回，且没有新数据进来 */
        {
            s_idle_ticks++;

            if (s_idle_ticks >= IDLE_TICKS) /* 空闲够久 = 这一串结束了 */
            {
                UART_SendChar(s_reply_ch);  /* 只把这一个字符发回去 */

#if REPLY_NEWLINE
                UART_SendChar('\r');
                UART_SendChar('\n');
#endif

                s_has_pending = 0;
                s_idle_ticks  = 0;
            }
        }

        Delay_ms(TICK_MS);
    }
}

/* ============================ 串口 ============================ */

/**
  * @brief  USART1 初始化
  */
static void UART1_Init(void)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = BAUDRATE;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART1, ENABLE);
}

/**
  * @brief  USART1 中断：每收到一个字节就覆盖保存，天然只保留最后一个
  */
void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        s_last_ch = (char)USART_ReceiveData(USART1);   /* 覆盖，旧的自动丢弃 */
        s_rx_new  = 1;

        USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }

    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART1);
    }
}

/**
  * @brief  发送一个字符
  */
static void UART_SendChar(char ch)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    USART_SendData(USART1, (uint16_t)ch);
}

/**
  * @brief  发送字符串（仅上电提示用，默认不调用）
  */
static void UART_SendString(const char *str)
{
    while (*str != '\0')
    {
        UART_SendChar(*str);
        str++;
    }
}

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