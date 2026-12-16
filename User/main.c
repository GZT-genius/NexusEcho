#include "stm32f10x.h"
#include "bsp_beep.h"
#include "bsp_led.h"
#include "bsp_dht11.h"

/* ==========================================================================
 * STM32F103ZE（野火指南者）SysTick 精准 500ms 时基 + USART1 上位机指令控制
 *
 * 一、精准 500ms 时基
 *   SysTick 配置成 1ms 中断：reload = SystemCoreClock / 1000 = 72000 - 1。
 *   SysTick 是 24 位递减计数器，72MHz 下单次最大只能定时约 233ms，
 *   装不下 500ms 所需的 36,000,000 个时钟，所以 500ms 必须由 1ms 中断累加。
 *   中断里累加器到点是「减 500」而不是「清零」，多出的余数留给下一轮，
 *   因此长时间运行不会累积误差，500ms 周期始终锁定在 SysTick 节拍上。
 *   原来的 Delay_ms 忙等 SysTick 的 COUNTFLAG，会把串口发送耗时也算进延时，
 *   周期被越拖越长；现在整条链路全部中断驱动，主循环不再忙等。
 *   周期事件用计数器累加，主循环只读不写：Cortex-M3 上 32 位对齐读是原子的，
 *   所以既不丢周期，也不需要关中断做临界区。
 *
 * 二、蜂鸣器 SOS 求救信号（沿用原实现，音序与节奏一个字都没改）
 *   原来是一套「平铺音序表 + 每 10ms 推进一格」的非阻塞状态机，
 *   本版把 SOS_Start / SOS_Stop / SOS_Task 三个函数和音序表 s_SOS[]
 *   原样搬过来，只把触发源从 KEY1 按键换成串口指令 3。
 *   仍然由 10ms 节拍驱动，而音序表里 150 / 450 / 1050 都是 10 的整数倍，
 *   所以节奏与原来逐拍一致：嘀嘀嘀 嗒嗒嗒 嘀嘀嘀，播完一轮自动停。
 *   SOS 期间蜂鸣器引脚只由状态机接管，Period_Task 绝不插手，
 *   避免两处同时写 PA8 互相打架。
 *
 * 三、上位机指令（USART1，115200 8-N-1，单字符即时生效，无需回车）
 *   1 = 七色灯亮：每 500ms 换一色，红→黄→绿→青→蓝→紫→白循环
 *   2 = 七色灯灭：停止换色并熄灭
 *   3 = 蜂鸣器响应：立即播一轮 SOS 求救信号（等同于原来按 KEY1）
 *   4 = 蜂鸣器关闭：立刻中止 SOS，引脚回到不响
 *   0 = 关闭全部系统：灯灭 + 蜂鸣器停
 *   收包用环形队列，连续快按或一次粘贴多个字符都不会丢指令。
 *
 * 四、硬件依据（野火指南者原理图 2020-05-06）
 *   串口   CH340 与 PA9(TXD)/PA10(RXD) 相连，板上 USB 直接枚举成串口
 *   七色灯 PB5=红(470R) / PB0=绿(330R) / PB1=蓝(100R)，共阳统一接 3V3，
 *          对应 IO 输出低电平该路才亮；红绿蓝三路透色任意组合共 7 色
 *   蜂鸣器 PA8 --R19 1K--> Q4(NPN) 基极，有源蜂鸣器 BEEP1 另一端接 3V3，
 *          PA8 高电平 Q4 导通则鸣叫，低电平停止
 * ========================================================================== */

/* ------------------------------ 可调参数 ------------------------------ */
#define BAUDRATE        115200      /* 波特率，需与上位机串口助手一致 */
#define TICK_HZ         1000        /* SysTick 中断频率：1000Hz = 1ms 一次 */
#define PERIOD_MS       500         /* 彩灯主周期：500ms */
#define TICK_MS         10          /* SOS 状态机推进节拍，沿用原设计的 10ms */
#define COLOR_NUM       7           /* 红绿蓝三路透色可组合出 7 种颜色 */
#define RX_FIFO_SIZE    16          /* 串口指令队列深度，2 的幂 */
#define SOS_TIMEOUT_MS  8000        /* 看门狗：一轮 SOS 最多允许播多久 */
#define SOS_LOOP        0           /* 0=按 3 播一轮(原行为)；1=开启后循环播 */
#define SHOW_BANNER     1           /* 1=上电打印提示信息 */

/* ------------------------- SysTick 共享变量（中断写） ------------------ */
static volatile uint32_t s_tick_ms       = 0;   /* 上电以来的毫秒数 */
static volatile uint32_t s_ms_acc        = 0;   /* 凑 500ms 用的累加器 */
static volatile uint32_t s_period_events = 0;   /* 已完成的 500ms 周期个数 */
static volatile uint8_t  s_ms10_acc      = 0;   /* 凑 10ms 用的累加器 */
static volatile uint32_t s_tick10_events = 0;   /* 已完成的 10ms 节拍个数 */

/* --------------------- USART1 接收环形队列（中断写 head） ---------------- */
static volatile uint8_t  s_rx_fifo[RX_FIFO_SIZE];
static volatile uint8_t  s_rx_head = 0;         /* 只有中断改 */
static volatile uint8_t  s_rx_tail = 0;         /* 只有主循环改 */

/* ------------------------------ 本机状态 ------------------------------ */
static uint32_t s_last_period = 0;              /* 主循环已处理到的周期数 */
static uint32_t s_last_tick10 = 0;              /* 主循环已处理到的 10ms 节拍 */
static uint8_t  s_led_run     = 0;              /* 1 = 七色灯循环中 */
static uint8_t  s_color_idx   = 0;              /* 当前颜色序号 */
static uint8_t  s_beep_on     = 0;              /* 1 = 蜂鸣器响应已开启 */
static uint8_t  s_dht_div     = 0;              /* DHT11 分频计数：2 x 500ms = 1s */              /* 1 = 蜂鸣器响应已开启 */

/* SOS 状态机变量（沿用原命名） */
static uint8_t  g_sos_on   = 0;    /* 1 = 正在播 SOS */
static uint8_t  g_sos_idx  = 0;    /* 当前走到音序表第几项 */
static uint16_t g_sos_cnt  = 0;    /* 当前项还剩多少拍 */
static uint16_t g_sos_run  = 0;    /* 本轮已走过的拍数，给看门狗用 */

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

static const RGB_TypeDef s_Rainbow[COLOR_NUM] =
{
    {1, 0, 0},  /* 红 */
    {1, 1, 0},  /* 黄 */
    {0, 1, 0},  /* 绿 */
    {0, 1, 1},  /* 青 */
    {0, 0, 1},  /* 蓝 */
    {1, 0, 1},  /* 紫 */
    {1, 1, 1}   /* 白 */
};

static void    SysTick_1ms_Init(void);
static void    UART1_Init(void);
static void    UART_SendChar(char ch);
static void    UART_SendString(const char *str);
static uint8_t UART_ReadChar(char *ch);
static void    Handle_Command(char ch);
static void    Period_Task(void);
static void    UART_SendUInt(uint8_t val);
static void    DHT11_Report(void);
static void    LED_Show(uint8_t idx);
static void    SOS_Start(void);
static void    SOS_Stop(void);
static void    SOS_Task(void);

/**
  * @brief  主函数
  */
int main(void)
{
    char ch;

    BEEP_Init();            /* PA8 推挽输出，默认低电平，蜂鸣器不响 */
    LED_Init();             /* PB5/PB0/PB1 推挽输出，七色全灭 */
    DHT11_Init();           /* PE6 单总线，打开 DWT 微秒计时 */
    UART1_Init();           /* USART1 115200，开 RXNE 中断 */
    SysTick_1ms_Init();     /* SysTick 1ms 中断，累加出精准的 500ms */

#if SHOW_BANNER
    UART_SendString("\r\n=== STM32F103 | SysTick 500ms tick + USART1 control ===\r\n");
    UART_SendString("1:LED ON(7 colors / 500ms)  2:LED OFF  3:SOS  4:BEEP OFF  0:ALL OFF\r\n");
#endif

    while (1)
    {
        /* 串口指令：随到随处理，不受 500ms 周期影响 */
        while (UART_ReadChar(&ch) != 0)
        {
            Handle_Command(ch);
        }

        /* 10ms 节拍：推进 SOS 状态机（原设计就是每 10ms 走一格） */
        if (s_tick10_events != s_last_tick10)
        {
            s_last_tick10 = s_tick10_events;

            SOS_Task();

#if SOS_LOOP
            if (s_beep_on != 0 && g_sos_on == 0)
            {
                SOS_Start();            /* 循环模式：一轮播完立刻接下一轮 */
            }
#endif
        }

        /* 500ms 周期任务：只与中断维护的计数器比较，主循环不写共享变量。
           若某次被串口打印拖长而欠下多个周期，这里只补做一次，
           下一次仍对齐 SysTick 的整数倍节拍，不会整体漂移。 */
        if (s_period_events != s_last_period)
        {
            s_last_period = s_period_events;

            Period_Task();
        }
    }
}

/* ============================ 时基 ============================ */

/**
  * @brief  SysTick 初始化为 1ms 中断
  * @note   SysTick_Config 内部已使能中断、选用内核时钟(HCLK=72MHz)
  *         并把 SysTick 优先级设为最低，因此不会抢占 USART1 中断，
  *         串口收包不会因时基中断而丢字节。
  */
static void SysTick_1ms_Init(void)
{
    if (SysTick_Config(SystemCoreClock / TICK_HZ) != 0)
    {
        while (1);      /* reload 超出 24 位范围，说明系统时钟配置异常 */
    }
}

/**
  * @brief  1ms 节拍，由本文件下方的 SysTick_Handler 调用
  * @param  无
  * @retval 无
  */
void SysTick_UserTick(void)
{
    s_tick_ms++;

    if (++s_ms_acc >= PERIOD_MS)
    {
        s_ms_acc -= PERIOD_MS;          /* 保留余数，周期长期不漂移 */
        s_period_events++;
    }

    if (++s_ms10_acc >= TICK_MS)
    {
        s_ms10_acc -= TICK_MS;          /* 同样保留余数 */
        s_tick10_events++;
    }
}

/**
  * @brief  读取上电以来的毫秒数（供扩展计时使用）
  * @param  无
  * @retval 毫秒计数
  */
uint32_t Get_Tick_ms(void)
{
    return s_tick_ms;
}

/* ============================ 业务处理 ============================ */

/**
  * @brief  处理上位机下发的一条指令
  * @param  ch: '0'~'4'
  * @retval 无
  */
static void Handle_Command(char ch)
{
    switch (ch)
    {
        case '1':                       /* 七色灯亮 */
            s_led_run   = 1;
            s_color_idx = 0;
            LED_Show(s_color_idx);
            UART_SendString("\r\n[OK] 1 LED ON  : 7 colors, 500ms each\r\n");
            break;

        case '2':                       /* 七色灯灭 */
            s_led_run = 0;
            LED_Off();
            UART_SendString("\r\n[OK] 2 LED OFF\r\n");
            break;

        case '3':                       /* 蜂鸣器响应：播一轮 SOS */
            s_beep_on = 1;
            SOS_Start();
            UART_SendString("\r\n[OK] 3 BEEP ON  : SOS playing\r\n");
            break;

        case '4':                       /* 蜂鸣器关闭：中止 SOS */
            s_beep_on = 0;
            SOS_Stop();
            UART_SendString("\r\n[OK] 4 BEEP OFF\r\n");
            break;

        case '0':                       /* 关闭全部系统 */
            s_led_run = 0;
            s_beep_on = 0;
            SOS_Stop();
            LED_Off();
            UART_SendString("\r\n[OK] 0 ALL OFF : led + beep released\r\n");
            break;

        case '\r':                      /* 上位机若勾选「发送回车」， */
        case '\n':                      /* 回车换行只是结束符，忽略即可 */
        case ' ':
        case '\t':
            break;

        default:
            UART_SendString("\r\n[??] unknown cmd, use 0 / 1 / 2 / 3 / 4\r\n");
            break;
    }
}

/**
  * @brief  500ms 周期任务：只管彩灯，蜂鸣器全权交给 SOS 状态机
  * @param  无
  * @retval 无
  */
static void Period_Task(void)
{
    if (s_led_run != 0)                     /* 七色灯按 500ms 精确换色 */
    {
        s_color_idx++;
        if (s_color_idx >= COLOR_NUM)
        {
            s_color_idx = 0;
        }

        LED_Show(s_color_idx);
    }

    /* 每 2 个 500ms 周期读一次：DHT11 采样率不能高于 1Hz */
    s_dht_div++;
    if (s_dht_div >= 2U)
    {
        s_dht_div = 0;
        DHT11_Report();
    }
}

/**
  * @brief  按色表显示一种颜色
  * @param  idx: 颜色序号 0~6
  * @retval 无
  */
static void LED_Show(uint8_t idx)
{
    if (idx >= COLOR_NUM)
    {
        idx = 0;
    }

    LED_SetColor(s_Rainbow[idx].r, s_Rainbow[idx].g, s_Rainbow[idx].b);
}

/* ====================== SOS 播放（原实现，未改动） ====================== */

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

/* ============================ 串口 ============================ */

/**
  * @brief  USART1 初始化：PA9 TX / PA10 RX，115200 8-N-1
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
  * @brief  从接收队列取一个字符
  * @param  ch: 取出字符的存放地址
  * @retval 1 = 取到一个字符，0 = 队列已空
  */
static uint8_t UART_ReadChar(char *ch)
{
    if (s_rx_tail == s_rx_head)
    {
        return 0;
    }

    *ch       = (char)s_rx_fifo[s_rx_tail];
    s_rx_tail = (uint8_t)((s_rx_tail + 1) % RX_FIFO_SIZE);

    return 1;
}

/* ============================ 中断服务函数 ============================ */

/**
  * @brief  SysTick 中断服务函数（1ms 一次）
  * @note   本工程未把 User/stm32f10x_it.c 加入编译清单，startup_stm32f10x_hd.s
  *         里的 SysTick_Handler 是弱定义且内部是死循环，所以这里必须给出强定义，
  *         否则一使能 SysTick 中断就会立刻卡在启动文件里。
  *         同理，USART1_IRQHandler 也必须写在本文件（见下方）。
  *         若以后把 stm32f10x_it.c 加入工程，请删除本函数以免重复定义。
  */
void SysTick_Handler(void)
{
    SysTick_UserTick();
}

/**
  * @brief  USART1 接收中断：把字符压入环形队列，满队列时丢弃最新字节
  */
void USART1_IRQHandler(void)
{
    uint8_t next;
    uint8_t data;

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        data = (uint8_t)USART_ReceiveData(USART1);   /* 读 DR 同时清 RXNE */

        next = (uint8_t)((s_rx_head + 1) % RX_FIFO_SIZE);

        if (next != s_rx_tail)              /* 队列未满才入队 */
        {
            s_rx_fifo[s_rx_head] = data;
            s_rx_head            = next;
        }
    }

    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART1);    /* 清溢出标志，防止收包卡死 */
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
  * @brief  发送字符串（ASCII，提示与指令应答用）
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
  * @brief  串口输出一个 0~255 的无符号整数，避免引入 printf 增加体积
  * @param  val: 待输出的数值
  * @retval 无
  */
static void UART_SendUInt(uint8_t val)
{
    char    buf[3];
    uint8_t n = 0;
    uint8_t i;

    if (val >= 100U)
    {
        buf[n++] = (char)('0' + (val / 100U));
        buf[n++] = (char)('0' + ((val / 10U) % 10U));
        buf[n++] = (char)('0' + (val % 10U));
    }
    else if (val >= 10U)
    {
        buf[n++] = (char)('0' + (val / 10U));
        buf[n++] = (char)('0' + (val % 10U));
    }
    else
    {
        buf[n++] = (char)('0' + val);
    }

    i = 0;
    while (i < n)                   /* 正向发：buf[0] 是最高位 */
    {
        UART_SendChar(buf[i]);
        i++;
    }
}

/**
  * @brief  读一次 DHT11 并把结果打到串口，失败时打印原因
  * @param  无
  * @retval 无
  */
static void DHT11_Report(void)
{
    DHT11_Data_t data;
    uint8_t      status;

    status = DHT11_Read(&data);

    if (status != DHT11_OK)
    {
        UART_SendString("\r\n[DHT11] read fail: ");
        UART_SendString(DHT11_ErrString(status));
        UART_SendString("\r\n");
        return;
    }

    UART_SendString("\r\n[DHT11] Temp=");
    UART_SendUInt(data.temp_int);
    UART_SendString(".");
    UART_SendUInt(data.temp_dec);
    UART_SendString(" C   Humi=");
    UART_SendUInt(data.humi_int);
    UART_SendString(".");
    UART_SendUInt(data.humi_dec);
    UART_SendString(" %RH\r\n");
}

/*********************************************END OF FILE**********************/
