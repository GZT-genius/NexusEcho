#include "bsp_dht11.h"

/* ==========================================================================
 * DHT11 单总线驱动实现
 *
 * 一、为什么切 GPIO 方向
 *   DHT11 只有一根 DATA 线，MCU 和传感器轮流占用这根线：
 *     发起始信号时 MCU 是"主"，要主动把线拉低，所以配成推挽输出；
 *     收应答/数据时 MCU 变成"听"，必须放开线让传感器拉，所以配成上拉输入。
 *   切换只改 GPIO 的模式位，同一根 PE6 复用，不需要额外引脚。
 *
 * 二、微秒延时从哪来
 *   单总线时序精度要到几十微秒，SysTick 的 1ms 中断完全不够用。
 *   Cortex-M3 内核自带 DWT 周期计数器（CYCCNT），一个内核时钟加 1，
 *   72MHz 下分辨率 13.9ns。用它做忙等延时，不占任何定时器，
 *   也不影响工程里已有的 SysTick 和 USART1。
 *
 * 三、时序（DHT11 数据手册）
 *   起始：MCU 拉低 >=18ms -> 释放总线 20~40us
 *   应答：DHT11 拉低 80us -> 释放 80us
 *   数据：每位先低 50us，再看高电平宽度
 *         高 26~28us 表示 0，高 70us 表示 1
 *   40 位读完约 4~5ms。
 *
 * 四、读位期间为什么要关中断
 *   判 0/1 只看高电平是 26us 还是 70us，中间插进一个中断
 *   （SysTick 1ms、USART1 接收）这一位就可能判反。
 *   所以进 40 位读取前保存 PRIMASK 并关中断，读完立刻恢复原状态，
 *   不破坏调用者原来的中断开关状态。代价是一次读取期间 SysTick
 *   会少计 4~5 次，毫秒级延时轻微滞后，换来数据可靠。
 * ========================================================================== */

/* --------------------- DWT 周期计数器与调试寄存器 --------------------- */
/* 这份 CMSIS 头文件没有 DWT 结构体，按内核手册地址直接访问 */
#define DHT11_DWT_CTRL              (*(volatile uint32_t *)0xE0001000UL)
#define DHT11_DWT_CYCCNT            (*(volatile uint32_t *)0xE0001004UL)
#define DHT11_DEMCR                 (*(volatile uint32_t *)0xE000EDFCUL)

#define DHT11_DEMCR_TRCENA          (1UL << 24)     /* 跟踪单元总开关 */
#define DHT11_DWT_CTRL_CYCCNTENA    (1UL << 0)      /* 周期计数器使能 */

/* --------------------- 关中断/开中断保护 ---------------------
 * 说明：这份 CMSIS 4.x 的 core_cm3.h 里，__get_PRIMASK / __set_PRIMASK
 * 对 armcc 是编译器内建函数，头文件只写了 extern 声明；而本工程用的是
 * AC6（armclang），它没有这两个内建，直接调用会在链接阶段报
 * "Undefined symbol __get_PRIMASK"，所以这里自己用内联汇编实现。
 * 逻辑等价：读/写 PRIMASK 特殊寄存器，用于临时屏蔽全部可屏蔽中断。
 * ----------------------------------------------------------- */
#if defined(__ARMCC_VERSION) && (__ARMCC_VERSION >= 6000000)
/* AC6（armclang）：GNU 风格内联汇编 */
static uint32_t DHT11_GetPrimask(void)
{
    uint32_t primask;
    __asm volatile ("MRS %0, primask" : "=r" (primask) :: "memory");
    return primask;
}

static void DHT11_SetPrimask(uint32_t primask)
{
    __asm volatile ("MSR primask, %0" :: "r" (primask) : "memory");
}
#else
/* AC5（armcc）与其它编译器：这两个是内建函数，直接用 */
#define DHT11_GetPrimask()          __get_PRIMASK()
#define DHT11_SetPrimask(p)         __set_PRIMASK(p)
#endif

/* ------------------------------ 时序参数 ------------------------------ */
#define DHT11_START_LOW_US          18000U  /* 起始信号拉低时间，手册要求 >=18ms */
#define DHT11_START_RELEASE_US      30U     /* 释放总线后等传感器应答 */
#define DHT11_ACK_TIMEOUT_US        120U    /* 应答低/高电平各自的最长等待 */
#define DHT11_BIT_LOW_TIMEOUT_US    90U     /* 每位起始低电平 50us，留余量 */
#define DHT11_BIT_HIGH_TIMEOUT_US   150U    /* 高电平最长 70us，留余量 */
#define DHT11_BIT1_MIN_US           40U     /* 高电平超过此值判为 1（0=27us，1=70us） */

#define DHT11_MIN_INTERVAL_MS       900U    /* 采样间隔下限。手册要求不高于 1Hz，
                                               这里留 100ms 余量：主循环按 1s 调用时
                                               不会被边界抖动误判成"读太快" */

/* ------------------------------ 模块状态 ------------------------------ */
static uint32_t s_us_ticks  = 1;    /* 1us 等于多少个内核周期 */
static uint8_t  s_dwt_ok    = 0;    /* 1 = 微秒计时可用 */
static uint8_t  s_inited    = 0;    /* 1 = 已完成初始化 */
static uint32_t s_last_cyccnt = 0;  /* 上次读取时的周期计数器快照 */
static uint8_t  s_has_last  = 0;    /* 1 = s_last_cyccnt 有效 */

/* ------------------------------ 内部函数 ------------------------------ */
static void    DHT11_DelayUs(uint32_t us);
static void    DHT11_SetPinOutput(void);
static void    DHT11_SetPinInput(void);
static uint8_t DHT11_WaitLevel(uint8_t level, uint32_t timeout_us, uint32_t *elapsed_us);

/**
  * @brief  微秒级忙等延时（基于 DWT 周期计数器）
  * @param  us: 延时的微秒数
  * @retval 无
  * @note   CYCCNT 是 32 位自由运行的计数器，72MHz 下约 59.6s 溢出一次。
  *         这里用无符号减法比较差值，回绕时结果依然正确。
  */
static void DHT11_DelayUs(uint32_t us)
{
    uint32_t start;
    uint32_t need;
    volatile uint32_t n;

    if (s_dwt_ok == 0U)
    {
        /* 兜底：计时器不可用时用空循环凑，只保证不卡死，精度不保证。
           72MHz 下每轮约 3~4 个周期，1us 按 24 次粗估。 */
        n = us * 24U;
        while (n > 0U)
        {
            n--;
        }
        return;
    }

    need  = us * s_us_ticks;
    start = DHT11_DWT_CYCCNT;

    while ((uint32_t)(DHT11_DWT_CYCCNT - start) < need)
    {
        /* 忙等，靠内核周期计数保证精度 */
    }
}

/**
  * @brief  把 PE6 切成推挽输出（MCU 主动驱动总线）
  */
static void DHT11_SetPinOutput(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    GPIO_InitStructure.GPIO_Pin   = DHT11_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_GPIO_PORT, &GPIO_InitStructure);
}

/**
  * @brief  把 PE6 切成上拉输入（MCU 放开总线，改由 DHT11 驱动）
  */
static void DHT11_SetPinInput(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    GPIO_InitStructure.GPIO_Pin   = DHT11_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_GPIO_PORT, &GPIO_InitStructure);
}

/**
  * @brief  等待总线变成指定电平，带超时
  * @param  level: 0 = 等低电平，1 = 等高电平
  * @param  timeout_us: 最长等待微秒数
  * @param  elapsed_us: 输出实际等待时长，可传 0 表示不需要
  * @retval DHT11_OK 等到了；DHT11_ERR_TIMEOUT 超时
  */
static uint8_t DHT11_WaitLevel(uint8_t level, uint32_t timeout_us, uint32_t *elapsed_us)
{
    uint32_t start = DHT11_DWT_CYCCNT;
    uint32_t limit = timeout_us * s_us_ticks;
    uint32_t used;

    while (DHT11_DATA_READ() != level)
    {
        used = (uint32_t)(DHT11_DWT_CYCCNT - start);
        if (used > limit)
        {
            if (elapsed_us != 0)
            {
                *elapsed_us = used / s_us_ticks;
            }
            return DHT11_ERR_TIMEOUT;
        }
    }

    if (elapsed_us != 0)
    {
        *elapsed_us = (uint32_t)(DHT11_DWT_CYCCNT - start) / s_us_ticks;
    }

    return DHT11_OK;
}

/**
  * @brief  DHT11 初始化：配置 PE6 并启用微秒计时
  * @param  无
  * @retval DHT11_OK 初始化成功
  *         DHT11_ERR_TIMER 内核周期计数器不可用，时序无法保证
  * @note   初始化后传感器还需要 1s 稳定时间才输出有效数据。
  */
uint8_t DHT11_Init(void)
{
    uint32_t cnt;

    /* 开 GPIOE 时钟 */
    RCC_APB2PeriphClockCmd(DHT11_GPIO_CLK, ENABLE);

    /* 总线空闲状态：MCU 输出高电平。DHT11 的 DATA 是开漏，不会冲突 */
    DHT11_SetPinOutput();
    DHT11_DATA_HIGH();

    /* 打开 DWT 周期计数器做微秒基准 */
    DHT11_DEMCR      |= DHT11_DEMCR_TRCENA;
    DHT11_DWT_CYCCNT  = 0;
    DHT11_DWT_CTRL   |= DHT11_DWT_CTRL_CYCCNTENA;

    s_us_ticks = SystemCoreClock / 1000000UL;   /* 72MHz -> 72 */
    if (s_us_ticks == 0U)
    {
        s_us_ticks = 1U;
    }

    /* 自检：计数器必须真的在走，否则后面时序全不可信 */
    cnt = DHT11_DWT_CYCCNT;
    DHT11_DelayUs(50);
    s_dwt_ok = (DHT11_DWT_CYCCNT != cnt) ? 1U : 0U;

    s_inited     = (s_dwt_ok != 0U) ? 1U : 0U;
    s_has_last   = 0;
    s_last_cyccnt = 0;

    return (s_dwt_ok != 0U) ? DHT11_OK : DHT11_ERR_TIMER;
}

/**
  * @brief  读一次温湿度（发起始信号 + 收 40 位 + 校验）
  * @param  data: 读取结果，见 DHT11_Data_t
  * @retval DHT11_OK           成功，数据已通过校验
  *         DHT11_ERR_PARAM    入参为空
  *         DHT11_ERR_TIMER    微秒计时不可用
  *         DHT11_ERR_TOO_FAST 距上次读取不足 1s
  *         DHT11_ERR_NO_ACK   没收到应答，检查接线/供电/上电是否满 1s
  *         DHT11_ERR_TIMEOUT  读位过程中超时
  *         DHT11_ERR_CHECKSUM 校验和不符，本次数据不可信
  */
uint8_t DHT11_Read(DHT11_Data_t *data)
{
    uint8_t  buf[5];
    uint8_t  status = DHT11_OK;
    uint8_t  i;
    uint8_t  bit;
    uint32_t high_us;
    uint32_t primask;
    uint32_t now;
    uint32_t gap_cycles;

    if (data == 0)
    {
        return DHT11_ERR_PARAM;
    }

    if (s_inited == 0U)
    {
        /* 允许用户忘记初始化，这里补一次，失败直接报计时器问题 */
        if (DHT11_Init() != DHT11_OK)
        {
            return DHT11_ERR_TIMER;
        }
    }

    /* ---------------- 速率保护：两次读取至少隔 1s ---------------- */
    /* 用周期计数器算间隔，1s = SystemCoreClock 个周期，
       远小于 CYCCNT 约 59.6s 的回绕周期，差值比较是安全的。 */
    now = DHT11_DWT_CYCCNT;
    if (s_has_last != 0U)
    {
        gap_cycles = (uint32_t)(now - s_last_cyccnt);
        if (gap_cycles < (DHT11_MIN_INTERVAL_MS * (SystemCoreClock / 1000UL)))
        {
            return DHT11_ERR_TOO_FAST;
        }
    }

    buf[0] = 0;
    buf[1] = 0;
    buf[2] = 0;
    buf[3] = 0;
    buf[4] = 0;

    /* ---------------- 第一步：MCU 发起始信号 ---------------- */
    DHT11_SetPinOutput();
    DHT11_DATA_LOW();
    DHT11_DelayUs(DHT11_START_LOW_US);      /* 拉低 18ms，通知传感器准备 */

    DHT11_DATA_HIGH();
    DHT11_DelayUs(DHT11_START_RELEASE_US);  /* 释放总线，等传感器拉低应答 */
    DHT11_SetPinInput();                    /* 放开总线，交给 DHT11 驱动 */

    /* ---------------- 第二步：等应答 + 逐位读 40 位 ---------------- */
    /* 这段到读完为止不能被中断打断，先存下原中断状态 */
    primask = DHT11_GetPrimask();
    DHT11_SetPrimask(1U);

    /* DHT11 应答：先拉低 80us */
    if (DHT11_WaitLevel(0U, DHT11_ACK_TIMEOUT_US, 0) != DHT11_OK)
    {
        status = DHT11_ERR_NO_ACK;
        goto dht11_exit;
    }

    /* DHT11 应答：再释放 80us */
    if (DHT11_WaitLevel(1U, DHT11_ACK_TIMEOUT_US, 0) != DHT11_OK)
    {
        status = DHT11_ERR_NO_ACK;
        goto dht11_exit;
    }

    /* 40 位数据，每位都是"低 50us + 高 26/70us" */
    for (i = 0U; i < 40U; i++)
    {
        /* 等这一位的起始低电平出现 */
        if (DHT11_WaitLevel(0U, DHT11_BIT_LOW_TIMEOUT_US, 0) != DHT11_OK)
        {
            status = DHT11_ERR_TIMEOUT;
            goto dht11_exit;
        }

        /* 低电平结束，高电平开始 */
        if (DHT11_WaitLevel(1U, DHT11_BIT_LOW_TIMEOUT_US, 0) != DHT11_OK)
        {
            status = DHT11_ERR_TIMEOUT;
            goto dht11_exit;
        }

        /* 量高电平持续多久：长的是 1，短的是 0 */
        high_us = 0;
        if (DHT11_WaitLevel(0U, DHT11_BIT_HIGH_TIMEOUT_US, &high_us) != DHT11_OK)
        {
            status = DHT11_ERR_TIMEOUT;
            goto dht11_exit;
        }

        bit = (high_us > DHT11_BIT1_MIN_US) ? 1U : 0U;

        /* 高位在前，一个字节一个字节拼 */
        buf[i / 8U] = (uint8_t)((buf[i / 8U] << 1) | bit);
    }

dht11_exit:
    /* 恢复中断状态，不改变调用者原来的设置 */
    DHT11_SetPrimask(primask);

    /* 读完把总线放回空闲高电平 */
    DHT11_SetPinOutput();
    DHT11_DATA_HIGH();

    /* 无论成功失败都记下时间戳，避免失败后疯狂重试 */
    s_last_cyccnt = DHT11_DWT_CYCCNT;
    s_has_last    = 1;

    if (status != DHT11_OK)
    {
        return status;
    }

    /* ---------------- 第三步：校验 ---------------- */
    if ((uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]) != buf[4])
    {
        return DHT11_ERR_CHECKSUM;
    }

    data->humi_int = buf[0];
    data->humi_dec = buf[1];
    data->temp_int = buf[2];
    data->temp_dec = buf[3];
    data->checksum = buf[4];

    return DHT11_OK;
}

/**
  * @brief  只要整数温湿度的简化接口
  * @param  temp: 输出温度，单位 ℃（DHT11 量程 0~50，uint8_t 足够）
  * @param  humi: 输出湿度，单位 %RH（0~100）
  * @retval DHT11_OK 成功；其他值为失败原因
  */
uint8_t DHT11_ReadTempHumi(uint8_t *temp, uint8_t *humi)
{
    DHT11_Data_t data;
    uint8_t      status;

    if ((temp == 0) || (humi == 0))
    {
        return DHT11_ERR_PARAM;
    }

    status = DHT11_Read(&data);
    if (status != DHT11_OK)
    {
        return status;
    }

    *temp = data.temp_int;
    *humi = data.humi_int;

    return DHT11_OK;
}

/**
  * @brief  把返回值翻成可打印的英文短语，方便串口调试
  * @param  err: DHT11_Read 的返回值
  * @retval 静态字符串
  */
const char *DHT11_ErrString(uint8_t err)
{
    switch (err)
    {
        case DHT11_OK:            return "OK";
        case DHT11_ERR_PARAM:     return "bad param";
        case DHT11_ERR_NO_ACK:    return "no ack (check wiring / power)";
        case DHT11_ERR_TIMEOUT:   return "bit timeout";
        case DHT11_ERR_CHECKSUM:  return "checksum error";
        case DHT11_ERR_TIMER:     return "us timer unavailable";
        case DHT11_ERR_TOO_FAST:  return "too fast (<1s since last read)";
        default:                  return "unknown error";
    }
}

/*********************************************END OF FILE**********************/
