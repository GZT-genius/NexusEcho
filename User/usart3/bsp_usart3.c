#include "bsp_usart3.h"
#include "FreeRTOS.h"
#include "task.h"

/* 环形接收缓冲：中断写入 s_rx_head，任务读取 s_rx_tail */
static uint8_t           s_rx_buf[USART3_RX_BUFFER_SIZE];
static volatile uint16_t s_rx_head = 0U;
static volatile uint16_t s_rx_tail = 0U;
static volatile uint32_t s_rx_overflow = 0U;

void USART3_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_rx_overflow = 0U;

    /* USART3 在 APB1，GPIOB 在 APB2 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* PB10: USART3_TX 复用推挽输出 */
    GPIO_InitStructure.GPIO_Pin   = USART3_TX_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(USART3_TX_PORT, &GPIO_InitStructure);

    /* PB11: USART3_RX 上拉输入（空闲高电平，避免悬空噪声） */
    GPIO_InitStructure.GPIO_Pin  = USART3_RX_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(USART3_RX_PORT, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = baudrate;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART3, &USART_InitStructure);

    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

    /* 抢占优先级 6：与 USART1 一致，若中断里以后要加 FromISR API 也满足 >=5 */
    NVIC_InitStructure.NVIC_IRQChannel                   = USART3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 6;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART3, ENABLE);
}

void USART3_SendByte(uint8_t data)
{
    while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET);
    USART_SendData(USART3, (uint16_t)data);
}

void USART3_Send(const uint8_t *buf, uint16_t len)
{
    uint16_t i;

    if (buf == 0)
    {
        return;
    }
    for (i = 0U; i < len; i++)
    {
        USART3_SendByte(buf[i]);
    }
}

void USART3_SendString(const char *str)
{
    if (str == 0)
    {
        return;
    }
    while (*str != '\0')
    {
        USART3_SendByte((uint8_t)*str);
        str++;
    }
}

uint16_t USART3_Available(void)
{
    uint16_t head = s_rx_head;
    uint16_t tail = s_rx_tail;

    if (head >= tail)
    {
        return (uint16_t)(head - tail);
    }
    return (uint16_t)(USART3_RX_BUFFER_SIZE - tail + head);
}

uint8_t USART3_ReadByte(uint8_t *data)
{
    uint16_t tail;

    if (data == 0)
    {
        return 0U;
    }
    tail = s_rx_tail;
    if (tail == s_rx_head)
    {
        return 0U;
    }
    *data = s_rx_buf[tail];
    s_rx_tail = (uint16_t)((tail + 1U) & USART3_RX_BUFFER_MASK);
    return 1U;
}

uint8_t USART3_LineAvailable(void)
{
    uint16_t tail = s_rx_tail;
    uint16_t head = s_rx_head;

    while (tail != head)
    {
        if (s_rx_buf[tail] == (uint8_t)'\n')
        {
            return 1U;
        }
        tail = (uint16_t)((tail + 1U) & USART3_RX_BUFFER_MASK);
    }
    return 0U;
}

uint16_t USART3_Read(uint8_t *buf, uint16_t max_len)
{
    uint16_t n = 0U;

    if (buf == 0)
    {
        return 0U;
    }
    while ((n < max_len) && (USART3_ReadByte(&buf[n]) != 0U))
    {
        n++;
    }
    return n;
}

int32_t USART3_ReadLine(char *buf, uint16_t max_len, uint32_t timeout_ms)
{
    uint16_t   pos = 0U;
    uint8_t    ch;
    uint8_t    overflow = 0U;
    TickType_t start;

    if ((buf == 0) || (max_len < 2U))
    {
        return -2;
    }
    buf[0] = '\0';
    start = xTaskGetTickCount();

    for (;;)
    {
        if (USART3_ReadByte(&ch) != 0U)
        {
            if (ch == '\n')
            {
                break;                  /* 一行结束 */
            }
            if (ch != '\r')
            {
                if (pos < (uint16_t)(max_len - 1U))
                {
                    buf[pos] = (char)ch;
                    pos++;
                }
                else
                {
                    overflow = 1U;      /* 超长，丢弃本行多余字符，继续读到换行 */
                }
            }
        }
        else
        {
            if (timeout_ms == 0U)
            {
                buf[pos] = '\0';
                return -1;
            }
            if ((uint32_t)(xTaskGetTickCount() - start) >= (uint32_t)pdMS_TO_TICKS(timeout_ms))
            {
                buf[pos] = '\0';
                return -1;
            }
            vTaskDelay(1);              /* 让出 CPU，等下一个字节/节拍 */
        }
    }

    buf[pos] = '\0';
    if (overflow != 0U)
    {
        return -2;
    }
    return (int32_t)pos;
}

void USART3_ClearRx(void)
{
    uint8_t dummy;

    while (USART3_ReadByte(&dummy) != 0U)
    {
    }
}

uint32_t USART3_GetOverflowCount(void)
{
    return s_rx_overflow;
}

/**
  * @brief  USART3 接收中断：字节写入环形缓冲；溢出/帧错误只清标志不阻塞
  */
void USART3_IRQHandler(void)
{
    uint8_t  data;
    uint16_t next;

    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
    {
        data = (uint8_t)USART_ReceiveData(USART3);   /* 读 DR 同时清 RXNE */
        next = (uint16_t)((s_rx_head + 1U) & USART3_RX_BUFFER_MASK);
        if (next != s_rx_tail)
        {
            s_rx_buf[s_rx_head] = data;
            s_rx_head = next;
        }
        else
        {
            s_rx_overflow++;
        }
    }

    if (USART_GetFlagStatus(USART3, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART3);             /* 清溢出标志 */
    }
}
