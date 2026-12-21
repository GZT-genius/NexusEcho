#include "bsp_tpad.h"
#include "stm32f10x.h"
#include "FreeRTOS.h"
#include "task.h"

/* TIM5 预分频 47：72MHz / 48 = 1.5MHz，计数分辨率 0.667us
 * 指南者空载捕获值约 218，门限 100（参考野火官方例程） */
#define TPAD_TIM          TIM5
#define TPAD_PRESCALER    47U
#define TPAD_ARR          0xFFFFU
#define TPAD_GATE_VAL     100U
#define TPAD_RELEASE_VAL  50U
#define TPAD_TIMEOUT_LIM  (TPAD_ARR - 500U)
#define TPAD_DEFAULT_FALLBACK  218U

static uint16_t s_tpad_base = TPAD_DEFAULT_FALLBACK;

static void TPAD_Reset(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* 推挽输出低电平，给电容按键放电 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    GPIO_ResetBits(GPIOA, GPIO_Pin_1);

    vTaskDelay(pdMS_TO_TICKS(2));       /* 2ms 足够放完电 */

    TIM_SetCounter(TPAD_TIM, 0U);
    TIM_ClearFlag(TPAD_TIM, TIM_FLAG_Update);
    TIM_ClearFlag(TPAD_TIM, TIM_FLAG_CC2);

    /* 改为浮空输入，电容通过 R20 开始充电，TIM5_CH2 捕获上升沿 */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
}

static uint16_t TPAD_GetVal(void)
{
    uint16_t count;

    TPAD_Reset();

    while (TIM_GetFlagStatus(TPAD_TIM, TIM_FLAG_CC2) == RESET)
    {
        count = (uint16_t)TIM_GetCounter(TPAD_TIM);
        if (count > TPAD_TIMEOUT_LIM)
        {
            return count;               /* 超时返回当前计数值 */
        }
    }

    return (uint16_t)TIM_GetCapture2(TPAD_TIM);
}

static uint8_t TPAD_IsPressedVal(uint16_t v)
{
    return (uint8_t)((v > (uint16_t)(s_tpad_base + TPAD_GATE_VAL)) && (v < 5000U));
}

void TPAD_Init(void)
{
    GPIO_InitTypeDef        GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_ICInitTypeDef       TIM_ICInitStructure;
    uint16_t v[5];
    uint16_t tmp;
    uint8_t  i, j;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPD;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    TIM_TimeBaseStructure.TIM_Period        = TPAD_ARR;
    TIM_TimeBaseStructure.TIM_Prescaler     = TPAD_PRESCALER;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(TPAD_TIM, &TIM_TimeBaseStructure);

    TIM_ICInitStructure.TIM_Channel     = TIM_Channel_2;
    TIM_ICInitStructure.TIM_ICPolarity  = TIM_ICPolarity_Rising;
    TIM_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI;
    TIM_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    TIM_ICInitStructure.TIM_ICFilter    = 3U;
    TIM_ICInit(TPAD_TIM, &TIM_ICInitStructure);

    TIM_Cmd(TPAD_TIM, ENABLE);

    /* 采样 5 次取中位数作为空载基准值 */
    for (i = 0U; i < 5U; i++)
    {
        v[i] = TPAD_GetVal();
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    for (i = 0U; i < 4U; i++)
    {
        for (j = i + 1U; j < 5U; j++)
        {
            if (v[i] > v[j])
            {
                tmp  = v[i];
                v[i] = v[j];
                v[j] = tmp;
            }
        }
    }
    s_tpad_base = v[2];

    /* 防止上电瞬间手正按着导致基准值异常，异常时回退到官方参考值 */
    if ((s_tpad_base < 100U) || (s_tpad_base > 400U))
    {
        s_tpad_base = TPAD_DEFAULT_FALLBACK;
    }
}

uint8_t TPAD_Scan(void)
{
    static uint8_t hold = 0U;
    uint16_t v;

    if (hold != 0U)
    {
        /* 等待松手：回到基准附近才允许下一次触发 */
        v = TPAD_GetVal();
        if (v < (uint16_t)(s_tpad_base + TPAD_RELEASE_VAL))
        {
            hold = 0U;
        }
        return 0U;
    }

    v = TPAD_GetVal();
    if (TPAD_IsPressedVal(v) != 0U)
    {
        v = TPAD_GetVal();              /* 二次确认，去抖 */
        if (TPAD_IsPressedVal(v) != 0U)
        {
            hold = 1U;
            return 1U;
        }
    }

    return 0U;
}
