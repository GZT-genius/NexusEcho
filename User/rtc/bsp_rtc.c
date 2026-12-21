#include "bsp_rtc.h"
#include "stm32f10x.h"
#include "FreeRTOS.h"
#include "task.h"

#define RTC_BKP_MAGIC   0x5A5AU
#define RTC_TZ_OFFSET   (8UL * 3600UL)   /* 北京时间 UTC+8 */

static uint32_t RTC_DaysFromCivil(int y, unsigned m, unsigned d)
{
    int      era;
    unsigned yoe, doy, doe;

    y -= (m <= 2U) ? 1 : 0;
    era = (y >= 0 ? y : y - 399) / 400;
    yoe = (unsigned)(y - era * 400);
    doy = (153U * ((m > 2U) ? (m - 3U) : (m + 9U)) + 2U) / 5U + d - 1U;
    doe = yoe * 365U + yoe / 4U - yoe / 100U + doy;
    return (uint32_t)((int64_t)era * 146097 + (int64_t)doe - 719468);
}

/* 用编译日期/时间作为 RTC 首次上电的默认时间（本地北京时间） */
static uint32_t RTC_DefaultUtcEpoch(void)
{
    static const char months[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
    const char *d = __DATE__;   /* "Dec 21 2026" */
    const char *t = __TIME__;   /* "08:30:15"   */
    unsigned mon = 1U, day, year, hh, mm, ss, i;
    uint32_t days, local;

    for (i = 0U; i < 12U; i++)
    {
        if ((d[0] == months[i * 3U]) && (d[1] == months[i * 3U + 1U]) && (d[2] == months[i * 3U + 2U]))
        {
            mon = i + 1U;
            break;
        }
    }
    if (d[4] == ' ')
    {
        day = (unsigned)(d[5] - '0');
    }
    else
    {
        day = (unsigned)(d[4] - '0') * 10U + (unsigned)(d[5] - '0');
    }
    year = (unsigned)(d[7] - '0') * 1000U + (unsigned)(d[8] - '0') * 100U +
           (unsigned)(d[9] - '0') * 10U + (unsigned)(d[10] - '0');
    hh = (unsigned)(t[0] - '0') * 10U + (unsigned)(t[1] - '0');
    mm = (unsigned)(t[3] - '0') * 10U + (unsigned)(t[4] - '0');
    ss = (unsigned)(t[6] - '0') * 10U + (unsigned)(t[7] - '0');

    days  = RTC_DaysFromCivil((int)year, mon, day);
    local = days * 86400UL + hh * 3600UL + mm * 60UL + ss;
    return local - RTC_TZ_OFFSET;
}

void RTC_Time_Init(void)
{
    uint8_t use_lse = 0U;
    uint16_t prescaler = 32767U;
    uint8_t i;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR | RCC_APB1Periph_BKP, ENABLE);
    PWR_BackupAccessCmd(ENABLE);

    if (BKP_ReadBackupRegister(BKP_DR1) == RTC_BKP_MAGIC)
    {
        /* 后备电池保持过时间，直接接着走 */
        RCC_RTCCLKCmd(ENABLE);
        RTC_WaitForSynchro();
        RTC_WaitForLastTask();
        return;
    }

    BKP_DeInit();

    /* 优先使用外部 32.768kHz 晶振 LSE */
    RCC_LSEConfig(RCC_LSE_ON);
    for (i = 0U; i < 100U; i++)
    {
        if (RCC_GetFlagStatus(RCC_FLAG_LSERDY) != RESET)
        {
            use_lse = 1U;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    if (use_lse != 0U)
    {
        RCC_RTCCLKConfig(RCC_RTCCLKSource_LSE);
        prescaler = 32767U;
    }
    else
    {
        /* LSE 起振失败时退回内部 LSI，保证时间还能走 */
        RCC_LSEConfig(RCC_LSE_OFF);
        RCC_LSICmd(ENABLE);
        for (i = 0U; i < 100U; i++)
        {
            if (RCC_GetFlagStatus(RCC_FLAG_LSIRDY) != RESET)
            {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        RCC_RTCCLKConfig(RCC_RTCCLKSource_LSI);
        prescaler = 39999U;
    }

    RCC_RTCCLKCmd(ENABLE);
    RTC_WaitForSynchro();
    RTC_WaitForLastTask();
    RTC_SetPrescaler(prescaler);
    RTC_WaitForLastTask();
    RTC_SetCounter(RTC_DefaultUtcEpoch());
    RTC_WaitForLastTask();

    BKP_WriteBackupRegister(BKP_DR1, RTC_BKP_MAGIC);
}

void RTC_GetDateTime(RTC_DateTime_t *dt, uint32_t *local_epoch)
{
    uint32_t local = RTC_GetCounter() + RTC_TZ_OFFSET;
    uint32_t days  = local / 86400UL;
    uint32_t secs  = local % 86400UL;
    int64_t  z     = (int64_t)days + 719468;
    int64_t  era   = (z >= 0 ? z : z - 146096) / 146097;
    uint32_t doe   = (uint32_t)(z - era * 146097);
    uint32_t yoe   = (doe - doe / 1460U + doe / 36524U - doe / 146096U) / 365U;
    int64_t  y     = (int64_t)yoe + era * 400;
    uint32_t doy   = doe - (365U * yoe + yoe / 4U - yoe / 100U);
    uint32_t mp    = (5U * doy + 2U) / 153U;
    uint32_t d     = doy - (153U * mp + 2U) / 5U + 1U;
    uint32_t m     = (mp < 10U) ? (mp + 3U) : (mp - 9U);
    uint32_t yy    = (uint32_t)y + ((m <= 2U) ? 1U : 0U);

    if (local_epoch != 0)
    {
        *local_epoch = local;
    }
    if (dt != 0)
    {
        dt->year  = (uint16_t)yy;
        dt->month = (uint8_t)m;
        dt->day   = (uint8_t)d;
        dt->hour  = (uint8_t)(secs / 3600UL);
        dt->min   = (uint8_t)((secs % 3600UL) / 60UL);
        dt->sec   = (uint8_t)(secs % 60UL);
        dt->week  = (uint8_t)((days + 4UL) % 7UL);
    }
}
