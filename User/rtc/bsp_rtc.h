#ifndef __BSP_RTC_H
#define __BSP_RTC_H

#include <stdint.h>

typedef struct
{
    uint16_t year;
    uint8_t  month;
    uint8_t  day;
    uint8_t  hour;
    uint8_t  min;
    uint8_t  sec;
    uint8_t  week;      /* 0=周日, 1=周一 ... 6=周六 */
} RTC_DateTime_t;

void RTC_Time_Init(void);
void RTC_GetDateTime(RTC_DateTime_t *dt, uint32_t *local_epoch);

#endif /* __BSP_RTC_H */
