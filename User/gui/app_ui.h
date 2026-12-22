#ifndef __APP_UI_H
#define __APP_UI_H

#include "FreeRTOS.h"
#include "task.h"

/* ==========================================================================
 * 屏幕界面与其它任务之间共享的运行状态
 * 各功能任务只改自己的字段，GUI 任务每 150ms 读一次并刷新屏幕
 * ========================================================================== */
typedef struct
{
    volatile uint8_t temp_int;   /* 温度整数部分 */
    volatile uint8_t temp_dec;   /* 温度小数部分 */
    volatile uint8_t humi_int;   /* 湿度整数部分 */
    volatile uint8_t humi_dec;   /* 湿度小数部分 */
    volatile uint8_t dht_ok;     /* 1 = 最近一次 DHT11 读取成功 */
    volatile uint8_t dht_has;    /* 1 = 至少成功读到过一次数据 */
    volatile uint8_t led_on;     /* 七色灯开关状态 */
    volatile uint8_t led_idx;    /* 当前颜色序号 0~6：红黄绿青蓝紫白 */
    volatile uint8_t beep_on;    /* 1 = 正在播放 SOS */
    volatile uint8_t last_cmd;   /* 最近一次串口指令字符 */
    volatile uint8_t key_last;   /* 最近一次按键：1=KEY1短按，2=KEY2，3=KEY1长按切屏 */
    volatile uint8_t screen_on;  /* 1=屏幕背光亮，0=背光灭（KEY1 长按切换） */
    volatile uint8_t  mpu_ok;    /* 1=MPU6050 通信正常，0=未接/离线 */
    volatile uint8_t  activity;  /* 0=静止 1=步行 2=跑步 */
    volatile uint16_t cadence;   /* 当前步频（步/分钟） */
    volatile uint16_t accel_mg;  /* 当前合加速度（mg） */
    volatile uint32_t steps;     /* 累计步数 */
    volatile uint8_t  page_req;  /* 0xFF=无请求；0~4=目标页面；0xFE=下一页 */
} UI_State_t;

/* 在 main.c 中定义 */
extern volatile UI_State_t g_ui;

/* 界面任务入口（main.c 里用 xTaskCreate 创建） */
void GUI_Task(void *pvParameters);

/* 下一次刷新强制重画全部动态区域（背光重新点亮时用） */
void UI_ForceRefresh(void);

#endif /* __APP_UI_H */