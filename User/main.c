#include "stm32f10x.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "bsp_beep.h"
#include "bsp_led.h"
#include "bsp_dht11.h"
#include "bsp_mpu6050.h"
#include "bsp_usart3.h"
#include "app_mqtt.h"
#include "app_ui.h"
#include <string.h>

/* ==========================================================================
 * STM32F103ZET6（野火指南者）FreeRTOS 五功能任务 + GUI 界面
 *
 *   FreeRTOS-Kernel V11.3.1（Libraries\FreeRTOS）
 *   移植层 portable/GCC/ARM_CM3（ARMClang 直接用 GCC 端口）
 *   内存管理 heap_4.c，堆 16KB
 *   节拍 configTICK_RATE_HZ = 1000，即 1ms 一个 Tick（SysTick 由 FreeRTOS 接管）
 *
 * 五个任务（各管一个功能，互不阻塞）：
 *   1. Key_Task    （优先级 2）按键控制：EXTI 中断置标志，任务每 10ms 查一次
 *                   KEY1 短按 -> SOS 开/关，长按 1s -> 屏幕显示（背光）开/关
 *                   KEY2 -> 七色灯 开/关（切换）
 *   2. UART_Task   （优先级 3）串口控制：USART1 中断把字节放进接收队列，
 *                   任务阻塞等队列，收到字符就解析执行：
 *                   '1' 七色灯亮  '2' 七色灯灭  '3' 蜂鸣器播 SOS
 *                   '4' 蜂鸣器关闭 '0' 关闭全部
 *   3. LED_Task    （优先级 2）七色灯循环：开启后每 500ms 换一色
 *                   （红→黄→绿→青→蓝→紫→白），关灯时阻塞不占 CPU
 *   4. BEEP_Task   （优先级 3）蜂鸣器响应：播放一轮 SOS 状态机，
 *                   每 10ms 推进一拍，播完自动停，也可随时中止
 *   5. DHT11_Task  （优先级 1）温湿度：每 1000ms 读一次 DHT11，并从串口输出温湿度+步数
 *   6. GUI_Task    （优先级 1）ILI9341 直接写屏界面：科技首页/时间环境/系统状态/操作指南/计步器
 *                  触摸屏 XPT2046 或电容按键 TPAD1 翻页
 *   7. MPU6050_Task（优先级 2）计步器：MPU6050 INT 数据就绪中断唤醒（50Hz），
 *                  低通提取重力基线 + 动态峰值滞回检测步态
 *
 * 任务间通信：
 *   xLedQueue  （队列） 按键任务/串口任务 -> LED 任务，命令 '1' '2' 'T'
 *   xBeepQueue （队列） 按键任务/串口任务 -> 蜂鸣器任务，命令 '3' '4' 'T' '0'
 *   xUartRxQueue（队列）USART1 中断 -> 串口任务（单字节）
 *   xUartTxMutex（互斥量）多个任务都要往串口打印，用互斥量保证一行不被打断
 *
 * 硬件依据（野火指南者原理图 2020-05-06）：
 *   七色灯 PB5=红 / PB0=绿 / PB1=蓝，共阳，低电平亮
 *   蜂鸣器 PA8 -> R19 1K -> Q4(NPN) 基极，高电平响
 *   按键   KEY1=PA0，KEY2=PC13，4.7K 下拉，按下接 3V3，上升沿触发
 *   串口   USART1 PA9(TX)/PA10(RX)，115200 8-N-1，板载 CH340
 *   DHT11  PE6 单总线
 *   USART3 PB10(TX)/PB11(RX)：接板载 ESP8266（跳帽连通），供 MQTT/AT 使用
 *   板载 ESP8266 控制：PB8=CH-PD/EN（高电平使能），PB9=RST（低电平复位）
 *   MPU6050 软件 I2C：SCL=PB6，SDA=PB7（与板载 EEPROM 共用 I2C1），INT=PB12（EXTI12）
 *   （VCC=3V3，GND=GND，AD0=GND；PB8/PB9 留给 ESP8266）
 *
 * 中断优先级：NVIC 分组 4（4 位抢占）。
 *   SysTick/PendSV = 15（FreeRTOS 内核用最低优先级）
 *   USART1 / EXTI  = 6（必须 >= 5 才能在中断里调用 FromISR API）
 * ========================================================================== */

/* ------------------------------ 可调参数 ------------------------------ */
#define BAUDRATE            115200
#define PERIOD_MS           500         /* 七色灯换色周期 */
#define SOS_TICK_MS         10          /* SOS 状态机每拍 10ms */
#define COLOR_NUM           7
#define SOS_TIMEOUT_MS      8000        /* 看门狗：一轮 SOS 最多允许播多久 */
#define DHT11_PERIOD_MS     1000        /* DHT11 采样周期 */
#define MPU_INT_TIMEOUT_MS  50          /* 等待 MPU6050 INT 超时（正常 20ms 一次，超时兜底） */
#define PED_STEP_HIGH_MG    140         /* 步态动态加速度触发门限（mg） */
#define PED_STEP_LOW_MG     55          /* 步态脉冲回落门限（mg） */
#define PED_MIN_STEP_MS     260U        /* 两步最短间隔（ms） */
#define PED_IDLE_MS         2000U       /* 超过 2s 无新步判为静止 */
#define SHOW_BANNER         1
#define UART_RX_QUEUE_LEN   16
#define KEY1_LONG_TICKS     100         /* KEY1 长按判定：100 × 10ms = 1s */

/* 任务优先级（0 最低，configMAX_PRIORITIES-1 = 4 最高） */
#define PRIO_DHT11          1
#define PRIO_MPU            2
#define PRIO_GUI            1
#define PRIO_KEY            2
#define PRIO_LED            2
#define PRIO_UART           3
#define PRIO_BEEP           3
#define PRIO_MQTT           2

/* 任务栈大小（单位：字，1 字 = 4 字节），都留了足够余量 */
#define STACK_KEY           160
#define STACK_UART          256
#define STACK_LED           160
#define STACK_BEEP          160
#define STACK_DHT11         320
#define STACK_MPU           256
#define STACK_GUI           1536        /* emWin 调用层次较深，栈给 6KB */
#define STACK_MQTT          1024        /* MQTT 任务栈（含 AT 命令/下行解析缓冲），4KB */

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

/* ------------------------- FreeRTOS 通信对象 ------------------------- */
static QueueHandle_t     xLedQueue     = NULL;  /* 发给 LED 任务：'1' '2' 'T' */
static QueueHandle_t     xBeepQueue    = NULL;  /* 发给蜂鸣器任务：'3' '4' 'T' '0' */
static QueueHandle_t     xUartRxQueue  = NULL;  /* 串口中断发来的单字节 */
static SemaphoreHandle_t xUartTxMutex  = NULL;  /* 串口发送互斥量 */
static TaskHandle_t      g_mpu_task    = NULL;  /* 计步任务句柄，INT 中断用它发通知 */

/* --------------------- 屏幕界面共享状态（各任务写，GUI 任务读） ----------------- */
volatile UI_State_t g_ui;

/* --------------------- 按键中断标志（中断写，任务读） ----------------- */
static volatile uint8_t  s_key1_flag = 0;
static volatile uint8_t  s_key2_flag = 0;

/* ============================ SOS 音序表 ============================
 * 单位 ms：正数 = 响，负数 = 停，交替排列
 *   S = . . .   O = - - -   S = . . .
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

/* ------------------------------ 函数声明 ------------------------------ */
static void UART1_Init(void);
static void KEY_EXTI_Init(void);
static void UART_SendChar(char ch);
static void UART_SendString(const char *str);
static void UART_Print(const char *str);

static void Key_Task(void *pvParameters);
static void UART_Task(void *pvParameters);
static void LED_Task(void *pvParameters);
static void BEEP_Task(void *pvParameters);
static void DHT11_Task(void *pvParameters);
static void MPU6050_Task(void *pvParameters);

static void Send_LedCmd(char cmd);
static void Send_BeepCmd(char cmd);
static void Handle_Command(char ch);
static void LED_Show(uint8_t idx);
static void SOS_Step(uint8_t *idx, uint16_t *cnt, uint16_t *run, uint8_t *playing);
static char *Append_Str(char *p, const char *s);
static char *Append_UInt(char *p, uint8_t val);
static char *Append_Steps(char *p, uint32_t val);
static void UART_ReportData(void);

/* ================================ main ================================ */
int main(void)
{
    /* 中断优先级分组：4 位全部做抢占优先级（FreeRTOS 的要求） */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    /* 硬件初始化 */
    BEEP_Init();            /* PA8 推挽输出，默认低电平，蜂鸣器不响 */
    LED_Init();             /* PB5/PB0/PB1 推挽输出，七色全灭 */
    DHT11_Init();           /* PE6 单总线，打开 DWT 微秒计时 */

    /* 屏幕默认点亮；KEY1 在切换 SOS 的同时切换这个位（背光 开/关） */
    g_ui.screen_on = 1U;
    g_ui.page_req  = 0xFFU;     /* 无远程翻页请求 */

    /* 先创建通信对象，再开串口中断（中断里要用 xUartRxQueue） */
    xLedQueue    = xQueueCreate(8, sizeof(char));
    xBeepQueue   = xQueueCreate(8, sizeof(char));
    xUartRxQueue = xQueueCreate(UART_RX_QUEUE_LEN, sizeof(uint8_t));
    xUartTxMutex = xSemaphoreCreateMutex();

    if ((xLedQueue == NULL) || (xBeepQueue == NULL) ||
        (xUartRxQueue == NULL) || (xUartTxMutex == NULL))
    {
        while (1);          /* 内存不足，不会发生 */
    }

    UART1_Init();           /* USART1 115200，开 RXNE 中断 */
    USART3_Init(USART3_BAUDRATE); /* PB10/PB11 USART3 115200，ESP8266/MQTT 通信 */
    KEY_EXTI_Init();        /* PA0 / PC13 配置为 EXTI 上升沿中断 */
    MPU6050_INT_Init();     /* PB12 配置为 EXTI12 下降沿中断（MPU6050 INT） */

#if SHOW_BANNER
    UART_SendString("\r\n=== STM32F103 | FreeRTOS 7 tasks | USART1 115200 ===\r\n");
    UART_SendString("1:LED ON(7 colors / 500ms)  2:LED OFF  3:SOS  4:BEEP OFF  0:ALL OFF\r\n");
    UART_SendString("5:DATA (Temp/Humi/Steps)   KEY1: short=SOS, hold=LCD   KEY2: LED on/off\r\n");
#endif

    /* 创建五个功能任务 */
    if (xTaskCreate(Key_Task,   "KEY",   STACK_KEY,   NULL, PRIO_KEY,   NULL) != pdPASS) while (1);
    if (xTaskCreate(UART_Task,  "UART",  STACK_UART,  NULL, PRIO_UART,  NULL) != pdPASS) while (1);
    if (xTaskCreate(LED_Task,   "LED",   STACK_LED,   NULL, PRIO_LED,   NULL) != pdPASS) while (1);
    if (xTaskCreate(BEEP_Task,  "BEEP",  STACK_BEEP,  NULL, PRIO_BEEP,  NULL) != pdPASS) while (1);
    if (xTaskCreate(DHT11_Task, "DHT11", STACK_DHT11, NULL, PRIO_DHT11, NULL) != pdPASS) while (1);
    if (xTaskCreate(MPU6050_Task,"MPU",  STACK_MPU,   NULL, PRIO_MPU,   NULL) != pdPASS) while (1);
    if (xTaskCreate(GUI_Task,   "GUI",   STACK_GUI,   NULL, PRIO_GUI,   NULL) != pdPASS) while (1);
#if MQTT_ENABLE
    if (xTaskCreate(MQTT_AppTask,"MQTT",  STACK_MQTT,  NULL, PRIO_MQTT,  NULL) != pdPASS) while (1);
#endif

    /* 启动调度器，之后永远不会返回 */
    vTaskStartScheduler();

    for (;;);               /* 正常不会到这里 */
}

/* ============================ 任务 1：按键 ============================ */

/**
  * @brief  按键任务：每 10ms 查一次中断标志，处理 KEY1 / KEY2
  * @note   中断里只置标志；这里用「按下锁定、松手解锁」消抖。
  *         KEY1 短按（松手时判定）：发 'T' 给蜂鸣器任务，SOS 开/关
  *         KEY1 长按 1s：只切换屏幕显示（背光）开/关，不触发 SOS
  *         KEY2 短按：发 'T' 给 LED 任务，七色灯 开/关
  */
static void Key_Task(void *pvParameters)
{
    uint8_t    lock1 = 0;
    uint8_t    lock2 = 0;
    uint8_t    long_sent = 0;       /* KEY1 本次长按是否已触发切屏 */
    uint8_t    hold_cnt = 0;        /* KEY1 按住计数，10ms 加 1 */
    uint8_t    flag1;
    uint8_t    flag2;
    TickType_t last_wake = xTaskGetTickCount();

    (void)pvParameters;

    for (;;)
    {
        /* 短临界区里「取走并清零」标志：避免刚判完标志、中断又置位被清掉 */
        taskENTER_CRITICAL();
        flag1       = s_key1_flag;
        flag2       = s_key2_flag;
        s_key1_flag = 0;
        s_key2_flag = 0;
        taskEXIT_CRITICAL();

        /* ---------- KEY1：短按 = SOS 开/关；长按 1s = 屏幕显示（背光）开/关 ---------- */
        if ((flag1 != 0) && (lock1 == 0))
        {
            lock1     = 1;
            hold_cnt  = 0;
            long_sent = 0;
        }

        if (lock1 != 0)
        {
            if (KEY1_DOWN() != 0)
            {
                /* 还按着：累计时间，到 1s 只切屏幕，不触发 SOS */
                if ((long_sent == 0) && (hold_cnt < KEY1_LONG_TICKS))
                {
                    hold_cnt++;
                    if (hold_cnt >= KEY1_LONG_TICKS)
                    {
                        long_sent = 1;
                        g_ui.screen_on ^= 1U;
                        g_ui.key_last = 3;

                        if (g_ui.screen_on != 0U)
                        {
                            UART_Print("\r\n[KEY1] LCD ON\r\n");
                        }
                        else
                        {
                            UART_Print("\r\n[KEY1] LCD OFF\r\n");
                        }
                    }
                }
            }
            else
            {
                /* 松手：没到 1s 才算短按，切换 SOS */
                lock1 = 0;
                if (long_sent == 0)
                {
                    Send_BeepCmd('T');
                    g_ui.key_last = 1;
                }
            }
        }

        /* ---------- KEY2：七色灯 开/关（原逻辑不变） ---------- */
        if ((flag2 != 0) && (lock2 == 0))
        {
            lock2 = 1;
            Send_LedCmd('T');               /* KEY2：七色灯 开/关 */
            g_ui.key_last = 2;
        }
        if (KEY2_DOWN() == 0)
        {
            lock2 = 0;
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
    }
}

/* ============================ 任务 2：串口 ============================ */

/**
  * @brief  串口任务：阻塞等待接收队列，收到一个字符就执行一条指令
  */
static void UART_Task(void *pvParameters)
{
    uint8_t ch;

    (void)pvParameters;

    for (;;)
    {
        if (xQueueReceive(xUartRxQueue, &ch, portMAX_DELAY) == pdTRUE)
        {
            Handle_Command((char)ch);
        }
    }
}

/**
  * @brief  把一条指令发到 LED 任务
  */
static void Send_LedCmd(char cmd)
{
    (void)xQueueSend(xLedQueue, &cmd, 0);
}

/**
  * @brief  把一条指令发到蜂鸣器任务
  */
static void Send_BeepCmd(char cmd)
{
    (void)xQueueSend(xBeepQueue, &cmd, 0);
}

/**
  * @brief  解析上位机（串口）指令并分发
  * @param  ch: '0'~'4'
  */
static void Handle_Command(char ch)
{
    if ((ch != '\r') && (ch != '\n') && (ch != ' ') && (ch != '\t'))
    {
        g_ui.last_cmd = (uint8_t)ch;
    }

    switch (ch)
    {
        case '1':                       /* 七色灯亮 */
            Send_LedCmd('1');
            UART_Print("\r\n[OK] 1 LED ON  : 7 colors, 500ms each\r\n");
            break;

        case '2':                       /* 七色灯灭 */
            Send_LedCmd('2');
            UART_Print("\r\n[OK] 2 LED OFF\r\n");
            break;

        case '3':                       /* 蜂鸣器响应：播一轮 SOS */
            Send_BeepCmd('3');
            UART_Print("\r\n[OK] 3 BEEP ON  : SOS playing\r\n");
            break;

        case '4':                       /* 蜂鸣器关闭 */
            Send_BeepCmd('4');
            UART_Print("\r\n[OK] 4 BEEP OFF\r\n");
            break;

        case '0':                       /* 关闭全部系统 */
            Send_LedCmd('2');
            Send_BeepCmd('0');
            UART_Print("\r\n[OK] 0 ALL OFF : led + beep released\r\n");
            break;

        case '5':                       /* 查询当前温湿度与步数 */
        case 's':
        case 'S':
            UART_ReportData();
            break;

        case '\r':                      /* 回车换行/空格 只是结束符，忽略 */
        case '\n':
        case ' ':
        case '\t':
            break;

        default:
            UART_Print("\r\n[??] unknown cmd, use 0 / 1 / 2 / 3 / 4 / 5\r\n");
            break;
    }
}

/* ============================ 任务 3：七色灯 ============================ */

/**
  * @brief  按色表显示一种颜色
  */
static void LED_Show(uint8_t idx)
{
    if (idx >= COLOR_NUM)
    {
        idx = 0;
    }

    g_ui.led_idx = idx;
    LED_SetColor(s_Rainbow[idx].r, s_Rainbow[idx].g, s_Rainbow[idx].b);
}

/**
  * @brief  七色灯任务：开启后每 500ms 换一色；关闭时阻塞等待
  * @note   用 Tick 计数对齐换色时刻，不靠 vTaskDelay 的「每次重新数」，
  *         所以累计误差为 0，换色周期严格锁定在 500ms。
  */
static void LED_Task(void *pvParameters)
{
    char       cmd;
    uint8_t    on  = 0;
    uint8_t    idx = 0;
    TickType_t next_tick = 0;
    const TickType_t period = pdMS_TO_TICKS(PERIOD_MS);

    (void)pvParameters;

    for (;;)
    {
        if (on == 0)
        {
            /* 灯灭：无限期阻塞等指令，不占 CPU */
            if (xQueueReceive(xLedQueue, &cmd, portMAX_DELAY) == pdTRUE)
            {
                if ((cmd == '1') || (cmd == 'T'))
                {
                    on         = 1;
                    idx        = 0;
                    LED_Show(idx);
                    g_ui.led_on  = 1;
                    next_tick  = xTaskGetTickCount() + period;

                    if (cmd == 'T')
                    {
                        UART_Print("\r\n[KEY2] LED ON\r\n");
                    }
                }
            }
        }
        else
        {
            /* 灯亮：最多等到下一次换色时刻，期间若来指令立刻处理。
               Tick 计数会 32 位回绕，用有符号差值比较，回绕时也正确 */
            TickType_t now   = xTaskGetTickCount();
            int32_t    diff  = (int32_t)(next_tick - now);
            TickType_t wait  = (diff > 0) ? (TickType_t)diff : 0;

            if (xQueueReceive(xLedQueue, &cmd, wait) == pdTRUE)
            {
                if ((cmd == '2') || (cmd == '0') || (cmd == 'T'))
                {
                    LED_Off();
                    on = 0;
                    g_ui.led_on = 0;

                    if (cmd == 'T')
                    {
                        UART_Print("\r\n[KEY2] LED OFF\r\n");
                    }
                }
                else if (cmd == '1')
                {
                    idx       = 0;
                    LED_Show(idx);
                    g_ui.led_on = 1;
                    next_tick = xTaskGetTickCount() + period;
                }
            }
            else
            {
                now = xTaskGetTickCount();

                if ((int32_t)(now - next_tick) >= 0)
                {
                    idx++;
                    if (idx >= COLOR_NUM)
                    {
                        idx = 0;
                    }
                    LED_Show(idx);

                    next_tick += period;
                    if ((int32_t)(next_tick - now) <= 0)    /* 万一被拖慢，重新对齐 */
                    {
                        next_tick = now + period;
                    }
                }
            }
        }
    }
}

/* ============================ 任务 4：蜂鸣器 ============================ */

/**
  * @brief  SOS 状态机推进一拍（每 10ms 调用一次）
  * @param  idx:     当前音序表位置
  * @param  cnt:     当前项还剩多少拍
  * @param  run:     本轮已走过的拍数（看门狗）
  * @param  playing: 1=播放中，走到表尾自动清 0
  */
static void SOS_Step(uint8_t *idx, uint16_t *cnt, uint16_t *run, uint8_t *playing)
{
    int16_t  item;
    uint16_t ms;

    (*run)++;
    if (*run > (SOS_TIMEOUT_MS / SOS_TICK_MS))     /* 看门狗 */
    {
        BEEP_OFF();
        *playing = 0;
        return;
    }

    if (*cnt > 0)
    {
        (*cnt)--;
    }

    if (*cnt > 0)                   /* 当前项还没走完 */
    {
        return;
    }

    (*idx)++;                       /* 切到下一项 */

    if (*idx >= SOS_ITEMS)          /* 整轮结束 */
    {
        BEEP_OFF();
        *playing = 0;
        return;
    }

    item = s_SOS[*idx];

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

    *cnt = ms / SOS_TICK_MS;
}

/**
  * @brief  蜂鸣器任务：播放一轮 SOS，每 10ms 推进一拍
  * @note   播放中不阻塞地检查停止指令；空闲时阻塞等队列。
  *         命令：'3' 开始 / '4' 停止 / '0' 停止 / 'T' 切换（KEY1）
  */
static void BEEP_Task(void *pvParameters)
{
    char       cmd;
    uint8_t    playing   = 0;
    uint8_t    continuous = 0;      /* 1 = 蜂鸣器常响（MQTT 下发 buzzer:true） */
    uint8_t    idx       = 0;
    uint16_t   cnt       = 0;
    uint16_t   run       = 0;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t step = pdMS_TO_TICKS(SOS_TICK_MS);

    (void)pvParameters;

    for (;;)
    {
        g_ui.beep_on = (uint8_t)(((playing != 0) || (continuous != 0)) ? 1U : 0U);

        if ((playing == 0) && (continuous == 0))
        {
            /* 空闲：无限期阻塞等指令 */
            if (xQueueReceive(xBeepQueue, &cmd, portMAX_DELAY) == pdTRUE)
            {
                if ((cmd == '3') || (cmd == 'T'))
                {
                    BEEP_ON();
                    playing   = 1;
                    idx       = 0;
                    cnt       = (uint16_t)(s_SOS[0] / SOS_TICK_MS);
                    run       = 0;
                    last_wake = xTaskGetTickCount();

                    if (cmd == 'T')
                    {
                        UART_Print("\r\n[KEY1] SOS ON\r\n");
                    }

                    /* 先走完第一个 10ms 再推进状态机 */
                    vTaskDelayUntil(&last_wake, step);
                    SOS_Step(&idx, &cnt, &run, &playing);
                }
                else if (cmd == 'B')
                {
                    /* 蜂鸣器常响：一直响，直到收到 '4'/'0'/'b'/'T' */
                    BEEP_ON();
                    continuous = 1;
                    last_wake  = xTaskGetTickCount();
                }
            }
        }
        else if (continuous != 0)
        {
            /* 常响中：每 10ms 查一次队列 */
            while (xQueueReceive(xBeepQueue, &cmd, 0) == pdTRUE)
            {
                if ((cmd == '4') || (cmd == '0') || (cmd == 'b') || (cmd == 'T'))
                {
                    BEEP_OFF();
                    continuous = 0;
                }
                else if (cmd == '3')
                {
                    /* 常响切到 SOS 一轮 */
                    continuous = 0;
                    BEEP_ON();
                    playing   = 1;
                    idx       = 0;
                    cnt       = (uint16_t)(s_SOS[0] / SOS_TICK_MS);
                    run       = 0;
                    last_wake = xTaskGetTickCount();
                }
                else if (cmd == 'B')
                {
                    BEEP_ON();
                    continuous = 1;
                }
            }

            if (continuous != 0)
            {
                vTaskDelayUntil(&last_wake, step);
            }
            else if (playing != 0)
            {
                vTaskDelayUntil(&last_wake, step);
                SOS_Step(&idx, &cnt, &run, &playing);
            }
        }
        else
        {
            /* 播放中：不阻塞地把队列里的指令全部取出来处理 */
            while (xQueueReceive(xBeepQueue, &cmd, 0) == pdTRUE)
            {
                if ((cmd == '4') || (cmd == '0') || (cmd == 'T') || (cmd == 'b'))
                {
                    BEEP_OFF();
                    playing = 0;

                    if (cmd == 'T')
                    {
                        UART_Print("\r\n[KEY1] SOS OFF\r\n");
                    }
                }
                else if (cmd == 'B')
                {
                    /* SOS 播放中切到常响 */
                    BEEP_OFF();
                    playing    = 0;
                    continuous = 1;
                    BEEP_ON();
                    last_wake  = xTaskGetTickCount();
                }
                else if (cmd == '3')
                {
                    BEEP_ON();
                    idx       = 0;
                    cnt       = (uint16_t)(s_SOS[0] / SOS_TICK_MS);
                    run       = 0;
                    last_wake = xTaskGetTickCount();
                }
            }

            if (playing != 0)
            {
                vTaskDelayUntil(&last_wake, step);
                SOS_Step(&idx, &cnt, &run, &playing);
            }
        }
    }
}

/* ============================ 任务 5：DHT11 ============================ */

/**
  * @brief  往字符缓冲区追加一个字符串，返回新的写入位置
  */
static char *Append_Str(char *p, const char *s)
{
    while (*s != '\0')
    {
        *p++ = *s++;
    }
    return p;
}

/**
  * @brief  往字符缓冲区追加一个 0~255 的十进制数，返回新的写入位置
  */
static char *Append_UInt(char *p, uint8_t val)
{
    if (val >= 100U)
    {
        *p++ = (char)('0' + (val / 100U));
        *p++ = (char)('0' + ((val / 10U) % 10U));
        *p++ = (char)('0' + (val % 10U));
    }
    else if (val >= 10U)
    {
        *p++ = (char)('0' + (val / 10U));
        *p++ = (char)('0' + (val % 10U));
    }
    else
    {
        *p++ = (char)('0' + val);
    }
    return p;
}

/**
  * @brief  往字符缓冲区追加 6 位补零步数（上限 999999），返回新的写入位置
  */
static char *Append_Steps(char *p, uint32_t val)
{
    static const uint32_t pow10[6] = {100000UL, 10000UL, 1000UL, 100UL, 10UL, 1UL};
    uint8_t i;
    uint8_t digit;

    if (val > 999999UL)
    {
        val = 999999UL;
    }
    for (i = 0U; i < 6U; i++)
    {
        digit = (uint8_t)((val / pow10[i]) % 10UL);
        *p++ = (char)('0' + digit);
    }
    return p;
}

/**
  * @brief  从串口输出一行统一的遥测数据：温湿度 + 步数 + 步频 + 运动状态
  */
static void UART_ReportData(void)
{
    char     line[160];
    char    *p;
    uint8_t  dht_has;
    uint8_t  dht_ok;
    uint8_t  mpu_ok;
    uint8_t  activity;
    uint8_t  temp_int;
    uint8_t  temp_dec;
    uint8_t  humi_int;
    uint8_t  humi_dec;
    uint16_t cadence;
    uint16_t accel_mg;
    uint32_t steps;

    /* 快照，避免拼字符串时被其它任务改到一半 */
    taskENTER_CRITICAL();
    dht_has  = g_ui.dht_has;
    dht_ok   = g_ui.dht_ok;
    mpu_ok   = g_ui.mpu_ok;
    activity = g_ui.activity;
    temp_int = g_ui.temp_int;
    temp_dec = g_ui.temp_dec;
    humi_int = g_ui.humi_int;
    humi_dec = g_ui.humi_dec;
    cadence  = g_ui.cadence;
    accel_mg = g_ui.accel_mg;
    steps    = g_ui.steps;
    taskEXIT_CRITICAL();

    p = line;
    p = Append_Str(p, "\r\n[DATA] Temp=");
    if ((dht_has != 0U) && (dht_ok != 0U))
    {
        p = Append_UInt(p, temp_int);
        p = Append_Str(p, ".");
        p = Append_UInt(p, temp_dec);
        p = Append_Str(p, " C  Humi=");
        p = Append_UInt(p, humi_int);
        p = Append_Str(p, ".");
        p = Append_UInt(p, humi_dec);
        p = Append_Str(p, " %RH");
    }
    else
    {
        p = Append_Str(p, "--.- C  Humi=--.- %RH");
    }

    p = Append_Str(p, "  Steps=");
    if (mpu_ok != 0U)
    {
        p = Append_Steps(p, steps);
        p = Append_Str(p, "  Cadence=");
        p = Append_UInt(p, (uint8_t)((cadence > 255U) ? 255U : cadence));
        p = Append_Str(p, "SPM  Activity=");
        if (activity == 2U)
        {
            p = Append_Str(p, "RUNNING");
        }
        else if (activity == 1U)
        {
            p = Append_Str(p, "WALKING");
        }
        else
        {
            p = Append_Str(p, "IDLE");
        }
        p = Append_Str(p, "  Accel=");
        p = Append_UInt(p, (uint8_t)(accel_mg / 1000U));
        p = Append_Str(p, ".");
        *p++ = (char)('0' + (uint8_t)(((accel_mg % 1000U) / 10U) / 10U));
        *p++ = (char)('0' + (uint8_t)(((accel_mg % 1000U) / 10U) % 10U));
        p = Append_Str(p, "g  MPU=ONLINE\r\n");
    }
    else
    {
        p = Append_Str(p, "------  Cadence=---SPM  Activity=--  Accel=--.--g  MPU=OFFLINE\r\n");
    }
    *p = '\0';
    UART_Print(line);
}

/**
  * @brief  DHT11 任务：每 1000ms 读一次温湿度，并统一输出温湿度与步数
  */
static void DHT11_Task(void *pvParameters)
{
    DHT11_Data_t data;
    uint8_t      status;
    TickType_t   last_wake;

    (void)pvParameters;

    /* 上电后 DHT11 需要约 1s 才稳定，先等 1s 再读，避免第一条报读失败 */
    vTaskDelay(pdMS_TO_TICKS(DHT11_PERIOD_MS));
    last_wake = xTaskGetTickCount();

    for (;;)
    {
        status = DHT11_Read(&data);

        if (status == DHT11_OK)
        {
            g_ui.temp_int = data.temp_int;
            g_ui.temp_dec = data.temp_dec;
            g_ui.humi_int = data.humi_int;
            g_ui.humi_dec = data.humi_dec;
            g_ui.dht_has  = 1;
            g_ui.dht_ok   = 1;
        }
        else
        {
            g_ui.dht_ok = 0;
        }

        /* 每 1s 统一输出一行：温湿度 + 步数 + 步频 + 运动状态 */
        UART_ReportData();

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(DHT11_PERIOD_MS));
    }
}

/* ============================ 任务 7：MPU6050 计步 ============================ */

/**
  * @brief  MPU6050 计步任务：INT 数据就绪中断唤醒（50Hz），读合加速度做步态检测
  * @note   INT 每 20ms 触发一次，任务阻塞等通知，不再固定延时轮询；
  *         若 50ms 内没等到 INT（未接 INT 或模块异常）则兜底读一次；
  *         传感器未接/掉线时每 1s 重试，不影响其它任务。
  */
static void MPU6050_Task(void *pvParameters)
{
    int32_t  grav_mg = 1000;
    int32_t  dyn_f = 0;
    int32_t  dyn_mg;
    uint16_t mag_mg = 1000U;
    uint32_t now_ms;
    uint32_t last_step_ms = 0U;
    uint32_t steps = 0U;
    uint16_t cadence = 0U;
    uint8_t  activity = 0U;
    uint8_t  triggered = 0U;
    uint8_t  first_sample = 1U;
    uint8_t  fail_cnt = 0U;

    (void)pvParameters;

    g_mpu_task = xTaskGetCurrentTaskHandle();

    g_ui.mpu_ok   = 0U;
    g_ui.steps    = 0U;
    g_ui.cadence  = 0U;
    g_ui.accel_mg = 1000U;
    g_ui.activity = 0U;

    /* 初始化失败则每秒重试，模块插上后自动恢复 */
    while (MPU6050_Init() != 0U)
    {
        g_ui.mpu_ok = 0U;
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    g_ui.mpu_ok = 1U;
    (void)ulTaskNotifyTake(pdTRUE, 0U);
    EXTI_ClearITPendingBit(MPU6050_INT_EXTI_LINE);

    for (;;)
    {
        /* 阻塞等待 INT 数据就绪通知（50Hz）；超时则兜底读一次 */
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(MPU_INT_TIMEOUT_MS));
        now_ms = (uint32_t)xTaskGetTickCount();

        if (MPU6050_ReadAccelMg(&mag_mg) == 0U)
        {
            fail_cnt = 0U;
            g_ui.mpu_ok = 1U;
            g_ui.accel_mg = mag_mg;

            if (first_sample != 0U)
            {
                first_sample = 0U;
                grav_mg = (int32_t)mag_mg;
                dyn_f   = 0;
            }
            else
            {
                /* 慢速低通估计重力基线（约 0.6s），剩下的是运动冲击分量 */
                grav_mg += ((int32_t)mag_mg - grav_mg) / 32;
                dyn_mg = (int32_t)mag_mg - grav_mg;
                dyn_f += (dyn_mg - dyn_f) / 2;

                if (triggered == 0U)
                {
                    if (dyn_f >= PED_STEP_HIGH_MG)
                    {
                        triggered = 1U;
                    }
                }
                else if (dyn_f <= PED_STEP_LOW_MG)
                {
                    /* 完成一次“冲高 -> 回落”的步态脉冲 */
                    triggered = 0U;
                    if ((now_ms - last_step_ms) >= PED_MIN_STEP_MS)
                    {
                        if (last_step_ms != 0U)
                        {
                            uint32_t interval = now_ms - last_step_ms;
                            if (interval < 2000U)
                            {
                                cadence = (uint16_t)(60000UL / interval);
                                if (cadence > 240U)
                                {
                                    cadence = 240U;
                                }
                            }
                        }
                        last_step_ms = now_ms;
                        steps++;
                        g_ui.steps = steps;
                    }
                }
            }
        }
        else
        {
            fail_cnt++;
            if (fail_cnt >= 10U)        /* 连续约 500ms 读失败，尝试重新初始化 */
            {
                fail_cnt = 0U;
                g_ui.mpu_ok = 0U;
                g_ui.cadence = 0U;
                g_ui.activity = 0U;
                if (MPU6050_Init() == 0U)
                {
                    g_ui.mpu_ok = 1U;
                    first_sample = 1U;
                    triggered = 0U;
                    grav_mg = 1000;
                    dyn_f = 0;
                    (void)ulTaskNotifyTake(pdTRUE, 0U);
                    EXTI_ClearITPendingBit(MPU6050_INT_EXTI_LINE);
                }
                else
                {
                    (void)ulTaskNotifyTake(pdTRUE, 0U);
                    vTaskDelay(pdMS_TO_TICKS(1000));
                }
            }
        }

        /* 2 秒没有新步：步频清零，状态回到静止 */
        if ((last_step_ms == 0U) || ((now_ms - last_step_ms) > PED_IDLE_MS))
        {
            cadence  = 0U;
            activity = 0U;
        }
        else if (cadence >= 160U)
        {
            activity = 2U;
        }
        else
        {
            activity = 1U;
        }

        g_ui.cadence  = cadence;
        g_ui.activity = activity;
    }
}

/* ============================ 按键 EXTI ============================ */

/**
  * @brief  按键 + EXTI + NVIC 初始化
  * @note   PA0 / PC13 配成下拉输入；EXTI 上升沿触发；抢占优先级 6
  */
static void KEY_EXTI_Init(void)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    EXTI_InitTypeDef  EXTI_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(KEY1_CLK | KEY2_CLK | RCC_APB2Periph_AFIO, ENABLE);

    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_InitStructure.GPIO_Pin = KEY1_PIN;
    GPIO_Init(KEY1_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &GPIO_InitStructure);

    GPIO_EXTILineConfig(KEY1_EXTI_PORT, KEY1_EXTI_PIN);
    GPIO_EXTILineConfig(KEY2_EXTI_PORT, KEY2_EXTI_PIN);

    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;

    EXTI_InitStructure.EXTI_Line = KEY1_EXTI_LINE;
    EXTI_Init(&EXTI_InitStructure);

    EXTI_InitStructure.EXTI_Line = KEY2_EXTI_LINE;
    EXTI_Init(&EXTI_InitStructure);

    /* 抢占优先级 6：必须 >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY(5) */
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 6;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;

    NVIC_InitStructure.NVIC_IRQChannel = KEY1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = KEY2_IRQn;
    NVIC_Init(&NVIC_InitStructure);

    EXTI_ClearITPendingBit(KEY1_EXTI_LINE);
    EXTI_ClearITPendingBit(KEY2_EXTI_LINE);
}

/**
  * @brief  EXTI0 中断：KEY1（PA0），只清标志 + 置标志
  */
void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(KEY1_EXTI_LINE) != RESET)
    {
        EXTI_ClearITPendingBit(KEY1_EXTI_LINE);

        if (KEY1_DOWN())
        {
            s_key1_flag = 1;
        }
    }
}

/**
  * @brief  EXTI15_10 中断：KEY2（PC13）+ MPU6050 INT（PB12）
  * @note   PB12 与 PC13 都落在 EXTI15_10 入口，分别判断各自标志
  */
void EXTI15_10_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;

    if (EXTI_GetITStatus(KEY2_EXTI_LINE) != RESET)
    {
        EXTI_ClearITPendingBit(KEY2_EXTI_LINE);

        if (KEY2_DOWN())
        {
            s_key2_flag = 1;
        }
    }

    if (EXTI_GetITStatus(MPU6050_INT_EXTI_LINE) != RESET)
    {
        EXTI_ClearITPendingBit(MPU6050_INT_EXTI_LINE);

        if (g_mpu_task != NULL)
        {
            vTaskNotifyGiveFromISR(g_mpu_task, &woken);
        }
    }

    portYIELD_FROM_ISR(woken);
}

/* ============================== 串口 ============================== */

/**
  * @brief  USART1 初始化：PA9 TX / PA10 RX，115200 8-N-1，RXNE 中断
  * @note   中断抢占优先级 6（>=5），才能在中断里调用 xQueueSendFromISR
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
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 6;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART1, ENABLE);
}

/**
  * @brief  发送一个字符（轮询 TXE，只在任务里调用，绝不在中断里调用）
  */
static void UART_SendChar(char ch)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    USART_SendData(USART1, (uint16_t)ch);
}

/**
  * @brief  发送字符串（不加锁，仅供 main 启动调度器前用）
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
  * @brief  多任务共用的串口打印：加互斥量，保证一行字不被打断
  */
static void UART_Print(const char *str)
{
    xSemaphoreTake(xUartTxMutex, portMAX_DELAY);
    UART_SendString(str);
    xSemaphoreGive(xUartTxMutex);
}

/* 给 MQTT 等其它模块打印调试日志用（复用互斥量，保证一行不被打断） */
void App_UART_Print(const char *str)
{
    UART_Print(str);
}

/* 手机 MQTT 下行命令：不区分大小写比较两个字符串 */
static uint8_t Cmd_Equals(const char *a, const char *b)
{
    char ca;
    char cb;

    while ((*a != '\0') && (*b != '\0'))
    {
        ca = *a;
        cb = *b;
        if ((ca >= 'A') && (ca <= 'Z'))
        {
            ca = (char)(ca + ('a' - 'A'));
        }
        if ((cb >= 'A') && (cb <= 'Z'))
        {
            cb = (char)(cb + ('a' - 'A'));
        }
        if (ca != cb)
        {
            return 0U;
        }
        a++;
        b++;
    }
    return (uint8_t)((*a == '\0') && (*b == '\0'));
}

/* ThingsCloud 属性下发 JSON 解析：按 key 找值，支持一条消息带多个属性 */
static const char *Json_Value(const char *json, const char *key)
{
    char        pat[24];
    const char *p;
    const char *v;
    uint8_t     klen = 0U;

    while ((key[klen] != '\0') && (klen < 20U))
    {
        klen++;
    }
    pat[0] = '"';
    memcpy(&pat[1], key, klen);
    pat[klen + 1U] = '"';
    pat[klen + 2U] = '\0';

    p = strstr(json, pat);
    if (p == 0)
    {
        return 0;
    }
    v = strchr(p + klen + 2U, ':');
    if (v == 0)
    {
        return 0;
    }
    v++;
    while ((*v == ' ') || (*v == '\t'))
    {
        v++;
    }
    return v;
}

/* 解析布尔值：true / false / 1 / 0；找到并合法返回 1 */
static uint8_t Json_GetBool(const char *json, const char *key, uint8_t *out)
{
    const char *v = Json_Value(json, key);

    if (v == 0)
    {
        return 0U;
    }
    if ((strncmp(v, "true", 4U) == 0) || (*v == '1'))
    {
        *out = 1U;
        return 1U;
    }
    if ((strncmp(v, "false", 5U) == 0) || (*v == '0'))
    {
        *out = 0U;
        return 1U;
    }
    return 0U;
}

/* 解析整数；找到并合法返回 1 */
static uint8_t Json_GetInt(const char *json, const char *key, int32_t *out)
{
    const char *v = Json_Value(json, key);
    int32_t     val = 0;
    uint8_t     neg = 0U;
    uint8_t     digits = 0U;

    if (v == 0)
    {
        return 0U;
    }
    if (*v == '-')
    {
        neg = 1U;
        v++;
    }
    while ((*v >= '0') && (*v <= '9'))
    {
        val = (val * 10) + (int32_t)(*v - '0');
        v++;
        digits = 1U;
    }
    if (digits == 0U)
    {
        return 0U;
    }
    *out = (neg != 0U) ? -val : val;
    return 1U;
}

/**
  * @brief  执行手机通过 MQTT 下发的控制命令（由 MQTT_AppTask 调用）
  *   支持：ThingsCloud 属性 JSON {"led":true} / {"sos":true} / {"buzzer":true} / {"page":3}，
  *         以及 led_on/1、led_off/2、sos/3、beep_off/4、all_off/0、
  *         next/page、page1~page5、p1~p5、screen_on、screen_off、screen
  */
void App_RemoteCommand(const char *cmd)
{
    uint8_t led = 0U;

    if ((cmd == 0) || (cmd[0] == '\0'))
    {
        return;
    }

    App_UART_Print("[MQTT CMD] ");
    App_UART_Print(cmd);
    App_UART_Print("\r\n");

    /* ThingsCloud 下发的属性 JSON（可同时带多个属性）：
     *   {"led":true}            七色灯 开/关
     *   {"sos":true}            SOS 报警 开/关
     *   {"buzzer":true}         蜂鸣器常响 开/关
     *   {"page":3}              切换页面 1~5 */
    if (cmd[0] == '{')
    {
        uint8_t val = 0U;
        uint8_t handled = 0U;
        int32_t page = 0;

        if (Json_GetBool(cmd, "led", &val) != 0U)
        {
            handled = 1U;
            if (val != 0U)
            {
                g_ui.last_cmd = (uint8_t)'1';
                Send_LedCmd('1');
                App_UART_Print("[OK] LED ON\r\n");
            }
            else
            {
                g_ui.last_cmd = (uint8_t)'2';
                Send_LedCmd('2');
                App_UART_Print("[OK] LED OFF\r\n");
            }
        }
        if (Json_GetBool(cmd, "sos", &val) != 0U)
        {
            handled = 1U;
            g_ui.last_cmd = (uint8_t)((val != 0U) ? '3' : '4');
            Send_BeepCmd((val != 0U) ? '3' : '4');
            App_UART_Print((val != 0U) ? "[OK] SOS ON\r\n" : "[OK] SOS OFF\r\n");
        }
        if (Json_GetBool(cmd, "buzzer", &val) != 0U)
        {
            handled = 1U;
            g_ui.last_cmd = (uint8_t)((val != 0U) ? '3' : '4');
            Send_BeepCmd((val != 0U) ? 'B' : 'b');
            App_UART_Print((val != 0U) ? "[OK] BUZZER ON\r\n" : "[OK] BUZZER OFF\r\n");
        }
        if (Json_GetInt(cmd, "page", &page) != 0U)
        {
            handled = 1U;
            if ((page >= 1) && (page <= 5))
            {
                g_ui.page_req = (uint8_t)(page - 1);
                App_UART_Print("[OK] PAGE SET\r\n");
            }
            else
            {
                App_UART_Print("[??] PAGE out of range (1-5)\r\n");
            }
        }
        if (handled != 0U)
        {
            return;
        }
        App_UART_Print("[MQTT CMD] unknown\r\n");
        return;
    }

    if ((Cmd_Equals(cmd, "1") != 0U) || (Cmd_Equals(cmd, "led_on") != 0U) ||
        (Cmd_Equals(cmd, "light_on") != 0U))
    {
        g_ui.last_cmd = (uint8_t)'1';
        Send_LedCmd('1');
        App_UART_Print("[OK] LED ON\r\n");
    }
    else if ((Cmd_Equals(cmd, "2") != 0U) || (Cmd_Equals(cmd, "led_off") != 0U) ||
             (Cmd_Equals(cmd, "light_off") != 0U))
    {
        g_ui.last_cmd = (uint8_t)'2';
        Send_LedCmd('2');
        App_UART_Print("[OK] LED OFF\r\n");
    }
    else if ((Cmd_Equals(cmd, "3") != 0U) || (Cmd_Equals(cmd, "sos") != 0U) ||
             (Cmd_Equals(cmd, "beep_on") != 0U))
    {
        g_ui.last_cmd = (uint8_t)'3';
        Send_BeepCmd('3');
        App_UART_Print("[OK] SOS BEEP ON\r\n");
    }
    else if ((Cmd_Equals(cmd, "4") != 0U) || (Cmd_Equals(cmd, "beep_off") != 0U))
    {
        g_ui.last_cmd = (uint8_t)'4';
        Send_BeepCmd('4');
        App_UART_Print("[OK] BEEP OFF\r\n");
    }
    else if ((Cmd_Equals(cmd, "0") != 0U) || (Cmd_Equals(cmd, "all_off") != 0U))
    {
        g_ui.last_cmd = (uint8_t)'0';
        Send_LedCmd('2');
        Send_BeepCmd('0');
        App_UART_Print("[OK] ALL OFF\r\n");
    }
    else if ((Cmd_Equals(cmd, "next") != 0U) || (Cmd_Equals(cmd, "page") != 0U) ||
             (Cmd_Equals(cmd, "next_page") != 0U))
    {
        g_ui.page_req = 0xFEU;
        App_UART_Print("[OK] NEXT PAGE\r\n");
    }
    else if ((Cmd_Equals(cmd, "page1") != 0U) || (Cmd_Equals(cmd, "p1") != 0U))
    {
        g_ui.page_req = 0U;
    }
    else if ((Cmd_Equals(cmd, "page2") != 0U) || (Cmd_Equals(cmd, "p2") != 0U))
    {
        g_ui.page_req = 1U;
    }
    else if ((Cmd_Equals(cmd, "page3") != 0U) || (Cmd_Equals(cmd, "p3") != 0U))
    {
        g_ui.page_req = 2U;
    }
    else if ((Cmd_Equals(cmd, "page4") != 0U) || (Cmd_Equals(cmd, "p4") != 0U))
    {
        g_ui.page_req = 3U;
    }
    else if ((Cmd_Equals(cmd, "page5") != 0U) || (Cmd_Equals(cmd, "p5") != 0U))
    {
        g_ui.page_req = 4U;
    }
    else if (Cmd_Equals(cmd, "screen_on") != 0U)
    {
        g_ui.screen_on = 1U;
    }
    else if (Cmd_Equals(cmd, "screen_off") != 0U)
    {
        g_ui.screen_on = 0U;
    }
    else if ((Cmd_Equals(cmd, "screen") != 0U) || (Cmd_Equals(cmd, "backlight") != 0U))
    {
        g_ui.screen_on = (uint8_t)((g_ui.screen_on != 0U) ? 0U : 1U);
    }
    else
    {
        App_UART_Print("[MQTT CMD] unknown\r\n");
    }
}

/**
  * @brief  USART1 接收中断：把字节送入接收队列，唤醒串口任务
  */
void USART1_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;
    uint8_t    data;

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        data = (uint8_t)USART_ReceiveData(USART1);   /* 读 DR 同时清 RXNE */
        xQueueSendFromISR(xUartRxQueue, &data, &woken);
    }

    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART1);             /* 清溢出标志 */
    }

    portYIELD_FROM_ISR(woken);
}

/* ============================ FreeRTOS 钩子 ============================ */

/**
  * @brief  栈溢出钩子：任何一个任务栈溢出会停在这里，方便调试
  */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;

    /* 若发生栈溢出，点亮红灯并停住，方便和“正常黑屏”区分 */
    GPIO_ResetBits(GPIOB, GPIO_Pin_5);
    taskDISABLE_INTERRUPTS();
    for (;;);
}

/*********************************************END OF FILE**********************/