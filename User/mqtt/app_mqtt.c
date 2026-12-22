#include "app_mqtt.h"
#include "bsp_mqtt_at.h"
#include "app_ui.h"
#include <stdio.h>
#include <string.h>

extern void App_UART_Print(const char *str);
extern void App_RemoteCommand(const char *cmd);

volatile uint8_t  g_mqtt_online = 0U;
volatile uint32_t g_mqtt_pub_count = 0U;
char              g_mqtt_last_topic[64] = "";
char              g_mqtt_last_payload[128] = "";

static uint8_t mqtt_app_connect(void)
{
    App_UART_Print("\r\n[MQTT] init ESP8266...\r\n");
    if (ESP8266_Init() == 0U)
    {
        App_UART_Print("[MQTT] ESP8266 init FAIL (AT/CWMODE)\r\n");
        return 0U;
    }
    App_UART_Print("[MQTT] ESP8266 AT OK\r\n");

    App_UART_Print("[MQTT] connect WiFi...\r\n");
    if (ESP8266_ConnectWiFi(WIFI_SSID, WIFI_PASSWORD, MQTT_WIFI_TIMEOUT_MS) == 0U)
    {
        App_UART_Print("[MQTT] WiFi FAIL (CWJAP)\r\n");
        return 0U;
    }
    App_UART_Print("[MQTT] WiFi OK\r\n");

    App_UART_Print("[MQTT] config MQTT...\r\n");
    if (ESP8266_MQTT_Begin(MQTT_CLIENT_ID, MQTT_USERNAME, MQTT_PASSWORD) == 0U)
    {
        App_UART_Print("[MQTT] MQTT config FAIL\r\n");
        return 0U;
    }
    App_UART_Print("[MQTT] MQTT config OK\r\n");

    App_UART_Print("[MQTT] connect ThingsCloud...\r\n");
    if (ESP8266_MQTT_Connect(MQTT_BROKER, MQTT_PORT, 1U) == 0U)
    {
        App_UART_Print("[MQTT] broker connect FAIL\r\n");
        return 0U;
    }

    if (ESP8266_MQTT_Subscribe(MQTT_SUB_TOPIC, 0U) == 0U)
    {
        App_UART_Print("[MQTT] subscribe FAIL\r\n");
        return 0U;
    }

    g_mqtt_online = 1U;
    App_UART_Print("[MQTT] ONLINE, pub=attributes sub=attributes/push\r\n");
    return 1U;
}

/* 按 ThingsCloud 属性协议上报当前状态：
 *   {"led":true,"temp":25.3,"humi":60.0,"steps":123}
 * 温湿度没读到就不带 temp/humi，MPU6050 离线就不带 steps */
static uint8_t mqtt_app_publish_state(void)
{
    char     payload[128];
    int      len;
    int      add;
    uint8_t  led;
    uint8_t  dht_ok;
    uint8_t  mpu_ok;
    uint8_t  temp_int;
    uint8_t  temp_dec;
    uint8_t  humi_int;
    uint8_t  humi_dec;
    uint32_t steps;

    taskENTER_CRITICAL();
    led      = (uint8_t)((g_ui.led_on != 0U) ? 1U : 0U);
    dht_ok   = (uint8_t)(((g_ui.dht_has != 0U) && (g_ui.dht_ok != 0U)) ? 1U : 0U);
    mpu_ok   = g_ui.mpu_ok;
    temp_int = g_ui.temp_int;
    temp_dec = g_ui.temp_dec;
    humi_int = g_ui.humi_int;
    humi_dec = g_ui.humi_dec;
    steps    = g_ui.steps;
    taskEXIT_CRITICAL();

    len = snprintf(payload, sizeof(payload), "{\"led\":%s",
                   (led != 0U) ? "true" : "false");
    if ((len < 0) || (len >= (int)sizeof(payload)))
    {
        return 0U;
    }

    if (dht_ok != 0U)
    {
        add = snprintf(&payload[len], sizeof(payload) - (uint32_t)len,
                       ",\"temp\":%u.%u,\"humi\":%u.%u",
                       (unsigned)temp_int, (unsigned)temp_dec,
                       (unsigned)humi_int, (unsigned)humi_dec);
        if ((add < 0) || ((len + add) >= (int)sizeof(payload)))
        {
            return 0U;
        }
        len += add;
    }

    if (mpu_ok != 0U)
    {
        add = snprintf(&payload[len], sizeof(payload) - (uint32_t)len,
                       ",\"steps\":%lu", (unsigned long)steps);
        if ((add < 0) || ((len + add) >= (int)sizeof(payload)))
        {
            return 0U;
        }
        len += add;
    }

    add = snprintf(&payload[len], sizeof(payload) - (uint32_t)len, "}");
    if ((add < 0) || ((len + add) >= (int)sizeof(payload)))
    {
        return 0U;
    }

    if (ESP8266_MQTT_Publish(MQTT_PUB_TOPIC, payload, 0U, 0U) == 0U)
    {
        return 0U;
    }
    g_mqtt_pub_count++;
    return 1U;
}

void MQTT_AppTask(void *pvParameters)
{
    static char topic[64];
    static char msg[128];
    uint8_t    last_led = 0xFFU;    /* 0xFF = 还没上报过，联网后先报一次当前状态 */
    TickType_t last_pub;

    (void)pvParameters;

    g_mqtt_online = 0U;
    g_mqtt_pub_count = 0U;
    g_mqtt_last_topic[0] = '\0';
    g_mqtt_last_payload[0] = '\0';

    vTaskDelay(pdMS_TO_TICKS(2000));
    last_pub = xTaskGetTickCount();

    for (;;)
    {
        if (g_mqtt_online == 0U)
        {
            if (mqtt_app_connect() == 0U)
            {
                g_mqtt_online = 0U;
                vTaskDelay(pdMS_TO_TICKS(MQTT_PUB_PERIOD_MS));
                continue;
            }
            last_led = 0xFFU;
        }

        /* LED 状态变了马上上报；没变就每 MQTT_PUB_PERIOD_MS 上报一次温湿度/步数 */
        if ((g_ui.led_on != last_led) ||
            ((TickType_t)(xTaskGetTickCount() - last_pub) >= pdMS_TO_TICKS(MQTT_PUB_PERIOD_MS)))
        {
            uint8_t led = (uint8_t)((g_ui.led_on != 0U) ? 1U : 0U);

            if (mqtt_app_publish_state() == 0U)
            {
                App_UART_Print("[MQTT] publish FAIL, reconnect later\r\n");
                g_mqtt_online = 0U;
                continue;
            }
            last_led = led;
            last_pub = xTaskGetTickCount();
        }

        /* 每 50ms 查一次有没有平台下发的属性：
         *   {"led":true} / {"sos":true} / {"buzzer":true} / {"page":3} 等 */
        if (ESP8266_MQTT_Receive(topic, (uint16_t)sizeof(topic),
                                 msg, (uint16_t)sizeof(msg), 50U) != 0U)
        {
            strncpy(g_mqtt_last_topic, topic, sizeof(g_mqtt_last_topic) - 1U);
            g_mqtt_last_topic[sizeof(g_mqtt_last_topic) - 1U] = '\0';
            strncpy(g_mqtt_last_payload, msg, sizeof(g_mqtt_last_payload) - 1U);
            g_mqtt_last_payload[sizeof(g_mqtt_last_payload) - 1U] = '\0';
            App_RemoteCommand(msg);
        }
    }
}
