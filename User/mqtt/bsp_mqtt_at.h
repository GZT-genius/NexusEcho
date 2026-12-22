#ifndef __BSP_MQTT_AT_H
#define __BSP_MQTT_AT_H

#include <stdint.h>
#include "bsp_usart3.h"
#include "FreeRTOS.h"
#include "task.h"

/* ==========================================================================
 * ESP8266 AT / MQTT 函数模块（应用层）
 *   底层：USART3(PB10/PB11) 驱动 bsp_usart3.c
 *   要求：ESP8266 烧录 ESP-AT 固件（v2.x 及以上，支持 MQTT AT 指令）
 *
 * 所有函数返回 1=成功，0=失败/超时；带超时参数的函数必须在任务中调用。
 * 典型流程：
 *   ESP8266_Init()
 *   ESP8266_ConnectWiFi(ssid, pwd, 15000)
 *   ESP8266_MQTT_Begin(client_id, user, pass)
 *   ESP8266_MQTT_Connect(broker, 1883, 1)
 *   ESP8266_MQTT_Subscribe(topic, 0)
 *   ESP8266_MQTT_Publish(topic, payload, 0, 0)
 *   ESP8266_MQTT_Receive(...)
 * ========================================================================== */

/* 发送任意 AT 指令并等待 expect 字符串出现；返回 1=成功 */
uint8_t ESP8266_SendAT(const char *cmd, const char *expect, uint32_t timeout_ms);

/* AT 回环测试（发 "AT" 等 "OK"） */
uint8_t ESP8266_AT_Test(void);

/* 初始化：延时等模块启动 + AT 测试 + 关闭回显 + STA 模式 */
uint8_t ESP8266_Init(void);

/* 连接 WiFi 热点（最多等待 timeout_ms） */
uint8_t ESP8266_ConnectWiFi(const char *ssid, const char *password, uint32_t timeout_ms);

/* MQTT 用户配置：client_id / username / password；LinkID 固定 0，TCP 明文 */
uint8_t ESP8266_MQTT_Begin(const char *client_id, const char *username, const char *password);

/* 连接 MQTT 服务器：host 可为域名或 IP，port 一般 1883 */
uint8_t ESP8266_MQTT_Connect(const char *host, uint16_t port, uint8_t reconnect);

/* 订阅主题，qos 取 0/1/2 */
uint8_t ESP8266_MQTT_Subscribe(const char *topic, uint8_t qos);

/* 发布文本消息（payload 为字符串，自动转义引号/反斜杠；建议 <= 150 字节） */
uint8_t ESP8266_MQTT_Publish(const char *topic, const char *payload, uint8_t qos, uint8_t retain);

/* 接收一条订阅消息（解析 +MQTTSUBRECV 行）：
 *   返回 1=收到一条，topic/payload 已填充；0=超时/无消息
 *   timeout_ms=0 表示只检查当前 RX 缓冲中已有的完整行，不等待 */
uint8_t ESP8266_MQTT_Receive(char *topic, uint16_t topic_size,
                             char *payload, uint16_t payload_size,
                             uint32_t timeout_ms);

/* 断开 MQTT 连接（AT+MQTTCLEAN=0） */
uint8_t ESP8266_MQTT_Disconnect(void);

#endif /* __BSP_MQTT_AT_H */
