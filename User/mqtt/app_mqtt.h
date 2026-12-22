#ifndef __APP_MQTT_H
#define __APP_MQTT_H

#include <stdint.h>
#include "mqtt_config.h"

/* MQTT 应用模块：
 *   - 自动连接 WiFi / MQTT
 *   - 定时上报温湿度、步数、步频、加速度、运动状态（JSON）
 *   - 接收订阅主题消息并保存在 g_mqtt_last_topic / g_mqtt_last_payload
 * 是否创建任务由 mqtt_config.h 的 MQTT_ENABLE 决定。
 */
extern volatile uint8_t  g_mqtt_online;
extern volatile uint32_t g_mqtt_pub_count;
extern char              g_mqtt_last_topic[64];
extern char              g_mqtt_last_payload[128];

void MQTT_AppTask(void *pvParameters);

#endif /* __APP_MQTT_H */
