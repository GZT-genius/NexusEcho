#ifndef __MQTT_CONFIG_H
#define __MQTT_CONFIG_H

/* ==========================================================================
 * MQTT / WiFi 配置（ThingsCloud 版本）
 * 已经按 ThingsCloud 控制台的设备证书和主题填好，改 WiFi 后重新编译即可。
 * ========================================================================== */
#define MQTT_ENABLE             1

/* WiFi 热点（ESP8266 只支持 2.4GHz） */
#define WIFI_SSID               "chaoren"
#define WIFI_PASSWORD           "57757968"

/* ThingsCloud 设备 MQTT 接入点 + 设备证书（设备详情 -> 连接）
 * 说明：域名 bj-2-mqtt.iot-api.com 解析到 82.157.254.205。
 *       电脑移动热点的 DNS 返回报文 ESP8266 解析不了，所以直接填 IP。 */
#define MQTT_BROKER             "82.157.254.205"
#define MQTT_PORT               1883U
#define MQTT_CLIENT_ID          "stm32f103_8f3a21"
#define MQTT_USERNAME           "veg2tjedo8gm6r05"
#define MQTT_PASSWORD           "E12jJbCGJo"

/* ThingsCloud 标准主题：上报属性 attributes，接收下发 attributes/push */
#define MQTT_PUB_TOPIC          "attributes"
#define MQTT_SUB_TOPIC          "attributes/push"

/* 定时参数 */
#define MQTT_PUB_PERIOD_MS      5000U
#define MQTT_AT_TIMEOUT_MS      1000U
#define MQTT_WIFI_TIMEOUT_MS    15000U
#define MQTT_CONNECT_TIMEOUT_MS 10000U

#endif /* __MQTT_CONFIG_H */
