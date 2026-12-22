#include "bsp_mqtt_at.h"
#include <stdio.h>
#include <string.h>

extern void App_UART_Print(const char *str);

/* 板载 ESP8266 控制：PB8=EN/CH-PD（高电平使能，经 1K R59），PB9=RST（低电平复位，12K 上拉） */
#define ESP8266_EN_PORT     GPIOB
#define ESP8266_EN_PIN      GPIO_Pin_8
#define ESP8266_RST_PORT    GPIOB
#define ESP8266_RST_PIN     GPIO_Pin_9

static char s_mqtt_client_id[64] = "stm32f103";
static char s_mqtt_username[64] = "";
static char s_mqtt_password[64] = "";

static void esp8266_hw_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = ESP8266_EN_PIN | ESP8266_RST_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(ESP8266_EN_PORT, &GPIO_InitStructure);

    /* 先使能芯片，再给 RST 一个低脉冲释放复位 */
    GPIO_SetBits(ESP8266_EN_PORT, ESP8266_EN_PIN);
    GPIO_ResetBits(ESP8266_RST_PORT, ESP8266_RST_PIN);
    vTaskDelay(pdMS_TO_TICKS(20));
    GPIO_SetBits(ESP8266_RST_PORT, ESP8266_RST_PIN);
    vTaskDelay(pdMS_TO_TICKS(100));
}

/* 发送 AT 指令并逐行等待 expect；遇到 ERROR/FAIL 立即失败 */
static uint8_t at_cmd_wait(const char *cmd, const char *expect, uint32_t timeout_ms)
{
    static char line[192];
    TickType_t start;
    TickType_t limit;
    TickType_t elapsed;
    TickType_t remain_ticks;
    uint32_t   remain_ms;
    int32_t    len;

    if ((cmd == 0) || (expect == 0))
    {
        return 0U;
    }

    USART3_ClearRx();
    USART3_SendString(cmd);
    USART3_SendString("\r\n");

    start = xTaskGetTickCount();
    limit = pdMS_TO_TICKS(timeout_ms);
    if (limit == 0U)
    {
        limit = 1U;
    }

    while ((TickType_t)(xTaskGetTickCount() - start) < limit)
    {
        elapsed = (TickType_t)(xTaskGetTickCount() - start);
        remain_ticks = (TickType_t)(limit - elapsed);
        remain_ms = (uint32_t)(remain_ticks * (TickType_t)portTICK_PERIOD_MS);
        if (remain_ms == 0U)
        {
            remain_ms = 1U;
        }

        len = USART3_ReadLine(line, (uint16_t)sizeof(line), remain_ms);
        if (len < 0)
        {
            if (len == -1)
            {
                break;
            }
            continue;
        }
        if ((strstr(line, "ERROR") != 0) || (strstr(line, "FAIL") != 0))
        {
            if (strncmp(cmd, "AT+CIPCLOSE", 11U) != 0)
            {
                App_UART_Print("[AT] fail: ");
                App_UART_Print(line);
                App_UART_Print("\r\n");
            }
            return 0U;
        }
        if (strstr(line, expect) != 0)
        {
            return 1U;
        }
    }

    if (strncmp(cmd, "AT+CIPCLOSE", 11U) != 0)
    {
        App_UART_Print("[AT] timeout: ");
        App_UART_Print(cmd);
        App_UART_Print("\r\n");
    }
    return 0U;
}

/* 等待串口收到某个单字节（例如 AT+CIPSEND 返回的 '>' 提示符） */
static uint8_t usart3_wait_byte(uint8_t target, uint32_t timeout_ms)
{
    uint8_t    ch;
    TickType_t start;
    TickType_t limit;

    start = xTaskGetTickCount();
    limit = pdMS_TO_TICKS(timeout_ms);
    if (limit == 0U)
    {
        limit = 1U;
    }

    while ((TickType_t)(xTaskGetTickCount() - start) < limit)
    {
        if (USART3_ReadByte(&ch) != 0U)
        {
            if (ch == target)
            {
                return 1U;
            }
        }
        else
        {
            vTaskDelay(1);
        }
    }
    return 0U;
}

/* 逐行读串口，直到某行包含 expect */
static uint8_t wait_line_contains(const char *expect, uint32_t timeout_ms)
{
    char       line[192];
    TickType_t start;
    TickType_t limit;
    TickType_t elapsed;
    uint32_t   wait_ms;
    int32_t    len;

    start = xTaskGetTickCount();
    limit = pdMS_TO_TICKS(timeout_ms);
    if (limit == 0U)
    {
        limit = 1U;
    }

    while ((TickType_t)(xTaskGetTickCount() - start) < limit)
    {
        elapsed = (TickType_t)(xTaskGetTickCount() - start);
        wait_ms = (uint32_t)((limit - elapsed) * (TickType_t)portTICK_PERIOD_MS);
        if (wait_ms == 0U)
        {
            wait_ms = 1U;
        }

        len = USART3_ReadLine(line, (uint16_t)sizeof(line), wait_ms);
        if (len == -1)
        {
            return 0U;
        }
        if ((strstr(line, "ERROR") != 0) || (strstr(line, "FAIL") != 0))
        {
            App_UART_Print("[AT] fail: ");
            App_UART_Print(line);
            App_UART_Print("\r\n");
            return 0U;
        }
        if (strstr(line, expect) != 0)
        {
            return 1U;
        }
    }
    return 0U;
}

/* 阻塞等待 1 个字节，超时返回 0 */
static uint8_t usart3_get_byte(uint8_t *ch, uint32_t timeout_ms)
{
    TickType_t start;
    TickType_t limit;

    if (ch == 0)
    {
        return 0U;
    }
    start = xTaskGetTickCount();
    limit = pdMS_TO_TICKS(timeout_ms);
    if (limit == 0U)
    {
        limit = 1U;
    }
    while ((TickType_t)(xTaskGetTickCount() - start) < limit)
    {
        if (USART3_ReadByte(ch) != 0U)
        {
            return 1U;
        }
        vTaskDelay(1);
    }
    return 0U;
}

/* 通过 ESP8266 老版本 AT 固件的 TCP 透传发送一段二进制数据（AT+CIPSEND） */
static uint8_t esp8266_tcp_send(const uint8_t *data, uint16_t len)
{
    static char cmd[32];

    if ((data == 0) || (len == 0U))
    {
        return 0U;
    }
    if (snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%u", (unsigned)len) >= (int)sizeof(cmd))
    {
        return 0U;
    }

    USART3_ClearRx();
    USART3_SendString(cmd);
    USART3_SendString("\r\n");

    if (usart3_wait_byte('>', 3000U) == 0U)
    {
        App_UART_Print("[MQTT] CIPSEND no prompt\r\n");
        return 0U;
    }

    USART3_Send(data, len);

    if (wait_line_contains("SEND OK", 5000U) == 0U)
    {
        App_UART_Print("[MQTT] CIPSEND failed\r\n");
        return 0U;
    }
    return 1U;
}

/* MQTT 剩余长度编码（变长，最多 4 字节） */
static uint16_t mqtt_encode_len(uint8_t *out, uint32_t len)
{
    uint16_t n = 0U;
    uint8_t  b;

    do
    {
        b = (uint8_t)(len % 128U);
        len /= 128U;
        if (len > 0U)
        {
            b |= 0x80U;
        }
        out[n] = b;
        n++;
    } while (len > 0U);
    return n;
}

/* 手工拼 MQTT 3.1.1 CONNECT 报文：Clean Session=1，带用户名/密码（ThingsCloud 必需） */
static uint8_t mqtt_send_connect(void)
{
    static uint8_t pkt[192];
    uint16_t n = 0U;
    uint16_t cid_len  = (uint16_t)strlen(s_mqtt_client_id);
    uint16_t user_len = (uint16_t)strlen(s_mqtt_username);
    uint16_t pass_len = (uint16_t)strlen(s_mqtt_password);
    uint8_t  flags = 0x02U;                 /* Clean Session */
    uint32_t rem = 10U + 2U + (uint32_t)cid_len;

    if (user_len > 0U)
    {
        flags |= 0x80U;                     /* 连接标志：带用户名 */
        rem += 2U + (uint32_t)user_len;
    }
    if (pass_len > 0U)
    {
        flags |= 0x40U;                     /* 连接标志：带密码 */
        rem += 2U + (uint32_t)pass_len;
    }

    if ((4U + rem) > (uint32_t)sizeof(pkt))
    {
        return 0U;
    }

    pkt[n++] = 0x10U;                       /* CONNECT */
    n += mqtt_encode_len(&pkt[n], rem);
    pkt[n++] = 0x00U;                       /* 协议名长度 4 */
    pkt[n++] = 0x04U;
    pkt[n++] = (uint8_t)'M';
    pkt[n++] = (uint8_t)'Q';
    pkt[n++] = (uint8_t)'T';
    pkt[n++] = (uint8_t)'T';
    pkt[n++] = 0x04U;                       /* 协议级别 MQTT 3.1.1 */
    pkt[n++] = flags;                       /* 连接标志 */
    pkt[n++] = 0x00U;                       /* Keep Alive = 60s */
    pkt[n++] = 0x3CU;
    pkt[n++] = (uint8_t)(cid_len >> 8);
    pkt[n++] = (uint8_t)(cid_len & 0xFFU);
    memcpy(&pkt[n], s_mqtt_client_id, cid_len);
    n = (uint16_t)(n + cid_len);
    if (user_len > 0U)
    {
        pkt[n++] = (uint8_t)(user_len >> 8);
        pkt[n++] = (uint8_t)(user_len & 0xFFU);
        memcpy(&pkt[n], s_mqtt_username, user_len);
        n = (uint16_t)(n + user_len);
    }
    if (pass_len > 0U)
    {
        pkt[n++] = (uint8_t)(pass_len >> 8);
        pkt[n++] = (uint8_t)(pass_len & 0xFFU);
        memcpy(&pkt[n], s_mqtt_password, pass_len);
        n = (uint16_t)(n + pass_len);
    }

    if (esp8266_tcp_send(pkt, n) == 0U)
    {
        return 0U;
    }

    /* 给 broker 回 CONNACK 留一点时间；下次发送前会清掉接收缓冲 */
    vTaskDelay(pdMS_TO_TICKS(300));
    return 1U;
}

/* 手工拼 MQTT 3.1.1 PUBLISH 报文（QoS 0） */
static uint8_t mqtt_send_publish(const char *topic, const char *payload)
{
    static uint8_t pkt[192];
    uint16_t n = 0U;
    uint16_t tlen;
    uint16_t plen;
    uint32_t rem;

    if ((topic == 0) || (payload == 0))
    {
        return 0U;
    }
    tlen = (uint16_t)strlen(topic);
    plen = (uint16_t)strlen(payload);
    rem = 2U + (uint32_t)tlen + (uint32_t)plen;

    if ((3U + rem) > (uint32_t)sizeof(pkt))
    {
        return 0U;
    }

    pkt[n++] = 0x30U;                       /* PUBLISH, QoS 0 */
    n += mqtt_encode_len(&pkt[n], rem);
    pkt[n++] = (uint8_t)(tlen >> 8);
    pkt[n++] = (uint8_t)(tlen & 0xFFU);
    memcpy(&pkt[n], topic, tlen);
    n = (uint16_t)(n + tlen);
    memcpy(&pkt[n], payload, plen);
    n = (uint16_t)(n + plen);

    return esp8266_tcp_send(pkt, n);
}

/* 手工拼 MQTT 3.1.1 SUBSCRIBE 报文（Packet ID=1） */
static uint8_t mqtt_send_subscribe(const char *topic, uint8_t qos)
{
    static uint8_t pkt[128];
    uint16_t n = 0U;
    uint16_t tlen;
    uint32_t rem;

    if (topic == 0)
    {
        return 0U;
    }
    tlen = (uint16_t)strlen(topic);
    rem = 2U + 2U + (uint32_t)tlen + 1U;
    if ((4U + rem) > (uint32_t)sizeof(pkt))
    {
        return 0U;
    }

    pkt[n++] = 0x82U;                       /* SUBSCRIBE */
    n += mqtt_encode_len(&pkt[n], rem);
    pkt[n++] = 0x00U;                       /* Packet Identifier = 1 */
    pkt[n++] = 0x01U;
    pkt[n++] = (uint8_t)(tlen >> 8);
    pkt[n++] = (uint8_t)(tlen & 0xFFU);
    memcpy(&pkt[n], topic, tlen);
    n = (uint16_t)(n + tlen);
    pkt[n++] = (uint8_t)(qos & 0x03U);

    return esp8266_tcp_send(pkt, n);
}

uint8_t ESP8266_SendAT(const char *cmd, const char *expect, uint32_t timeout_ms)
{
    return at_cmd_wait(cmd, expect, timeout_ms);
}

uint8_t ESP8266_AT_Test(void)
{
    return at_cmd_wait("AT", "OK", 1000U);
}

uint8_t ESP8266_Init(void)
{
    /* 控制板载 ESP8266 的 EN/RST，并等模块启动 */
    esp8266_hw_init();
    vTaskDelay(pdMS_TO_TICKS(500));

    if (ESP8266_AT_Test() == 0U)
    {
        return 0U;
    }

    /* 关闭回显（即使失败也不影响后续流程） */
    (void)at_cmd_wait("ATE0", "OK", 500U);

    /* Station 模式 */
    if (at_cmd_wait("AT+CWMODE=1", "OK", 1000U) == 0U)
    {
        return 0U;
    }
    return 1U;
}

uint8_t ESP8266_ConnectWiFi(const char *ssid, const char *password, uint32_t timeout_ms)
{
    char cmd[160];

    if ((ssid == 0) || (password == 0))
    {
        return 0U;
    }
    if (snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"", ssid, password) >= (int)sizeof(cmd))
    {
        return 0U;
    }
    return at_cmd_wait(cmd, "OK", timeout_ms);
}

uint8_t ESP8266_MQTT_Begin(const char *client_id, const char *username, const char *password)
{
    if (client_id == 0)
    {
        return 0U;
    }
    strncpy(s_mqtt_client_id, client_id, sizeof(s_mqtt_client_id) - 1U);
    s_mqtt_client_id[sizeof(s_mqtt_client_id) - 1U] = '\0';

    s_mqtt_username[0] = '\0';
    if (username != 0)
    {
        strncpy(s_mqtt_username, username, sizeof(s_mqtt_username) - 1U);
        s_mqtt_username[sizeof(s_mqtt_username) - 1U] = '\0';
    }

    s_mqtt_password[0] = '\0';
    if (password != 0)
    {
        strncpy(s_mqtt_password, password, sizeof(s_mqtt_password) - 1U);
        s_mqtt_password[sizeof(s_mqtt_password) - 1U] = '\0';
    }
    return 1U;
}

uint8_t ESP8266_MQTT_Connect(const char *host, uint16_t port, uint8_t reconnect)
{
    char cmd[160];
    (void)reconnect;

    if (host == 0)
    {
        return 0U;
    }

    /* 用老版 AT 固件自带的 TCP 指令连到 MQTT broker，不依赖 ESP-AT 的 MQTT 指令 */
    (void)at_cmd_wait("AT+CIPCLOSE", "OK", 1000U);
    if (at_cmd_wait("AT+CIPMUX=0", "OK", 1000U) == 0U)
    {
        return 0U;
    }
    if (at_cmd_wait("AT+CIPMODE=0", "OK", 1000U) == 0U)
    {
        return 0U;
    }

    if (snprintf(cmd, sizeof(cmd), "AT+CIPSTART=\"TCP\",\"%s\",%u",
                 host, (unsigned)port) >= (int)sizeof(cmd))
    {
        return 0U;
    }
    if (at_cmd_wait(cmd, "OK", 15000U) == 0U)
    {
        return 0U;
    }

    /* TCP 已连通，发送 MQTT CONNECT 报文 */
    if (mqtt_send_connect() == 0U)
    {
        return 0U;
    }
    return 1U;
}

uint8_t ESP8266_MQTT_Subscribe(const char *topic, uint8_t qos)
{
    return mqtt_send_subscribe(topic, qos);
}

uint8_t ESP8266_MQTT_Publish(const char *topic, const char *payload, uint8_t qos, uint8_t retain)
{
    (void)qos;
    (void)retain;
    return mqtt_send_publish(topic, payload);
}

/* 解析 ESP8266 老固件上报的 +IPD,<len>:<MQTT PUBLISH 报文>，取出 topic 与 payload */
uint8_t ESP8266_MQTT_Receive(char *topic, uint16_t topic_size,
                             char *payload, uint16_t payload_size,
                             uint32_t timeout_ms)
{
    static const char prefix[5] = {'+', 'I', 'P', 'D', ','};
    uint8_t    idx = 0U;
    uint8_t    ch = 0U;
    static uint8_t data[256];
    uint8_t    b;
    uint8_t    qos;
    uint16_t   pos;
    uint16_t   tlen;
    uint16_t   plen;
    uint16_t   n;
    uint16_t   i;
    uint32_t   ipd_len = 0U;
    uint32_t   rem = 0U;
    uint32_t   mult = 1U;
    TickType_t start;
    TickType_t limit;

    if ((topic == 0) || (payload == 0) || (topic_size < 2U) || (payload_size < 2U))
    {
        return 0U;
    }

    start = xTaskGetTickCount();
    limit = pdMS_TO_TICKS(timeout_ms);
    if (limit == 0U)
    {
        limit = 1U;
    }

    /* 在串口字节流里搜索 "+IPD," 帧头（期间自动跳过 AT 提示行） */
    while ((TickType_t)(xTaskGetTickCount() - start) < limit)
    {
        if (USART3_ReadByte(&ch) != 0U)
        {
            if (ch == (uint8_t)prefix[idx])
            {
                idx++;
                if (idx >= 5U)
                {
                    break;
                }
            }
            else
            {
                idx = (ch == (uint8_t)'+') ? 1U : 0U;
            }
        }
        else
        {
            vTaskDelay(1);
        }
    }
    if (idx < 5U)
    {
        return 0U;
    }

    /* 解析十进制长度，直到 ':' */
    for (;;)
    {
        if (usart3_get_byte(&ch, 200U) == 0U)
        {
            return 0U;
        }
        if (ch == ':')
        {
            break;
        }
        if ((ch >= '0') && (ch <= '9'))
        {
            ipd_len = (ipd_len * 10U) + (uint32_t)(ch - '0');
            if (ipd_len > (uint32_t)sizeof(data))
            {
                return 0U;
            }
        }
        else
        {
            return 0U;
        }
    }
    if (ipd_len == 0U)
    {
        return 0U;
    }

    /* 读出整帧 TCP 数据 */
    for (i = 0U; i < (uint16_t)ipd_len; i++)
    {
        if (usart3_get_byte(&data[i], 200U) == 0U)
        {
            return 0U;
        }
    }

    /* 解析 MQTT PUBLISH 报文：固定头 + 剩余长度 + topic + [packet id] + payload */
    if (ipd_len < 4U)
    {
        return 0U;
    }
    if ((data[0] & 0xF0U) != 0x30U)
    {
        return 0U;
    }
    pos = 1U;
    for (;;)
    {
        if (pos >= (uint16_t)ipd_len)
        {
            return 0U;
        }
        b = data[pos];
        pos++;
        rem += (uint32_t)(b & 0x7FU) * mult;
        if ((b & 0x80U) == 0U)
        {
            break;
        }
        mult *= 128U;
        if (mult > (128U * 128U * 128U))
        {
            return 0U;
        }
    }
    if (rem != (uint32_t)((uint16_t)ipd_len - pos))
    {
        return 0U;
    }
    if ((uint16_t)(pos + 2U) > (uint16_t)ipd_len)
    {
        return 0U;
    }
    tlen = (uint16_t)(((uint16_t)data[pos] << 8) | (uint16_t)data[pos + 1U]);
    pos = (uint16_t)(pos + 2U);
    if ((uint32_t)pos + (uint32_t)tlen > ipd_len)
    {
        return 0U;
    }

    n = tlen;
    if (n >= topic_size)
    {
        n = (uint16_t)(topic_size - 1U);
    }
    memcpy(topic, &data[pos], n);
    topic[n] = '\0';
    pos = (uint16_t)(pos + tlen);

    qos = (uint8_t)((data[0] >> 1) & 0x03U);
    if (qos > 0U)
    {
        if ((uint32_t)pos + 2U > ipd_len)
        {
            return 0U;
        }
        pos = (uint16_t)(pos + 2U);
    }

    plen = (uint16_t)(ipd_len - (uint32_t)pos);
    if (plen >= payload_size)
    {
        plen = (uint16_t)(payload_size - 1U);
    }
    memcpy(payload, &data[pos], plen);
    payload[plen] = '\0';
    return 1U;
}

uint8_t ESP8266_MQTT_Disconnect(void)
{
    return at_cmd_wait("AT+CIPCLOSE", "OK", 2000U);
}
