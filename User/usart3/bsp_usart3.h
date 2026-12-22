#ifndef __BSP_USART3_H
#define __BSP_USART3_H

#include <stdint.h>
#include "stm32f10x.h"

/* ==========================================================================
 * USART3 串口驱动（野火指南者 STM32F103VET6）
 *   PB10 -> USART3_TX（接 ESP8266 的 URXD / 外接模块 RXD）
 *   PB11 -> USART3_RX（接 ESP8266 的 UTXD / 外接模块 TXD）
 *   默认 115200 8-N-1；RXNE 中断 + 1024 字节环形接收缓冲
 *
 * 适用场景：ESP8266 AT 指令 / MQTT 透传、任意文本或二进制收发。
 * 注意：
 *   1. 板上 WIFI 跳帽需把 USART3(PB10/PB11) 与 ESP8266 的 UTXD/URXD 连通；
 *      板载 ESP8266 的 EN 接 PB8（高电平使能）、RST 接 PB9（低电平复位），
 *      由 bsp_mqtt_at.c 的 ESP8266_Init() 统一控制，用户不要再占用 PB8/PB9。
 *   2. 接收环形缓冲由中断写、任务读；ReadLine/等待类函数必须在 FreeRTOS
 *      任务中调用（内部用到 vTaskDelay / xTaskGetTickCount）。
 * ========================================================================== */
#define USART3_TX_PORT          GPIOB
#define USART3_TX_PIN           GPIO_Pin_10
#define USART3_RX_PORT          GPIOB
#define USART3_RX_PIN           GPIO_Pin_11
#define USART3_BAUDRATE         115200U
#define USART3_RX_BUFFER_SIZE   1024U   /* 必须是 2 的幂 */
#define USART3_RX_BUFFER_MASK   (USART3_RX_BUFFER_SIZE - 1U)

/* 初始化 USART3：GPIO PB10/PB11、115200 8-N-1、RXNE 中断
 * 例：USART3_Init(USART3_BAUDRATE); （调度器启动前或任务中均可） */
void USART3_Init(uint32_t baudrate);

/* 发送（轮询 TXE，适合任务中调用；发送期间不要在多任务里并发调用） */
void USART3_SendByte(uint8_t data);
void USART3_Send(const uint8_t *buf, uint16_t len);
void USART3_SendString(const char *str);

/* 接收：非阻塞读取（任务里轮询用），返回实际读取字节数 */
uint16_t USART3_Available(void);                    /* 当前缓冲中可读字节数 */
uint8_t  USART3_ReadByte(uint8_t *data);            /* 1=读到，0=无数据 */
uint16_t USART3_Read(uint8_t *buf, uint16_t max_len); /* 尽量读满，0=无数据 */
uint8_t  USART3_LineAvailable(void);               /* 缓冲里是否已有完整一行（含 '\n'） */

/* 按行读取（以 '\n' 结束，自动去掉 '\r' 和 '\n'）：
 *   返回  >=0 : 这一行的长度（不含结束符）
 *   返回  -1  : 超时，buf 中为已收到的部分内容（以 '\0' 结尾）
 *   返回  -2  : 参数错误，或一行超过 max_len-1（超出部分已丢弃）
 *   timeout_ms=0 表示只检查当前缓冲，不等待
 * 典型 AT/MQTT 用法：
 *   USART3_ClearRx();
 *   USART3_SendString("AT\r\n");
 *   if (USART3_ReadLine(buf, sizeof(buf), 1000) >= 0) { ... }
 */
int32_t  USART3_ReadLine(char *buf, uint16_t max_len, uint32_t timeout_ms);

/* 清空接收缓冲 */
void USART3_ClearRx(void);

/* 接收缓冲溢出计数（诊断用）：环形缓冲满时丢字节并递增 */
uint32_t USART3_GetOverflowCount(void);

#endif /* __BSP_USART3_H */
