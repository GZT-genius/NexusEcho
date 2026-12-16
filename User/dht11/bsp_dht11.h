#ifndef __BSP_DHT11_H
#define __BSP_DHT11_H

#include "stm32f10x.h"

/* ============================ DHT11 温湿度传感器 ============================
 * 硬件（野火指南者原理图 2020-05-06，K7 DHT11/DS18B20 接口）
 *   K7 引脚 1 -> 3V3
 *   K7 引脚 2 -> PE6  <-- 单总线 DATA，本驱动用的就是它
 *   K7 引脚 3 -> NC/GND
 *   K7 引脚 4 -> GND
 *
 * 单总线特点：一根线既当输出又当输入，所以要靠切换 GPIO 方向实现
 *   MCU 发起始信号   -> 推挽输出（拉低 18ms 以上，再释放）
 *   MCU 收应答/数据  -> 上拉输入（总线由 DHT11 拉低/释放）
 *
 * 数据格式：一次回 40 位 = 5 字节
 *   buf[0] 湿度整数  buf[1] 湿度小数
 *   buf[2] 温度整数  buf[3] 温度小数
 *   buf[4] 校验和 = buf[0]+buf[1]+buf[2]+buf[3] 的低 8 位
 *
 * 使用注意
 *   1. 上电后 DHT11 需要 1s 稳定时间才能给出有效数据；
 *      驱动内部按 1s 间隔做了保护，太频繁调用会返回 DHT11_ERR_TOO_FAST；
 *   2. 一次读取约 5ms，期间会关中断，别在串口高速收发中间调用；
 *   3. 数据线靠上拉维持高电平，模块自带或板上有上拉即可，无需外接。
 * ======================================================================== */

/* ---------------------------- 引脚与电平操作 ---------------------------- */
#define DHT11_GPIO_PORT     GPIOE
#define DHT11_GPIO_CLK      RCC_APB2Periph_GPIOE
#define DHT11_GPIO_PIN      GPIO_Pin_6

#define DHT11_DATA_HIGH()   GPIO_SetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN)
#define DHT11_DATA_LOW()    GPIO_ResetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN)
#define DHT11_DATA_READ()   GPIO_ReadInputDataBit(DHT11_GPIO_PORT, DHT11_GPIO_PIN)

/* ------------------------------ 返回状态 ------------------------------ */
#define DHT11_OK            0U      /* 读取成功，数据已通过校验 */
#define DHT11_ERR_PARAM     1U      /* 传入指针为空 */
#define DHT11_ERR_NO_ACK    2U      /* 没有应答：没接传感器 / 接线错 / 上电未稳定 */
#define DHT11_ERR_TIMEOUT   3U      /* 读位过程中电平超时，时序被打断 */
#define DHT11_ERR_CHECKSUM  4U      /* 校验和不匹配，本次数据丢弃 */
#define DHT11_ERR_TIMER     5U      /* 微秒计时器不可用（初始化失败） */
#define DHT11_ERR_TOO_FAST  6U      /* 距上次读取不足 1s，DHT11 会给出旧值 */

/* ------------------------------ 数据结构 ------------------------------ */
typedef struct
{
    uint8_t humi_int;       /* 湿度整数部分，单位 %RH，0~100 */
    uint8_t humi_dec;       /* 湿度小数部分，DHT11 一般为 0 */
    uint8_t temp_int;       /* 温度整数部分，单位 ℃，0~50 */
    uint8_t temp_dec;       /* 温度小数部分，DHT11 一般为 0 */
    uint8_t checksum;       /* 原始校验字节，便于调试 */
} DHT11_Data_t;

/* ------------------------------ 对外接口 ------------------------------ */
uint8_t     DHT11_Init(void);
uint8_t     DHT11_Read(DHT11_Data_t *data);
uint8_t     DHT11_ReadTempHumi(uint8_t *temp, uint8_t *humi);
const char *DHT11_ErrString(uint8_t err);

#endif /* __BSP_DHT11_H */
