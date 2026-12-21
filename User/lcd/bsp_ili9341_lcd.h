#ifndef __BSP_ILI9341_LCD_H
#define __BSP_ILI9341_LCD_H

#include "stm32f10x.h"

/* ==========================================================================
 * 野火指南者 3.2 寸 TFT-LCD（240x320，ILI9341 / ST7789V 兼容）
 *
 * 接线（据《野火_指南者原理图_2020-05-06》第 5 页“液晶接口 WF_2.LCD”）：
 *   FSMC 数据线 D0~D15：
 *     PD14, PD15, PD0, PD1, PE7, PE8, PE9, PE10,
 *     PE11, PE12, PE13, PE14, PE15, PD8, PD9, PD10
 *   控制线（全部用 FSMC Bank1 NORSRAM1 的硬件时序）：
 *     CS  -> PD7  (FSMC_NE1)
 *     RS  -> PD11 (FSMC_A16)：0=命令，1=数据
 *     WR  -> PD5  (FSMC_NWE)
 *     RD  -> PD4  (FSMC_NOE)
 *   LCD_RESET -> PE1（普通推挽输出，低电平复位）
 *   LCD_BL    -> PD12（普通推挽输出，低电平点亮背光）
 *
 * 因为是 16 位数据宽度、RS 接在 A16 上，所以：
 *   命令地址 = 0x60000000（A16=0）
 *   数据地址 = 0x60020000（A16=1 左移一位）
 * ========================================================================== */

#define ILI9341_RST_PORT        GPIOE
#define ILI9341_RST_PIN         GPIO_Pin_1
#define ILI9341_BL_PORT         GPIOD
#define ILI9341_BL_PIN          GPIO_Pin_12

/* FSMC 访问 LCD 的两个地址 */
#define macFSMC_ILI9341_REG     (*(volatile uint16_t *)0x60000000UL)
#define macFSMC_ILI9341_RAM     (*(volatile uint16_t *)0x60020000UL)

/* 3.2 寸屏物理分辨率：竖屏 240 x 320 */
#define macILI9341_Default_Max_Width    240
#define macILI9341_Default_Max_Heigth   320

/* LCD 控制器 ID（ReadID 的返回值） */
#define LCDID_ILI9341           0x9341U
#define LCDID_ST7789V           0x8552U

extern uint16_t lcdid;

void     ILI9341_Init(void);
uint16_t ILI9341_ReadID(void);
void     ILI9341_BackLed_Control(uint8_t on);
void     ILI9341_SetWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);
void     ILI9341_FillScreen(uint16_t color);
void     ILI9341_FillRect(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color);

#endif /* __BSP_ILI9341_LCD_H */