#include "bsp_ili9341_lcd.h"
#include "stm32f10x_fsmc.h"
#include "FreeRTOS.h"
#include "task.h"

/* 当前读到的 LCD 控制器 ID，LCDConf 里根据它选择颜色转换 */
uint16_t lcdid = LCDID_ILI9341;

/* ============================ 底层读写 ============================ */

static void LCD_WriteCmd(uint16_t cmd)
{
    macFSMC_ILI9341_REG = cmd;
}

static void LCD_WriteData(uint16_t dat)
{
    macFSMC_ILI9341_RAM = dat;
}

static uint16_t LCD_ReadData(void)
{
    return macFSMC_ILI9341_RAM;
}

static void LCD_WriteDataList(const uint8_t *buf, uint16_t len)
{
    while (len > 0U)
    {
        LCD_WriteData((uint16_t)(*buf));
        buf++;
        len--;
    }
}

/* ============================ 引脚与 FSMC ============================ */

static void LCD_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD | RCC_APB2Periph_GPIOE, ENABLE);

    /* FSMC 数据线 + 控制线：复用推挽 50MHz */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;

    /* PD0/PD1/PD4/PD5/PD7/PD8/PD9/PD10/PD11/PD14/PD15 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0  | GPIO_Pin_1  | GPIO_Pin_4  |
                                  GPIO_Pin_5  | GPIO_Pin_7  | GPIO_Pin_8  |
                                  GPIO_Pin_9  | GPIO_Pin_10 | GPIO_Pin_11 |
                                  GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_Init(GPIOD, &GPIO_InitStructure);

    /* PE7~PE15 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_7  | GPIO_Pin_8  | GPIO_Pin_9  |
                                  GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12 |
                                  GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_Init(GPIOE, &GPIO_InitStructure);

    /* LCD_RESET(PE1) 和 LCD_BL(PD12)：普通推挽输出 */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;

    GPIO_InitStructure.GPIO_Pin = ILI9341_RST_PIN;
    GPIO_Init(ILI9341_RST_PORT, &GPIO_InitStructure);
    GPIO_SetBits(ILI9341_RST_PORT, ILI9341_RST_PIN);

    GPIO_InitStructure.GPIO_Pin = ILI9341_BL_PIN;
    GPIO_Init(ILI9341_BL_PORT, &GPIO_InitStructure);
    GPIO_SetBits(ILI9341_BL_PORT, ILI9341_BL_PIN);      /* 先关背光 */
}

/**
  * @brief  配置 FSMC Bank1 NORSRAM1，用 8080 模式 B 访问 LCD
  * @note   与野火指南者官方例程保持一致：NOR 类型 + 模式 B + 统一读写时序
  */
static void LCD_FSMC_Config(void)
{
    FSMC_NORSRAMInitTypeDef       FSMC_NORSRAMInitStructure;
    FSMC_NORSRAMTimingInitTypeDef timing;

    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_FSMC, ENABLE);

    /* 与野火指南者官方例程一致的 8080 并口 FSMC 配置：
     *   异步 NOR Flash + 模式 B + 16 位数据 + 扩展模式关闭（读写共用同一时序）
     *   ADDSET=1，DATAST=4：写周期约 97ns，读周期约 125ns，均大于 ILI9341 的最低要求
     *   原代码是 SRAM 类型 + 模式 B + 扩展模式，和官方配置不一致，是雪花屏的首要排查点 */
    timing.FSMC_AddressSetupTime      = 1;
    timing.FSMC_AddressHoldTime       = 0;
    timing.FSMC_DataSetupTime         = 4;
    timing.FSMC_BusTurnAroundDuration = 0;
    timing.FSMC_CLKDivision           = 0;
    timing.FSMC_DataLatency           = 0;
    timing.FSMC_AccessMode            = FSMC_AccessMode_B;

    FSMC_NORSRAMInitStructure.FSMC_Bank                  = FSMC_Bank1_NORSRAM1;
    FSMC_NORSRAMInitStructure.FSMC_DataAddressMux        = FSMC_DataAddressMux_Disable;
    FSMC_NORSRAMInitStructure.FSMC_MemoryType            = FSMC_MemoryType_NOR;
    FSMC_NORSRAMInitStructure.FSMC_MemoryDataWidth       = FSMC_MemoryDataWidth_16b;
    FSMC_NORSRAMInitStructure.FSMC_BurstAccessMode       = FSMC_BurstAccessMode_Disable;
    FSMC_NORSRAMInitStructure.FSMC_AsynchronousWait      = FSMC_AsynchronousWait_Disable;
    FSMC_NORSRAMInitStructure.FSMC_WaitSignalPolarity    = FSMC_WaitSignalPolarity_Low;
    FSMC_NORSRAMInitStructure.FSMC_WrapMode              = FSMC_WrapMode_Disable;
    FSMC_NORSRAMInitStructure.FSMC_WaitSignalActive      = FSMC_WaitSignalActive_BeforeWaitState;
    FSMC_NORSRAMInitStructure.FSMC_WriteOperation        = FSMC_WriteOperation_Enable;
    FSMC_NORSRAMInitStructure.FSMC_WaitSignal            = FSMC_WaitSignal_Disable;
    FSMC_NORSRAMInitStructure.FSMC_ExtendedMode          = FSMC_ExtendedMode_Disable;
    FSMC_NORSRAMInitStructure.FSMC_WriteBurst            = FSMC_WriteBurst_Disable;
    FSMC_NORSRAMInitStructure.FSMC_ReadWriteTimingStruct = &timing;
    FSMC_NORSRAMInitStructure.FSMC_WriteTimingStruct     = &timing;

    FSMC_NORSRAMInit(&FSMC_NORSRAMInitStructure);
    FSMC_NORSRAMCmd(FSMC_Bank1_NORSRAM1, ENABLE);
}

/* ============================ 复位与背光 ============================ */

static void LCD_Rst(void)
{
    GPIO_ResetBits(ILI9341_RST_PORT, ILI9341_RST_PIN);
    vTaskDelay(pdMS_TO_TICKS(20));
    GPIO_SetBits(ILI9341_RST_PORT, ILI9341_RST_PIN);
    vTaskDelay(pdMS_TO_TICKS(50));
}

/**
  * @brief  背光控制
  * @param  on: 1=点亮，0=关闭（屏幕模块上 LCD_BL 低电平点亮）
  */
void ILI9341_BackLed_Control(uint8_t on)
{
    if (on != 0U)
    {
        GPIO_ResetBits(ILI9341_BL_PORT, ILI9341_BL_PIN);
    }
    else
    {
        GPIO_SetBits(ILI9341_BL_PORT, ILI9341_BL_PIN);
    }
}

/* ============================ 读 ID ============================ */

/**
  * @brief  在连续读出的 16 位数据里匹配 16 位 ID
  * @note   16 位 FSMC 总线读 8 位寄存器时，数据可能在低 8 位、高 8 位或高低位重复，
  *         所以相邻两次读数按两种字节顺序都拼一次，任意一种匹配即成功
  */
static uint8_t LCD_MatchID(const uint16_t *r, uint16_t id)
{
    uint8_t  i;
    uint16_t v_lo;
    uint16_t v_hi;

    for (i = 0U; i < 3U; i++)
    {
        v_lo = (uint16_t)(((r[i] & 0x00FFU) << 8) | (r[i + 1U] & 0x00FFU));
        v_hi = (uint16_t)((r[i] & 0xFF00U) | ((r[i + 1U] >> 8) & 0x00FFU));
        if ((v_lo == id) || (v_hi == id))
        {
            return 1U;
        }
    }
    return 0U;
}

/**
  * @brief  读 LCD 控制器 ID
  * @retval 0x9341=ILI9341，0x8552=ST7789V，读不到时默认按 ILI9341 处理
  */
uint16_t ILI9341_ReadID(void)
{
    uint16_t r[4];

    /* ILI9341：0xD3 读 4 个字节（dummy、0x00、0x93、0x41） */
    LCD_WriteCmd(0xD3);
    r[0] = LCD_ReadData();
    r[1] = LCD_ReadData();
    r[2] = LCD_ReadData();
    r[3] = LCD_ReadData();
    if (LCD_MatchID(r, 0x9341U) != 0U)
    {
        return LCDID_ILI9341;
    }

    /* ST7789V：0x04 读 ID，有效 ID 为 0x85、0x52 */
    LCD_WriteCmd(0x04);
    r[0] = LCD_ReadData();
    r[1] = LCD_ReadData();
    r[2] = LCD_ReadData();
    r[3] = LCD_ReadData();
    if ((LCD_MatchID(r, 0x8552U) != 0U) || (LCD_MatchID(r, 0x7789U) != 0U))
    {
        return LCDID_ST7789V;
    }

    return LCDID_ILI9341;
}

/* ============================ 开窗与清屏 ============================ */

/**
  * @brief  设置显示窗口，并准备写 GRAM（0x2C）
  * @param  x0,y0: 左上角坐标；x1,y1: 右下角坐标（都包含）
  */
void ILI9341_SetWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    LCD_WriteCmd(0x2A);
    LCD_WriteData((uint16_t)(x0 >> 8));
    LCD_WriteData((uint16_t)(x0 & 0xFFU));
    LCD_WriteData((uint16_t)(x1 >> 8));
    LCD_WriteData((uint16_t)(x1 & 0xFFU));

    LCD_WriteCmd(0x2B);
    LCD_WriteData((uint16_t)(y0 >> 8));
    LCD_WriteData((uint16_t)(y0 & 0xFFU));
    LCD_WriteData((uint16_t)(y1 >> 8));
    LCD_WriteData((uint16_t)(y1 & 0xFFU));

    LCD_WriteCmd(0x2C);
}

/**
  * @brief  用纯色填充整个屏幕（RGB565）
  * @note   不经过 emWin，初始化完成后先清掉上电杂波，避免一直停在雪花屏
  */
void ILI9341_FillScreen(uint16_t color)
{
    ILI9341_FillRect(0U, 0U, macILI9341_Default_Max_Width - 1U,
                     macILI9341_Default_Max_Heigth - 1U, color);
}

/**
  * @brief  用纯色填充矩形（RGB565），坐标包含端点
  */
void ILI9341_FillRect(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color)
{
    uint32_t count;
    uint16_t t;

    if ((x0 >= macILI9341_Default_Max_Width) || (y0 >= macILI9341_Default_Max_Heigth))
    {
        return;
    }
    if (x1 >= macILI9341_Default_Max_Width)
    {
        x1 = macILI9341_Default_Max_Width - 1U;
    }
    if (y1 >= macILI9341_Default_Max_Heigth)
    {
        y1 = macILI9341_Default_Max_Heigth - 1U;
    }
    if (x0 > x1)
    {
        t = x0; x0 = x1; x1 = t;
    }
    if (y0 > y1)
    {
        t = y0; y0 = y1; y1 = t;
    }

    ILI9341_SetWindow(x0, y0, x1, y1);
    count = (uint32_t)(x1 - x0 + 1U) * (uint32_t)(y1 - y0 + 1U);
    while (count > 0U)
    {
        LCD_WriteData(color);
        count--;
    }
}

/* ============================ 面板初始化 ============================ */

static void ILI9341_PanelInit(void)
{
    static const uint8_t gamma_pos[] =
    {
        0x0F, 0x31, 0x2B, 0x0C, 0x0E, 0x08, 0x4E, 0xF1,
        0x37, 0x07, 0x10, 0x03, 0x0E, 0x09, 0x00
    };
    static const uint8_t gamma_neg[] =
    {
        0x00, 0x0E, 0x14, 0x03, 0x11, 0x07, 0x31, 0xC1,
        0x48, 0x08, 0x0F, 0x0C, 0x31, 0x36, 0x0F
    };

    LCD_WriteCmd(0xCF); LCD_WriteData(0x00); LCD_WriteData(0xC1); LCD_WriteData(0x30);
    LCD_WriteCmd(0xED); LCD_WriteData(0x64); LCD_WriteData(0x03); LCD_WriteData(0x12); LCD_WriteData(0x81);
    LCD_WriteCmd(0xE8); LCD_WriteData(0x85); LCD_WriteData(0x00); LCD_WriteData(0x78);
    LCD_WriteCmd(0xCB); LCD_WriteData(0x39); LCD_WriteData(0x2C); LCD_WriteData(0x00); LCD_WriteData(0x34); LCD_WriteData(0x02);
    LCD_WriteCmd(0xF7); LCD_WriteData(0x20);
    LCD_WriteCmd(0xEA); LCD_WriteData(0x00); LCD_WriteData(0x00);

    LCD_WriteCmd(0xC0); LCD_WriteData(0x23);                 /* Power control VRH */
    LCD_WriteCmd(0xC1); LCD_WriteData(0x10);                 /* Power control BT  */
    LCD_WriteCmd(0xC5); LCD_WriteData(0x3E); LCD_WriteData(0x28);  /* VCOM */
    LCD_WriteCmd(0xC7); LCD_WriteData(0x86);                 /* VCOM offset */
    LCD_WriteCmd(0x36); LCD_WriteData(0x88);                 /* MADCTL: 竖屏 BGR, MY|BGR(取消X镜像) */
    LCD_WriteCmd(0x3A); LCD_WriteData(0x55);                 /* RGB565 16 位 */
    LCD_WriteCmd(0xB1); LCD_WriteData(0x00); LCD_WriteData(0x18);
    LCD_WriteCmd(0xB6); LCD_WriteData(0x08); LCD_WriteData(0x82); LCD_WriteData(0x27);
    LCD_WriteCmd(0xF2); LCD_WriteData(0x00);
    LCD_WriteCmd(0x26); LCD_WriteData(0x01);

    LCD_WriteCmd(0xE0); LCD_WriteDataList(gamma_pos, (uint16_t)sizeof(gamma_pos));
    LCD_WriteCmd(0xE1); LCD_WriteDataList(gamma_neg, (uint16_t)sizeof(gamma_neg));

    LCD_WriteCmd(0x11);                                      /* Sleep Out */
    vTaskDelay(pdMS_TO_TICKS(120));
    LCD_WriteCmd(0x29);                                      /* Display On */
    vTaskDelay(pdMS_TO_TICKS(20));
}

static void ST7789V_PanelInit(void)
{
    static const uint8_t gamma_pos[] =
    {
        0xD0, 0x04, 0x11, 0x11, 0x0A, 0x2D, 0x33,
        0x4E, 0x56, 0x1B, 0x0B, 0x0A, 0x0F, 0x0F
    };
    static const uint8_t gamma_neg[] =
    {
        0xD0, 0x04, 0x10, 0x10, 0x09, 0x2C, 0x33,
        0x4E, 0x56, 0x1B, 0x0B, 0x0A, 0x0F, 0x0F
    };

    LCD_WriteCmd(0x11);                                      /* Sleep Out */
    vTaskDelay(pdMS_TO_TICKS(120));

    LCD_WriteCmd(0x36); LCD_WriteData(0x00);                 /* MADCTL: 竖屏 RGB */
    LCD_WriteCmd(0x3A); LCD_WriteData(0x55);                 /* RGB565 16 位 */

    LCD_WriteCmd(0xB2);
    LCD_WriteData(0x0C); LCD_WriteData(0x0C); LCD_WriteData(0x00);
    LCD_WriteData(0x33); LCD_WriteData(0x33);
    LCD_WriteCmd(0xB7); LCD_WriteData(0x35);
    LCD_WriteCmd(0xBB); LCD_WriteData(0x19);
    LCD_WriteCmd(0xC0); LCD_WriteData(0x2C);
    LCD_WriteCmd(0xC2); LCD_WriteData(0x01);
    LCD_WriteCmd(0xC3); LCD_WriteData(0x12);
    LCD_WriteCmd(0xC4); LCD_WriteData(0x20);
    LCD_WriteCmd(0xC6); LCD_WriteData(0x0F);
    LCD_WriteCmd(0xD0); LCD_WriteData(0xA4); LCD_WriteData(0xA1);

    LCD_WriteCmd(0xE0); LCD_WriteDataList(gamma_pos, (uint16_t)sizeof(gamma_pos));
    LCD_WriteCmd(0xE1); LCD_WriteDataList(gamma_neg, (uint16_t)sizeof(gamma_neg));

    LCD_WriteCmd(0x21);                                      /* IPS 屏反显 */
    LCD_WriteCmd(0x29);                                      /* Display On */
    vTaskDelay(pdMS_TO_TICKS(20));
}

/**
  * @brief  LCD 硬件初始化（GPIO + FSMC + 复位 + 读 ID + 面板寄存器 + 开背光）
  * @note   必须在任务里调用（内部用了 vTaskDelay），emWin 的 GUI_Init() 之前调用一次。
  */
void ILI9341_Init(void)
{
    LCD_GPIO_Config();
    LCD_FSMC_Config();
    ILI9341_BackLed_Control(0);

    LCD_Rst();

    /* 再发一次软件复位，确保控制器处于干净的初始状态 */
    LCD_WriteCmd(0x01);
    vTaskDelay(pdMS_TO_TICKS(120));

    lcdid = ILI9341_ReadID();

    if (lcdid == LCDID_ST7789V)
    {
        ST7789V_PanelInit();
    }
    else
    {
        lcdid = LCDID_ILI9341;
        ILI9341_PanelInit();
    }

    /* 先开背光，再做开机自检色块：依次刷红、绿、蓝、白，最后清成深色背景。
     * 如果连红/绿/蓝/白都看不到，说明问题在 FSMC/屏初始化或硬件，而不是界面代码 */
    ILI9341_BackLed_Control(1);
    ILI9341_FillScreen(0xF800U);
    vTaskDelay(pdMS_TO_TICKS(150));
    ILI9341_FillScreen(0x07E0U);
    vTaskDelay(pdMS_TO_TICKS(150));
    ILI9341_FillScreen(0x001FU);
    vTaskDelay(pdMS_TO_TICKS(150));
    ILI9341_FillScreen(0xFFFFU);
    vTaskDelay(pdMS_TO_TICKS(150));
    ILI9341_FillScreen(0x0884U);
}