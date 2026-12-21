#include "GUI.h"
#include "GUIDRV_FlexColor.h"
#include "bsp_ili9341_lcd.h"

/* ==========================================================================
 * emWin LCD 配置：GUIDRV_FlexColor 驱动 + 野火 3.2 寸屏（240x320）
 *
 * 硬件访问：FSMC 16 位并口，RS=A16
 *   LcdWriteReg  -> 0x60000000
 *   LcdWriteData -> 0x60020000
 * ========================================================================== */

#define XSIZE_PHYS   macILI9341_Default_Max_Width    /* 240 */
#define YSIZE_PHYS   macILI9341_Default_Max_Heigth   /* 320 */

#ifndef VXSIZE_PHYS
  #define VXSIZE_PHYS XSIZE_PHYS
#endif
#ifndef VYSIZE_PHYS
  #define VYSIZE_PHYS YSIZE_PHYS
#endif

/* ------------------------- 写寄存器 / 写数据 ------------------------- */

static void LcdWriteReg(U16 Data)
{
    macFSMC_ILI9341_REG = Data;
}

static void LcdWriteData(U16 Data)
{
    macFSMC_ILI9341_RAM = Data;
}

static void LcdWriteDataMultiple(U16 *pData, int NumItems)
{
    while (NumItems > 0)
    {
        macFSMC_ILI9341_RAM = *pData++;
        NumItems--;
    }
}

static void LcdReadDataMultiple(U16 *pData, int NumItems)
{
    while (NumItems > 0)
    {
        *pData++ = macFSMC_ILI9341_RAM;
        NumItems--;
    }
}

/* ------------------------- emWin 入口 ------------------------- */

/**
  * @brief  GUI_Init() 内部调用，配置驱动、颜色格式、分辨率、方向
  */
void LCD_X_Config(void)
{
    GUI_DEVICE *pDevice;
    CONFIG_FLEXCOLOR Config = {0};
    GUI_PORT_API PortAPI = {0};

    /* ILI9341 用 GUICC_565，ST7789V 用 GUICC_M565（与野火 STemWin 例程一致） */
    if (lcdid == LCDID_ST7789V)
    {
        pDevice = GUI_DEVICE_CreateAndLink(GUIDRV_FLEXCOLOR, GUICC_M565, 0, 0);
    }
    else
    {
        pDevice = GUI_DEVICE_CreateAndLink(GUIDRV_FLEXCOLOR, GUICC_565, 0, 0);
    }

    LCD_SetSizeEx (0, XSIZE_PHYS, YSIZE_PHYS);
    LCD_SetVSizeEx(0, VXSIZE_PHYS, VYSIZE_PHYS);

    /* 竖屏，旋转 180°（野火指南者原厂 STemWin 例程的配置） */
    Config.FirstCOM     = 0;
    Config.FirstSEG     = 0;
    Config.Orientation  = GUI_MIRROR_Y | GUI_MIRROR_X;
    Config.NumDummyReads = 2;   /* 读数据前 2 个 dummy */

    GUIDRV_FlexColor_Config(pDevice, &Config);

    PortAPI.pfWrite16_A0  = LcdWriteReg;
    PortAPI.pfWrite16_A1  = LcdWriteData;
    PortAPI.pfWriteM16_A1 = LcdWriteDataMultiple;
    PortAPI.pfReadM16_A1  = LcdReadDataMultiple;

    GUIDRV_FlexColor_SetFunc(pDevice, &PortAPI,
                             GUIDRV_FLEXCOLOR_F66709,
                             GUIDRV_FLEXCOLOR_M16C0B16);
}

/**
  * @brief  底层初始化回调
  * @note   LCD 面板已经在 GUI_Task 里通过 ILI9341_Init() 初始化好了
  *         （而且 lcdid 也是那里读出来的），这里直接返回成功
  */
int LCD_X_DisplayDriver(unsigned LayerIndex, unsigned Cmd, void *pData)
{
    (void)LayerIndex;
    (void)pData;

    switch (Cmd)
    {
        case LCD_X_INITCONTROLLER:
            return 0;

        default:
            return -1;
    }
}