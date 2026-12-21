#ifndef GUICONF_H
#define GUICONF_H

/* ==========================================================================
 * STemWin 5.32 配置（适配 STM32F103ZET6 + 野火指南者 3.2 寸屏 + FreeRTOS）
 * ========================================================================== */

/* 层数：1 层 */
#define GUI_NUM_LAYERS            1

/* 多任务支持：用的 STemWin532_CM3_OS_Keil.lib 是带 OS 的库，这里必须为 1 */
#define GUI_OS                    (1)

/* 不做触摸，省掉触摸驱动 */
#ifndef GUI_SUPPORT_TOUCH
  #define GUI_SUPPORT_TOUCH       (0)
#endif

/* 默认字体 */
#define GUI_DEFAULT_FONT          &GUI_Font6x8

/* 功能包开关 */
#define GUI_SUPPORT_MOUSE         (0)
#define GUI_WINSUPPORT            (1)
#define GUI_SUPPORT_MEMDEV        (1)
#define GUI_SUPPORT_DEVICES       (1)

/* 颜色格式：与工程里 STemWin532_CM3_OS_Keil.lib 配套 */
#define GUI_USE_ARGB              (1)

#endif /* GUICONF_H */