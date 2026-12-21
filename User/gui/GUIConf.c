#include "GUI.h"

/* ==========================================================================
 * emWin 动态内存池（内部 SRAM 静态数组，不占 FreeRTOS 的堆）
 * 本界面只用基础绘图函数，不需要很大的内存池，16KB 足够
 * （原 STemWin 例子用了 32KB，ZET6 只有 64KB SRAM，这里减半更稳）
 * ========================================================================== */
#define GUI_NUMBYTES    (1024 * 16)

static U32 extMem[GUI_NUMBYTES / 4];

/**
  * @brief  GUI_Init() 内部会调用，把内存池交给 emWin
  */
void GUI_X_Config(void)
{
    GUI_ALLOC_AssignMemory(extMem, GUI_NUMBYTES);
}